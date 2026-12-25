# perception-confidence-monitor

A C++ ROS 2 node that monitors an object detector at runtime, without ground truth,
and publishes a monitor state (`NOMINAL`, `DEGRADED`, `UNSAFE`, or `NO_INPUT`) from
windowed statistics of the detector's own output: confidence and detection counts,
compared with thresholds learned on clean data. It is driven by replaying real
Faster R-CNN detections recorded in
[detector-reliability](https://github.com/dhrgam79/detector-reliability) on clean and
corrupted COCO images, so every run is reproducible on a CPU. Because the recorded
detections can be matched to ground truth offline, the monitor itself is evaluated:
false-alarm rate on clean input, detection delay after a corruption starts, and how
its state follows the detector's true windowed precision and recall.

**Main finding.** At the same loss of recall, the monitor alarms on most
Gaussian-noise windows and few fog windows. In windows where recall fell 20 to 30%
below the same images clean, it was in alarm 94% of the time under noise (14,804
frames) and 13% of the time under fog (1,558 frames; fog rarely lowers recall that
much). A monitor that watches only the detector's own output sees the footprint a
corruption leaves in the scores, not the recall loss itself. Fog lowers recall while
leaving confidence almost unchanged, the "silent miss" mode that detector-reliability
described, and this monitor cannot see it.

![noise_ramp: signals, state and ground truth](results/figures/noise_ramp.svg)

*`noise_ramp`: 200 clean frames, then Gaussian noise severity 1 to 5, 100 frames each,
at 10 frames per second. Grey lines are the same images played clean, so a move that
both lines share is scene content, not the corruption. Ground truth (bottom) is never
read by the monitor.*

## Why replay, not a live detector

The point of the project is the monitor, not the detector, and the development
environment (GitHub Codespaces) has no GPU. Replaying recorded detections makes every
run deterministic, lets CI test the whole pipeline end to end, and makes ground-truth
evaluation of the monitor possible. The monitor subscribes to a standard
`vision_msgs/msg/Detection2DArray` topic, so a live detector node can replace the
replay node without changing the monitor.

## Key results

Held-out evaluation, baseline configuration (signals S1 to S3, 30-frame window).
Each condition is 100 random orders of 375 held-out clean images: 150 frames clean,
then 225 frames under the corruption, at 10 frames per second. No image in these
streams was used to set a threshold. Source:
[`results/evaluation/`](results/evaluation/README.md); definitions in
[`docs/DECISIONS.md`](docs/DECISIONS.md) 50 to 57.

- **False alarms on clean input:** 4.9% of clean frames were not `NOMINAL`
  (0.7% `UNSAFE`). That is 16 alarm onsets in 19,600 frames, about one false alarm
  every 2 minutes at 10 frames per second, each held for about 6 s by the
  de-escalation hysteresis. **That rate would be too high for use in a vehicle.** It is
  the price of the 5% target the thresholds were set for, on windows of unrelated
  COCO scenes (see Limitations).
- **Gaussian noise is caught.** After warm-up, the share of frames in alarm was 39%,
  76%, 99%, 100% and 100% for severities 1 to 5. An alarm came within 22.5 s in 94% of
  eligible streams at severity 1 and in all of them at severities 2 to 5. Median delay
  was 6.3 s at severity 1, 3.3 s at severity 2 and about 2 s at severities 3 to 5,
  where the window has to fill with corrupted frames before the hysteresis lets the
  state change.
- **Fog is not caught.** The share of frames in alarm was 6.6% to 10.7% across fog
  severities 1 to 5, against 4.9% on clean input. That difference is too small to act
  on.
- **What the state tracks.** Under noise, the state follows ground truth: Spearman
  correlation 0.81 between the state and the drop in windowed recall (0.77 for
  precision). Under fog it does not (0.06 for recall, 0.01 for precision). Relative to the same
  images clean, fog lowered windowed recall by 5% to 13% and raised precision by 3% to
  6%: the detector made fewer detections, and the ones left were more often right.
- **Why fog is invisible here.** Under fog, mean kept confidence (S1) does not move at
  all (AUC 0.48 to 0.52 against clean windows of the same images). The count signal
  S2 and the low-confidence share S3 move a little at fog severity 5 (AUC 0.70 and
  0.68), less than the scene-to-scene spread of a 30-image COCO window.

![fog_ramp: signals, state and ground truth](results/figures/fog_ramp.svg)

*`fog_ramp`: the same layout as `noise_ramp`, with fog. The short `DEGRADED` stretches
at fog severities 3 and 5 sit where the clean-image lines are also near the bound, so
they are mostly scene content (DECISIONS 56).*

## SOTIF interpretation

In ISO 21448 (SOTIF) terms, a corruption of the camera image is a triggering
condition: it exposes a performance limitation of the detector without any fault in
the system. This monitor is a runtime measure against such conditions, using only the
detector's output.

- **What it covers:** triggering conditions that change the detector's score
  distribution or its number of confident detections. Gaussian noise is one: confident
  detections become fewer and less confident, and the low-confidence share rises.
- **What it cannot see:** triggering conditions that lower recall without changing
  confidence or counts enough to stand out from normal scene variation. Fog is the
  example measured here. It also cannot see individual wrong detections, or any error
  that leaves no footprint in windowed confidence and counts.

So an output-only monitor is not enough as the only runtime measure for a detector.
Conditions like fog need a measure that looks at the input (image quality or
visibility estimates), a second sensor, or a check against another perception channel.
That is a limit of what the monitor observes, not a tuning problem. The variant that
did best on fog, S3 alone with a 60-frame window, alarmed on 27% of frames at fog
severity 5 against 4.1% on clean input, and on 6% to 10% at fog severities 1 to 4
(DECISIONS 45, 57).

The monitor treats `NO_INPUT` as a state of its own. A consumer should treat it as
unsafe, and it is the value of a default-constructed message.

## Relation to ISO 26262

ISO 26262 deals with faults in electrical and electronic systems, not with the
detector's performance limits under noise or fog; those belong to SOTIF (above), and
ISO/PAS 8800:2024 addresses AI in road vehicles. ISO 26262 terms do apply to the
monitor itself, read as a possible safety mechanism. This project claims no compliance
and assigns no ASIL.

- **Timing.** Median detection delay was 6.3 s at noise severity 1 and about 2 s at
  severities 3 to 5, far longer than the fault tolerant time intervals (FTTI) usually
  set for vehicle-level hazards. The monitor can feed a decision to degrade a function;
  it cannot handle a fault in time. No FTTI was derived here: that needs a hazard
  analysis.
- **Alive and timing monitoring.** After 500 ms without a frame, the monitor reports
  `NO_INPUT` at its next 100 ms tick (0.5 to 0.6 s in the demo), and it publishes at
  least once per tick. This is the part closest to a standard safety mechanism: it
  detects a detector that has stopped. A consumer still needs its own timeout for a
  monitor that has stopped.
- **States.** `DEGRADED` and `UNSAFE` are warnings that a degradation concept could act
  on. The monitor does not define or reach a safe state; the vehicle architecture would.
- **Gaps for any ASIL claim:** no hazard analysis or safety goals; no independence from
  the detector, since the monitor sees only its output; no freedom-from-interference
  argument for running beside it; no diagnostic-coverage argument, since the detection
  rates come from two synthetic corruptions, not a fault model; and the code was not
  developed to an ISO 26262 process.

## Architecture

```
replay_node ──/detections──▶ monitor_node ──/monitor/state──▶ (consumer)
  vision_msgs/Detection2DArray      confidence_monitor_msgs/MonitorState
```

- **Core library** (`src/confidence_monitor/src`, no ROS dependency): replay reader,
  rolling window, signals, state machine with hysteresis, warm-up and an input
  staleness timeout, threshold calibration. `offline_runner` and the ROS node run the
  same code, with the same parameter file (`config/monitor.yaml`).
- **ROS 2 adapters**: `monitor_node` and `replay_node`, registered as components in one
  shared library. `monitor_node` publishes on every input frame and sends a heartbeat
  every 100 ms when input stops, so a consumer hears from it even when the detector is
  silent; after 500 ms without input it reports `NO_INPUT`.
- **Interfaces package** `confidence_monitor_msgs`:
  [`MonitorState.msg`](src/confidence_monitor_msgs/msg/MonitorState.msg) carries the
  state, the signal that caused it, the three signal values, the window size, frames in
  the current state and a short reason.

**Signals**, over the last 30 frames, on scores after temperature calibration. A
detection is "kept" if its calibrated score is at least 0.3, detector-reliability's
operating point.

| Signal | Definition | Alarms when |
|---|---|---|
| S1 mean kept confidence | mean score of kept detections | low |
| S2 kept detections per frame | kept detections / frames in the window | low |
| S3 low-confidence share | detections with 0.05 ≤ score < 0.3, over all detections ≥ 0.05 | high |

The state escalates after 5 consecutive frames past a threshold and steps down after
30 consecutive clear frames. The temperature is T = 1.043 from detector-reliability.
It is nearly the identity and is included so the interface is complete, not because it
changes the results.

**Thresholds** ([`config/baseline.yaml`](src/confidence_monitor/config/baseline.yaml))
are percentiles of each signal over resampled clean windows. The tail depth was chosen
by cross-validation of the whole monitor, hysteresis included, for a 5% clean
false-alarm target. The fitting pool is the 250-image calibration split plus a random
half of the 750 evaluation clean images (625 images). The other half (375 images) is
held out, and every result above is measured on it. Details: DECISIONS 39 to 48.

Every design choice and its reason is in [`docs/DECISIONS.md`](docs/DECISIONS.md).

## Reproduce

Everything runs in GitHub Codespaces; nothing needs a local install or a GPU.

1. On the repository page, choose **Code → Codespaces → Create codespace on main**.
   The dev container (`.devcontainer/`, built on `ros:jazzy-ros-base`) builds on first
   open; CI builds the same Dockerfile.
2. Build and test, in the Codespaces terminal at the repository root:

   ```bash
   colcon build
   colcon test
   colcon test-result --verbose
   python3 -m pytest -q tools/tests
   ```

   `colcon test` includes the ament linters and a test that reruns the whole
   evaluation and checks the committed results and figures byte for byte. The
   `xmllint` test downloads the package.xml schema from ros.org, so it needs network.

3. Run the demo. In one terminal:

   ```bash
   source install/setup.bash
   ros2 launch confidence_monitor demo.launch.py scenario:=noise_ramp
   ```

   In a second terminal (**+** in the terminal panel):

   ```bash
   source install/setup.bash
   ros2 topic echo /monitor/state confidence_monitor_msgs/msg/MonitorState
   ```

   Add `--field state` to the echo command to print only the state number. The
   replay waits until the monitor subscribes, then plays 700 frames at 10 frames per
   second (70 s). `state` is 0 (`NO_INPUT`, "warming up") until the window is full,
   1 (`NOMINAL`) through the clean frames and noise severity 1, then 3 (`UNSAFE`) a few
   seconds into severity 2. It steps back to 2 (`DEGRADED`) and briefly to 1 early in
   severity 3, where the scenes lift the signals back inside their bounds, then stays
   at 3, and goes to 0 about half a second after the replay ends. The monitor's
   terminal logs each change with the signal that caused it. `scenario:=fog_ramp`
   plays the fog version, and `scenario:=clean_control` plays the same 700 images
   clean.

4. Run the monitor offline over a scenario, without ROS, to a per-frame CSV:

   ```bash
   ./build/confidence_monitor/offline_runner \
     --params src/confidence_monitor/config/monitor.yaml \
     --thresholds src/confidence_monitor/config/baseline.yaml \
     --scenario src/confidence_monitor/config/scenarios/noise_ramp.yaml \
     --replay-dir data/replay \
     --output /tmp/noise_ramp.csv
   ```

5. Rerun the whole evaluation (about 20 s) and check that the committed results come
   out unchanged:

   ```bash
   tools/run_evaluation.sh build/confidence_monitor results /tmp/pcm_evaluation
   git status --short results
   ```

   Rerunning the threshold calibration (about two minutes) is described in
   [`results/calibration/README.md`](results/calibration/README.md).

The replay data in `data/replay/` (about 4 MB) is committed. It was exported once, in
Colab, from detector-reliability's cached detections; [`docs/EXPORT.md`](docs/EXPORT.md)
documents that step, which is not needed to build, test or run anything here.

## Limitations

- **Replayed detections, not a live detector.** One detector (torchvision Faster R-CNN
  with COCO weights), recorded once in detector-reliability. Timing in the ROS demo
  comes from the replay rate, not from a real camera and detector pipeline.
- **COCO still images, not video.** A window is 30 unrelated scenes under the same
  condition, so the count signal varies far more from window to window than it would
  in a driving sequence. This spread is a large part of why the false-alarm rate is
  high and why fog does not stand out. The ramps play images in COCO id order, whose
  content drifts; the grey clean-image lines in the figures show that drift.
- **Synthetic corruptions, two types.** Gaussian noise and fog at five severities each.
  Other corruptions were not exported.
- **Thresholds partly from the evaluation split.** The brief planned to fit thresholds
  on the 250-image calibration split alone. That gave too many false alarms
  (DECISIONS 24), so half of the evaluation clean images were added to the fitting
  pool and the other half held out (DECISIONS 39). The held-out half was never used to
  set a threshold.
- **The evaluation data was looked at while the rule was designed.** A prototype
  measured held-out rates on a different random split before the committed rule
  existed. The committed numbers come from a fresh split, and no committed setting was
  picked by its held-out score (DECISIONS 48).
- **The baseline is not the best variant on every measure.** S3 alone with a 60-frame
  window had fewer false alarms (4.1% of clean frames, 14 onsets, against 4.9% and 16)
  and alarmed more under fog severity 5 (27% against 8%), at 0.4 to 0.6 s more median
  delay on noise severities 2 to 5. The baseline was kept as planned, because choosing
  a variant by its results on the corrupted held-out data would tune on the test set
  (DECISIONS 46, 57).
- **Time figures assume 10 frames per second.** Rates are measured per frame; seconds
  are frames divided by 10.
- **Near-identity temperature.** T = 1.043 has almost no effect on the scores.

## Next steps

- A live detector node publishing `Detection2DArray`, to replace the replay.
- Input-side signals (contrast, visibility) for conditions like fog that leave no
  footprint in the detector's output.
- Driving video (for example nuScenes or ACDC), where consecutive frames share a scene
  and windowed counts are far more stable.
- Condition-aware recalibration of the detector's scores.
- Connecting `MonitorState` to a planner's degraded-mode logic.

## References

- D. AL Kafaf, [detector-reliability](https://github.com/dhrgam79/detector-reliability)
  (v1.0): the recorded detections, the corruptions and the confident-error and
  silent-miss findings this project builds on.
- D. Hendrycks, T. Dietterich, "Benchmarking Neural Network Robustness to Common
  Corruptions and Perturbations," ICLR, 2019.
- ISO 21448:2022, Road vehicles: Safety of the intended functionality.
- ISO 26262:2018, Road vehicles: Functional safety.
- ISO/PAS 8800:2024, Road vehicles: Safety and artificial intelligence.
- [vision_msgs](https://github.com/ros-perception/vision_msgs) (ROS 2 Jazzy, 4.1.1).

## Data and license

Code: Apache-2.0 ([LICENSE](LICENSE)). The replayed detections come from torchvision's
COCO-trained Faster R-CNN weights (BSD-3-Clause). The TP flags were derived from the
COCO 2017 annotations (CC BY 4.0, © COCO Consortium). No COCO images are in this
repository.
