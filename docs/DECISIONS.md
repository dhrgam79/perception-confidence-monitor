# Design decisions

Numbered, newest last. Each entry: the decision and the reason.

1. **ROS 2 Jazzy, custom MonitorState.msg, Apache-2.0** (2026-12-20). Settled in the
   project brief, section 11 (D1, D2, D6).
2. **CI builds `.devcontainer/Dockerfile` itself** rather than pulling a published image.
   Codespaces and CI then run the same file, and no image registry is needed (the
   brief rules out publishing images).
3. **`NO_INPUT` is state value 0.** A default-constructed `MonitorState` reads as
   `NO_INPUT`, which consumers treat as unsafe, never as `NOMINAL`.
4. **Lint uses the ROS 2 defaults (`ament_lint_common`)**, including `uncrustify`
   for C++ formatting, and no `clang-format` (2026-12-20). The two formatters disagree,
   and the ROS 2 style is what ROS reviewers expect.
5. **`ament_xmllint` stays on** (2026-12-20), although it downloads the package.xml
   schema from ros.org. It is the one test step that needs network; test code and
   test data never do.
6. **Replay CSVs carry an `ignored` column** next to `tp` (2026-12-20; brief §6.2 proposed
   only `tp`). detector-reliability marks a detection that matches a COCO crowd region as
   *ignored*: neither TP nor FP. With `tp` alone, those detections would read as false
   positives and windowed precision would not match detector-reliability's numbers
   (in the clean evaluation export, 1,869 of 12,474 driving detections are ignored;
   detector-reliability's count of 10,605 excludes them). The monitor never reads `tp` or `ignored`; both are for
   offline evaluation only. Ignored detections stay in the replay because a live
   detector would publish them.
7. **Only driving-class detections are exported** (§11 D5). Frame rows are written for
   every image, including images with no driving detections; `n_det` counts the
   driving detections in the frame, crowd-ignored ones included.
8. **The export's helpers use only the Python standard library**; `detrel` and PyTorch
   are imported only inside the adapter functions. The unit tests then run in the ROS
   image in CI without PyTorch. The end-to-end tests, which build tiny `.pt` files with
   detector-reliability's own code, skip themselves where `detrel` is missing and run
   wherever it is installed (Colab, a dev environment).
9. **The export checks more than the brief's single count** (§6.1). Besides the `meta`
   check and the clean `n_det_t0.05` = 10,605, it checks every exported evaluation
   condition's `n_det_t0.05` against `summary.csv`, the clean driving `n_gt` (3,791), the
   COCO annotation file's SHA-256 against `results/split.json`, and that the
   detector-reliability checkout is exactly tag `v1.0` and is where `detrel` is imported
   from. All checks run before anything is written.
10. **Replay files are byte-reproducible.** Gzip is written with no timestamp or file name,
    and scores and box coordinates with 9 significant digits, which round-trips the
    float32 values detector-reliability stored. Re-running the export gives identical
    files and SHA-256 values in the manifest (only `export_date` can differ).
11. **Ruff runs as its own CI job on the runner's Python, pinned to 0.17.8**, because it
    needs neither ROS nor the image. Its settings live in `ruff.toml`, not
    `pyproject.toml`, so colcon never mistakes the repository root for a package.
12. **The monitor's input type cannot hold ground truth** (milestone 3). `Frame` is what a
    detector publishes (image id, class, score, box). The replay reader returns
    `ReplayFrame`, which wraps a `Frame` and keeps `tp`, `ignored` and `n_gt_driving`
    beside it. The monitor only ever receives the `Frame`, so evaluation labels cannot
    leak into it by accident; the offline evaluation (milestone 8) reads the rest.
13. **The reader reads the committed `.csv.gz` files directly with zlib** and rejects
    any malformed row instead of skipping it (milestone 3). zlib is already in the ROS
    image (`zlib` rosdep key), so no data is decompressed by hand or duplicated.
    Checks: exact headers, contiguous `frame_index`, unique image ids, detections grouped
    by frame in order with matching image ids, scores in [0, 1], finite boxes with
    max >= min, `tp` and `ignored` in {0, 1} and never both 1, and `n_det` equal to the
    rows read. Numbers are parsed with `std::from_chars`, which ignores the locale and
    rejects trailing characters. A test reads all 24 committed files and checks row
    counts against `manifest.json` and non-ignored counts against detector-reliability's
    `summary.csv`.
14. **Signal definitions, where brief section 6.3 left room** (milestone 3):
    - All thresholds apply to the *calibrated* score. `min_score` (default 0.05, the
      detector's own threshold) drops a detection from every count; `keep_threshold`
      (tau) decides "kept". Both bounds are inclusive.
    - S1 is the mean over all kept detections in the window, not the mean of per-frame
      means: a per-frame mean is undefined for frames with nothing kept.
    - S2 divides by the frames currently in the window. Before the window is full this
      is fewer than W; the state machine (milestone 4) reports `NO_INPUT` until then.
    - A ratio with a zero denominator (S1 with nothing kept, S3 with nothing scored) is
      empty (`std::optional`), not 0 or NaN, so the state machine has to decide what it
      means explicitly.
    - `SignalParams` has no defaults in code; values come from config (milestone 6) or
      tests, as the brief's "no hard-coded parameters" rule asks.
15. **Window sums are recomputed over the whole window every frame**, not kept as
    running totals (milestone 3). W is 30, so the cost is trivial, and adding and
    subtracting doubles over a long run would drift and break byte-identical output.
16. **The core counts every detection it is given.** The replay files hold the 8 driving
    classes only. A live detector publishes all classes, so the class filter belongs in
    the ROS adapter (milestone 6) as a parameter; to be settled there.
17. **Each signal has a two-sided band per level, and each side is optional** (milestone 4).
    `SignalBounds` holds a degraded (L1) band and an unsafe (L2) band; a value below `low`
    or above `high` breaches, a value on a bound does not. Signals move in both
    directions under the two corruptions, so one fixed direction per signal would bake
    in a guess before milestone 7 has seen the data. Measured on the committed replay
    (W = 30, T = 1.043, tau = 0.3), mean over full windows, clean -> level 5:
    - Gaussian noise: S1 0.741 -> 0.654 (down), S3 0.481 -> 0.649 (up), S2 8.63 -> 6.06
      (down). The raw count at score >= 0.05 rises (12,474 -> 15,291 rows at level 4),
      but S2 counts *kept* detections, and those fall.
    - Fog: S1 0.741 -> 0.744 and S3 0.481 -> 0.509 (barely move), S2 8.63 -> 7.39 (down).
    The unsafe band must be at least as wide as the degraded band where both are set.
18. **An empty S1 or S3 is not a breach** (milestone 4). With no kept detection in the
    window S1 has no value, and with nothing scored S3 has none. Those windows are the
    "nothing detected" case, which S2 sees as a low count, so milestone 7 must give S2 a
    lower bound. Treating an empty value as a breach would double-count the same event
    and name a confidence signal as the cause of a count problem.
19. **Assessment and cause** (milestone 4). A window's level is the highest level among
    S1-S3; on a tie the lower signal number is named, so the cause is deterministic.
    The cause is fixed while a state is held, even if another signal starts breaching.
    On a step down from UNSAFE to DEGRADED the cause is the signal of the most recent
    frame at degraded level.
20. **Hysteresis rules** (milestone 4, brief section 6.4), checked in order on every frame
    (full list in `state_machine.hpp`): escalate after `k_up` consecutive frames at or above
    the new level; step down after `k_down` consecutive frames below the old level. Jumps
    are allowed both ways: NOMINAL -> UNSAFE after `k_up` unsafe frames, UNSAFE -> NOMINAL
    after `k_down` clear frames. Run counts are kept per level and do not restart on a
    transition, so frames that led to DEGRADED also count toward UNSAFE.
    **The first full window sets the state directly** (NO_INPUT -> any state, no `k_up`
    delay). The window already averages W frames, and there is no earlier state to
    chatter against; waiting `k_up` frames would report NOMINAL for those frames at
    start-up or after a dropout even if the input is bad. The cost: one bad first
    window holds DEGRADED or UNSAFE for at least `k_down` frames. A test checks the
    machine against an independent history-based model on all 19,683 sequences of 9
    levels (k_up = 2, k_down = 3).
21. **Staleness and warm-up live in `Monitor`, not in the state machine** (milestone 4).
    The caller passes a time in nanoseconds with every frame and every tick (the node's
    clock in milestone 6; tests inject it). More than `stale_timeout_ns` without a frame
    (a gap exactly equal to the timeout is not stale) clears the window and resets the
    state machine: the monitor reports NO_INPUT, then warms up again on new frames
    instead of resuming from a window that describes a scene that is gone. A frame time
    earlier than the previous frame's (a clock jump, e.g. sim time restarting) restarts
    the same way. A *tick* earlier than the last frame is not stale: with a
    multi-threaded executor a timer can read the clock just before a frame is processed.
22. **The core repeats the state and cause numbers from MonitorState.msg** (milestone 4),
    because the core library has no ROS dependency. `test_message_constants` holds
    `static_assert`s that fail the build if the two drift apart.
23. **The reason text uses `std::to_chars`** with three fixed decimals (milestone 4), which
    ignores the locale, so `offline_runner` output stays byte-reproducible (milestone 5).
24. **Observation for milestone 7, not a decision: the calibration split may be too small
    for low false alarms.** The real-data tests use a fixture, not the baseline: each
    signal's degraded band is its full range over the 221 windows of the calibration
    split. With it, the *evaluation* clean split is out of NOMINAL in 463 of 721 full
    windows (S1 named in 333, S3 in 130), against 598 of 721 for fog level 5. The two
    clean splits differ (S2 mean 7.18 calibration vs 8.63 evaluation; S1 0.757 vs 0.741),
    and 250 images give only about 8 non-overlapping windows. Milestone 7 has to choose
    thresholds that hold on evaluation clean without looking at it; options to discuss
    there: wider bands than the observed range, or a larger calibration split.
25. **`offline_runner` writes one CSV row per frame with the monitor's view only**
    (milestone 5). Columns: `step, time_ns, segment, condition, severity, frame_index,
    image_id, n_det`, the three signals, `state, cause, frames_in_state, reason`. No TP
    flags or ground-truth counts: `ScenarioFrame` holds a `Frame`, not a `ReplayFrame`
    (DECISIONS 12), and the offline evaluation (milestone 8) joins the replay labels on
    `condition` and `frame_index`. Doubles are written with `std::to_chars` in shortest
    round-trip form, integers through a stream set to the classic locale, and an empty
    S1 or S3 as an empty field. Text fields are quoted only when needed (RFC 4180; the
    "holding" reason has a comma). `state` and `cause` use the names from
    `state_machine.cpp`. The whole CSV is built in memory before the file is written, so
    a failed run never leaves half a file.
26. **One parameter file for the offline runner and the ROS node** (milestone 5).
    `config/monitor.yaml` is a ROS 2 parameter file (`monitor_node: ros__parameters:`).
    The milestone 6 node will read it as its parameters, and `offline_runner` reads the
    same block with yaml-cpp, so the two cannot run with different values. Unknown keys
    are errors in every config file, so a typo fails loudly instead of leaving a value
    unset; milestone 6 adds the node-only keys (topics, class filter) to the list.
    Integers are read as signed 64-bit and range-checked, so `k_up: -1` is rejected
    rather than wrapping. The loader lives in its own library, `confidence_monitor_config`,
    so the core still needs only the standard library and zlib. yaml-cpp is already in
    the `ros:jazzy-ros-base` image (rosdep key `yaml-cpp`), so the Dockerfile is
    unchanged.
27. **Scenario segments continue from the scenario's position** (milestone 5, brief
    section 6.7). A segment does not restart its condition at frame 0: step k always
    takes frame k of its condition. Every condition keeps the split's image order, so
    `clean x200 -> gaussian_noise_1 x100` shows image 200 next, now with noise, as a
    camera would, and the 700-frame ramps use the first 700 evaluation images once
    each. Restarting each segment at frame 0 would show the same 100 images under every
    severity, and a window across a boundary would hold the same image twice. Past a
    condition's end the position wraps to frame 0; no committed scenario is that long.
    The frame rate is part of the scenario (`rate_hz`, default 10 Hz), and frame k gets
    the time k / rate_hz.
28. **A frame period longer than `stale_timeout` is an error** (milestone 5). Every
    frame would count as stale, the window would be cleared each time, and the run
    would report NO_INPUT throughout. `offline_runner` refuses to run instead of
    writing a file of NO_INPUT rows.
29. **Provisional thresholds until milestone 7** (milestone 5).
    `config/baseline_provisional.yaml` holds the milestone 4 test fixture (DECISIONS 24):
    each degraded band is the signal's range over the calibration split's full windows,
    each unsafe band that range widened by half its width. It exists only so the runner
    (and the node in milestone 6) has thresholds to run with, and its header says so.
    A test recomputes every value from the committed replay and fails if any differs.
    With it, clean frames are already out of NOMINAL: on both ramps, 81 of the 171 clean
    frames after warm-up are DEGRADED. Milestone 7 replaces the file with
    `config/baseline.yaml`.
30. **Two determinism tests** (milestone 5, brief section 7 step 5). A gtest writes both
    committed ramps twice through `write_offline_csv` and compares the strings. A CTest
    script runs the built `offline_runner` binary twice on `noise_ramp` and compares the
    files with `cmake -E compare_files`, so the executable, the config loading and the
    file writing are covered too, not only the library.
31. **The two nodes are components in one shared library** (milestone 6).
    `confidence_monitor_ros` holds the message conversions, `MonitorNode` and `ReplayNode`;
    `rclcpp_components_register_node` registers both and generates the `monitor_node` and
    `replay_node` executables, so the nodes can also be loaded into one container process
    later without code changes. The core and config libraries stay ROS-free; they are built
    as position-independent static libraries so the shared library can link them.
32. **Node parameters are all required, read-only and checked like the YAML loader**
    (milestone 6). Every parameter is declared with no default, so a key missing from the
    file is an error, not a silent value in code (brief section 5). After declaring, the
    node fails if the parameter file sets any parameter it did not declare (DECISIONS 26).
    An integer is accepted where a number is expected (`temperature: 1`), as in the
    loader, and integers have the same lower limits. The node-only keys (`input_topic`,
    `output_topic`, `class_filter`, `tick_period_ms`) are listed once in `config.hpp`; the
    loader accepts them so `offline_runner` can read the same `monitor.yaml`, but does not
    read them. `thresholds_file` is not in `monitor.yaml`: the launch file sets it, because
    its path depends on where the package is installed. A test builds the node from
    `monitor.yaml` and checks that its `MonitorParams` equal `load_monitor_params` field
    by field.
33. **Input conversion** (milestone 6). For each `Detection2D` the hypothesis with the
    highest score is used (the first on a tie); Faster R-CNN gives one per box, other
    detectors may give several. The class filter (DECISIONS 16) matches `class_id` as an
    exact string, so it also works for a detector that publishes names; in `monitor.yaml`
    the COCO ids are quoted, or ROS 2 would read them as integers and the node would
    reject the list. A test checks the list against `driving_class_ids` in the replay
    manifest. `Detection::class_id` gets the id when it is a decimal integer and -1
    otherwise; the core never reads it. Boxes convert xyxy <-> center/size, `theta` is
    ignored, and the round trip is exact to 1e-9 px (the monitor never reads boxes).
34. **A malformed message is rejected whole and is not a frame** (milestone 6). A detection
    with no hypothesis, or any hypothesis with a score that is not a finite value in
    [0, 1], rejects the message, even on a class the filter would drop. Dropping only the
    bad detection would change the counts S2 reads without saying so, and the core
    rejects such scores anyway. The node logs a throttled warning and publishes nothing;
    if bad input continues, the staleness check takes the monitor to NO_INPUT, which is
    the safe direction.
35. **Time and QoS** (milestone 6). A frame is timed by the node's clock when it arrives,
    not by its header stamp: staleness is about arrival, and a stamp set by another
    machine's clock can be off. The node clock follows `use_sim_time`, which the tests
    use. MonitorState's header carries the input's own stamp and frame id (brief
    section 6.4). The input subscription is best effort, depth 5 (`SensorDataQoS`), the
    usual profile for sensor streams; a best-effort subscription also accepts a
    reliable publisher. The cost: a message dropped by best effort is a frame the
    monitor never sees, so the ROS run can differ from `offline_runner` under load. The
    output and the replay publisher are reliable, depth 10.
36. **A tick timer checks staleness and sends a heartbeat** (milestone 6). Every
    `tick_period_ms` (100 ms) of node time the node calls `Monitor::on_tick` and publishes
    if the state changed (input went stale) or nothing was published for a whole tick
    period. A consumer therefore hears from the monitor at least 10 times a second even
    when the detector has stopped; silence means the monitor itself is gone, which the
    consumer has to catch with its own timeout. A tick message is stamped with the tick's
    time and the last input's frame id. An empty signal (S1 or S3 with nothing to
    average, or all three before any frame) is published as NaN.
37. **replay_node loads the whole scenario first, waits for a subscriber, and stops at the
    end** (milestone 6). Loading everything before publishing means a missing replay
    file fails at start, not halfway through. The first frame waits until something
    subscribes (`wait_for_subscriber`), so the start of a scenario is not lost while the
    monitor is being discovered. The scenario does not loop: the demo ends with the
    monitor going to NO_INPUT, which shows the staleness check. The frame rate comes
    from the scenario file. The committed replay data (about 4 MB) is installed with the
    package, so the launch file finds it from any workspace path.
38. **Node tests run in-process on simulated time** (milestone 6, brief section 5). The
    test publishes `/clock`, sets `use_sim_time`, and advances time itself, so timers and
    staleness never depend on the wall clock; wall time only limits how long a wait may
    take before the test fails. Each node test runs in its own `ROS_DOMAIN_ID`, so tests
    in parallel or a demo in the same Codespace cannot interfere. The main check feeds
    all 700 `noise_ramp` frames through `monitor_node` and compares every MonitorState
    with the core run directly: state, cause, signals, frames in state, reason and stamp
    must be identical. In a live `ros2 launch` of `noise_ramp` in the Jazzy image (wall
    clock, 10 Hz), the state changed at the same steps as in `offline_runner` (29, 72,
    129, 176, 336, 391, 429, 526, 534) and went to NO_INPUT 554 ms after the last frame.
    With the provisional thresholds (DECISIONS 29) that still includes DEGRADED on clean
    frames; milestone 7 sets the real thresholds.
39. **Thresholds come from a random half of the evaluation clean images, plus the
    calibration split** (milestone 7; replaces DECISIONS 29 and
    `config/baseline_provisional.yaml`). DECISIONS 24 showed that bands from the 250
    calibration images alone flag most evaluation clean windows. The 750 evaluation clean
    images are now split at random (seeded, `results/calibration/split.csv`) into a
    calibration half and a held-out half of 375 each. Thresholds are fitted on a pool of
    the calibration half plus the 250-image calibration split (625 images); the held-out
    half, clean and under every corruption, is only used to report results. This departs
    from brief section 6.5 ("the evaluation split is not used to choose any threshold"):
    half of it now is, and the other half is never. Dhrgam chose this plan on 2026-12-21.
    The variant without the calibration split (`all_w30_eval_only`) is in the curve; it
    gives 6.0% held-out false alarms at the 5% target against 4.8% with it.
40. **The split is random, not the first and second half of the image order.** The
    replay keeps detector-reliability's image order, which is sorted by COCO image id,
    and content drifts along it: in a prototype, 30-image windows from the first 375
    images averaged 9.8 kept detections per frame (S2) against 7.5 for the last 375, more
    than one standard deviation of S2 between windows. A contiguous split would
    have calibrated on different scenes from the ones it was tested on. The same drift
    runs through the committed ramps, which play images in that order: part of the S2 drop
    along `noise_ramp` and `fog_ramp` is content, not corruption. Milestone 8 has to
    allow for that. Held-out streams in this milestone play the images in random orders.
41. **Random numbers come from SplitMix64, written out in `calibration.cpp`.** Its output
    is fixed by its definition, and the shuffle and bounded draw built on it are too, so a
    seed gives the same split, windows and streams with any compiler. `std::shuffle` and
    the `std::` distributions are implementation-defined. Each use of the master seed
    gets its own derived seed (split 1, final windows 2, held-out streams 4, separation
    windows 5, cross-validation repeat r: 1000 + r, 2000 + r, 3000 + r).
42. **One-sided bands, in the directions the brief gives each signal** (brief section
    6.3): S1 alarms low, S2 alarms low (silent misses), S3 alarms high (noisier scores).
    A second side on each signal would add false alarms for a direction no failure mode
    predicts. S1's direction also matches what DECISIONS 17 recorded under noise, which
    was measured on corrupted data, so the choice is not blind; `all_w30_two_sided`
    (every signal both ways) is in the curve for comparison.
43. **The threshold rule** (brief section 6.5). 20,000 windows of 30 distinct images are
    drawn at random from the pool. A tail count k puts each lower bound at the k-th
    smallest window value and each upper bound at the k-th largest, so at most k of
    the 20,000 windows (k / 20,000) fall outside each bound: percentiles, not min/max.
    The unsafe bands use k / 10, ten times deeper in the tail. k is chosen from the
    calibration pool alone by cross-validation of the whole monitor, hysteresis
    included: the pool is halved at random 10 times; bounds come from windows resampled
    on one half; 40 random orders of the other half are played through `Monitor`; the
    share of frames after warm-up that are not NOMINAL is averaged. k is the largest
    candidate (candidates 0, 1, 2, ... growing by a quarter) before the first whose
    average exceeds the 5% target. Reasons:
    - The target is the brief's false-alarm rate (section 6.6: share of clean frames
      after warm-up not in NOMINAL), not a window breach rate. The two differ by a lot:
      one image far out of the ordinary sits in 30 consecutive windows, and k_down = 30
      holds the alarm 30 more frames, so a 1% window breach rate becomes several percent
      of frames.
    - Fitting k on the same images it is scored on overfits: in a prototype, bounds set
      to give 5% on the calibration half gave 26% on the held-out half, because the
      bounds sit just past the calibration half's own most unusual images. The
      cross-validated rule scores every candidate on images its bounds were not fitted
      on. On the held-out half it lands at 4.8% for the 5% target (estimate 4.5%).
44. **Results are on held-out streams, measured with the full monitor.** For each
    condition, 100 random orders of the 375 held-out images are played (the same orders
    for every condition, so conditions differ only by the corruption), and the curve
    reports the share of frames after warm-up not NOMINAL and UNSAFE
    (`results/calibration/operating_curve.csv`, operating points 1%, 2%, 5%, 10%, 20% and
    30%, eight variants). `signal_separation.csv` shows, before any threshold, how far
    each signal's windows move from clean windows of the same held-out images (AUC).
    Detection delay and precision/recall tracking come in milestone 8; any GT-based
    scoring there must leave out crowd-ignored detections (DECISIONS 6).
45. **Finding: the monitor catches Gaussian noise and does not catch fog** (baseline
    `all_w30`, held-out, 5% target). Clean frames not NOMINAL: 4.8% (0.3% UNSAFE). Noise
    levels 1-5: 38%, 78%, 99.4%, 100%, 100%. Fog levels 1-5: 8.1%, 5.2%, 6.2%, 5.5%,
    6.0%, the same as clean. No variant separates fog at a low false-alarm rate: the best,
    S3 alone with a 60-frame window, flags 21% of fog 5 frames at 3.4% clean. The window
    statistics say why. Under fog S1 does not move at all (AUC 0.48-0.52), and S3 and S2
    move a little (fog 5: AUC 0.68 for S3, 0.70 for S2), less than the scene-to-scene
    spread of a 30-image COCO window. The milestone 7 plan expected confidence signals to
    see fog better than counts; S1 does not, and S2 moves most, but its clean spread is
    too wide for a low-false-alarm bound. This is detector-reliability's "silent miss"
    mode: fog lowers recall without leaving a footprint in confidence or counts that a
    window of unrelated images can show. It is a result, and the thresholds were not tuned
    to hide it.
46. **The baseline stays the brief's configuration** (`all_w30`: S1-S3, W = 30); the other
    variants are for comparison and were not used to pick it, because choosing signals
    by their detection rates would tune on corrupted data. What the comparison shows at
    the 5% target: S3 alone does as well as all three on noise with fewer false alarms
    (2.9%); S2 alone catches almost nothing below noise level 5; a 60-frame window raises
    noise level 1 from 38% to 53% and level 2 from 78% to 95%, at the cost of a longer
    delay, which milestone 8 measures. A change of signals or window is the author's call.
47. **`calibrate_baseline` writes `config/baseline.yaml`, and a test recomputes it.** The
    tool reads `config/calibration.yaml` (every setting of the rule, the variants and the
    conditions) and `monitor.yaml` (window, scores, hysteresis), and fails if the baseline
    variant's window differs from `monitor.yaml`'s. `test_baseline_replay_data` reruns the
    baseline variant's cross-validation and compares every threshold exactly, checks
    `split.csv` against the seeded split, and checks the curve's clean and fog 5 rows at
    the operating point. With `config/baseline.yaml`, both ramps are NOMINAL on all 171
    clean frames after warm-up; `noise_ramp` goes to UNSAFE at step 336 (noise level 2),
    and `fog_ramp` shows DEGRADED for only 39 of its 500 fog frames. The ramps' clean
    images include calibration images, so those 171 frames are not a held-out result.
48. **Disclosure: the evaluation data was looked at while designing the rule.** A Python
    prototype measured held-out rates for several rules, windows and signal sets before
    the C++ tool existed, on a different random split (another generator and seed). That
    is how the overfitting in DECISIONS 43 and the fog result were first seen. The
    committed numbers come from a fresh split, and no committed setting was picked by its
    held-out score; the 5% target, the rule and the baseline variant follow the plan
    from 2026-12-21 and the brief.
