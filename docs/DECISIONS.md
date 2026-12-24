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
