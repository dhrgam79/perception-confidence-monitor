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
