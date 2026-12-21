# Exporting the replay data (milestone 2, one time)

The committed files in `data/replay/` come from detector-reliability's cached Faster R-CNN
detections. You do not need to run this to build, test or demo the monitor. It is
documented so the data can be reproduced.

`tools/export_replay.py` loads each `.pt` cache file with detector-reliability's own code
(pinned at tag `v1.0`), labels every detection TP / FP / crowd-ignored with its COCO
matcher, and writes gzip CSVs plus `manifest.json`. It stops, writing nothing, if any
check fails (see the script's docstring and `docs/DECISIONS.md` entry 9).

## Inputs

- detector-reliability's cache from its Colab run of 2026-11-15:
  `cache/calibration/clean.pt` and `cache/evaluation/{clean, gaussian_noise_1..5, fog_1..5}.pt`,
  in the Google Drive of the account that ran it.
- COCO val2017 `instances_val2017.json` (annotations only, no images), downloaded in
  Colab from the official COCO site, the same URL detector-reliability's config uses.
  Its SHA-256 must equal `annotations_sha256` in detector-reliability's
  `results/split.json`; the script stops if it does not.

## Run in Colab

A CPU runtime is enough; no GPU is used.

1. Mount Drive. Pick the Google account that ran the detector-reliability Colab, and
   allow every permission on the consent page.

```python
from google.colab import drive
drive.mount("/content/drive")
```

2. Find the cache folder, so no Drive path has to be typed by hand. It stops with a
   message if the mounted Drive has no cache, or more than one.

```python
import pathlib, subprocess
hits = subprocess.run(
    ["find", "/content/drive/MyDrive", "-path", "*/cache/evaluation/clean.pt"],
    capture_output=True, text=True,
).stdout.splitlines()
print("\n".join(hits) or "no cache/evaluation/clean.pt in this Drive")
assert len(hits) == 1, (
    "Expected exactly one cache folder. If none: this is not the Google account that ran "
    "detector-reliability; run drive.flush_and_unmount() and mount again with that account."
)
CACHE = str(pathlib.Path(hits[0]).parents[1])
OUT = str(pathlib.Path(CACHE).parent / "replay_export")
print("cache:", CACHE)
print("output:", OUT)
```

3. Get the code and the COCO annotations (about 250 MB download, one file extracted).

```bash
!git clone --depth 1 --branch v1.0 https://github.com/dhrgam79/detector-reliability
!pip install -q -e detector-reliability
!git clone --depth 1 https://github.com/dhrgam79/perception-confidence-monitor
!mkdir -p /content/coco && cd /content/coco && wget -q http://images.cocodataset.org/annotations/annotations_trainval2017.zip && unzip -q -o annotations_trainval2017.zip annotations/instances_val2017.json && ls -l annotations
```

4. Run the export.

```bash
!python perception-confidence-monitor/tools/export_replay.py --detrel-repo detector-reliability --cache-dir "{CACHE}" --annotations /content/coco/annotations/instances_val2017.json --out-dir "{OUT}"
```

It prints one line per condition and ends with `wrote 24 files ... and manifest.json`.
The 24 CSVs plus the manifest are about 4 MB and land in a `replay_export` folder next to
the cache in Drive. Copy them into `data/replay/` in this repository.

If an input path is wrong, the script lists every missing file at once and writes nothing.

Optional: run the export's tests, including the end-to-end ones that need `detrel`:

```bash
!pip install -q pytest
!cd perception-confidence-monitor && python -m pytest -q tools/tests
```

## Output format

`data/replay/{split}/{condition}.csv.gz`, one row per driving-class detection, in
detector order (descending score) within each frame:

| column | meaning |
|---|---|
| `frame_index` | position of the image in `results/split.json` order, from 0 |
| `image_id` | COCO image id |
| `class_id` | COCO category id (one of the 8 driving classes) |
| `score` | raw detector score, >= 0.05 |
| `x_min, y_min, x_max, y_max` | box in original-image pixels |
| `tp` | 1 if matched to a ground-truth box (IoU 0.5, COCO protocol); **evaluation only** |
| `ignored` | 1 if matched to a COCO crowd region (neither TP nor FP); **evaluation only** |

`data/replay/{split}/{condition}_frames.csv.gz`, one row per image, including images with
no detections: `frame_index, image_id, n_gt_driving` (non-crowd driving ground-truth boxes),
`n_det` (driving detections in the frame).

The monitor reads only `frame_index` to `y_max`. `tp` and `ignored` are ground truth and
are used only by the offline evaluation (milestone 8).

## Data licences

Detections come from torchvision's COCO-trained Faster R-CNN weights (BSD-3-Clause). TP
flags and ground-truth counts are derived from the COCO annotations (CC BY 4.0, COCO
Consortium). No COCO images are in this repository.
