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
  `cache/calibration/clean.pt` and `cache/evaluation/{clean, gaussian_noise_1..5, fog_1..5}.pt`.
- COCO val2017 `instances_val2017.json` (annotations only, no images). Its SHA-256 must
  equal `annotations_sha256` in detector-reliability's `results/split.json`.

## Run in Colab

A CPU runtime is enough; no GPU is used. Mount the Google Drive account that holds the
cache. Adjust the three Drive paths if your folders are named differently (the Files pane
on the left shows them).

```python
from google.colab import drive
drive.mount("/content/drive")
```

```bash
!git clone --depth 1 --branch v1.0 https://github.com/dhrgam79/detector-reliability
!pip install -q -e detector-reliability
!git clone --depth 1 https://github.com/dhrgam79/perception-confidence-monitor
```

```bash
!python perception-confidence-monitor/tools/export_replay.py \
  --detrel-repo detector-reliability \
  --cache-dir "/content/drive/MyDrive/project/PROJECT_BRIEF_detector-reliability/colab/cache" \
  --annotations "/content/drive/MyDrive/project/PROJECT_BRIEF_detector-reliability/colab/data/coco/annotations/instances_val2017.json" \
  --out-dir "/content/drive/MyDrive/project/PROJECT_BRIEF_detector-reliability/colab/replay_export"
```

It prints one line per condition and ends with `wrote 24 files ... and manifest.json`.
The 24 CSVs plus the manifest are about 4 MB. Copy the contents of `replay_export/` into
`data/replay/` in this repository.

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
