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

In a new notebook with a CPU runtime (no GPU is used), run these cells top to bottom.

**1. Mount Drive.** In the popup, pick the Google account that ran the detector-reliability Colab, and tick every permission box.

```python
from google.colab import drive
drive.mount("/content/drive")
```

**2. Get the code.** detector-reliability at tag v1.0 (with its dependencies), and this repository.

```bash
!git clone -q --depth 1 --branch v1.0 https://github.com/dhrgam79/detector-reliability
!pip install -q -e detector-reliability
!git clone -q --depth 1 https://github.com/dhrgam79/perception-confidence-monitor
```

**3. Download the COCO annotations** from the official site (about 250 MB; only the val2017 file is kept).

```bash
!mkdir -p /content/coco && cd /content/coco && wget -q http://images.cocodataset.org/annotations/annotations_trainval2017.zip && unzip -q -o annotations_trainval2017.zip annotations/instances_val2017.json && rm annotations_trainval2017.zip && ls -l annotations
```

**4. Find the cache folder in Drive.** It stops with a message if there is none or more than one.

```python
import pathlib, subprocess
hits = subprocess.run(
    ["find", "/content/drive/MyDrive", "-path", "*/cache/evaluation/clean.pt"],
    capture_output=True, text=True,
).stdout.splitlines()
print("\n".join(hits) or "No cache/evaluation/clean.pt in this Drive.")
assert len(hits) == 1, (
    "Expected exactly one cache folder. If none, this Drive is not the account that ran "
    "detector-reliability: run drive.flush_and_unmount(), then cell 1 again with that account."
)
CACHE = str(pathlib.Path(hits[0]).parents[1])
OUT = str(pathlib.Path(CACHE).parent / "replay_export")
print("cache: ", CACHE)
print("output:", OUT)
```

**5. Run the export.** One line per condition; it writes nothing if any check fails.

```bash
!python perception-confidence-monitor/tools/export_replay.py --detrel-repo detector-reliability --cache-dir "{CACHE}" --annotations /content/coco/annotations/instances_val2017.json --out-dir "{OUT}"
```

**6. Check the result.** Expect 24 files and the two clean counts 10605 and 3791.

```python
import json
m = json.loads((pathlib.Path(OUT) / "manifest.json").read_text())
print(len(m["files"]), "files written to", OUT)
for name, c in m["checks"]["counts"].items():
    print(f"{name}: exported {c['exported']}, summary.csv {c['summary_csv']}")
```

The 24 CSVs plus `manifest.json` (about 4 MB) land in a `replay_export` folder next to the cache in Drive. Copy them into `data/replay/` in this repository.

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
