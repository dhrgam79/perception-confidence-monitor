#!/usr/bin/env python3
# Copyright 2026 Dhrgam AL Kafaf
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Export detector-reliability's cached detections to replay CSVs (one-time, Colab).

The C++ monitor cannot read detector-reliability's ``.pt`` cache files (pickled PyTorch
archives), so this script converts them once to plain gzip CSV and adds offline TP flags
by re-using detector-reliability's own COCO matching (brief section 6.1). Only the
exported CSVs and the manifest go into this repo.

Checks, all before anything is written (any failure stops the export):

1. Every input file exists (all missing paths are listed at once), and the
   detector-reliability checkout is exactly tag ``v1.0`` and is the code ``detrel`` is
   imported from.
2. The COCO annotation file has the SHA-256 recorded in detector-reliability's split.
3. Each cache file's ``meta`` equals what detector-reliability v1.0 itself requires for a
   cache hit (``detrel.model.cache_metadata`` from ``configs/default.yaml``), and its images
   are in ``results/split.json`` order.
4. For every exported evaluation condition, the driving-class detection count at the
   inference threshold (crowd-ignored detections excluded, as detector-reliability counts
   them) equals ``n_det_t0.05`` in ``results/summary.csv``; for clean that is 10,605.
   The clean driving ground-truth count must equal ``n_gt`` there (3,791).

The helpers above ``main`` use only the standard library, so they are unit-tested in CI
without PyTorch. Everything that needs ``detrel`` (and so PyTorch) is imported inside the
functions below the "detrel adapter" line.

Output, per split and condition (brief section 6.2):

* ``{split}/{condition}.csv.gz``: one row per driving-class detection,
  ``frame_index,image_id,class_id,score,x_min,y_min,x_max,y_max,tp,ignored``.
* ``{split}/{condition}_frames.csv.gz``: one row per image, including images with no
  detections, ``frame_index,image_id,n_gt_driving,n_det``.
* ``manifest.json``: source tag and commit, export date, checks, row counts and SHA-256.
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import gzip
import hashlib
import io
import json
import subprocess
import sys
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

SOURCE_REPO = "https://github.com/dhrgam79/detector-reliability"
SOURCE_TAG = "v1.0"
MANIFEST_VERSION = 1
CLEAN = "clean"

DETECTION_HEADER = (
    "frame_index",
    "image_id",
    "class_id",
    "score",
    "x_min",
    "y_min",
    "x_max",
    "y_max",
    "tp",
    "ignored",
)
FRAME_HEADER = ("frame_index", "image_id", "n_gt_driving", "n_det")

# The conditions the monitor's two scenarios need (brief sections 3 and 6.7).
DEFAULT_CONDITIONS = (
    "calibration/clean",
    "evaluation/clean",
    *(f"evaluation/gaussian_noise_{s}" for s in range(1, 6)),
    *(f"evaluation/fog_{s}" for s in range(1, 6)),
)


class ExportError(RuntimeError):
    """A check failed; nothing is written."""


@dataclass(frozen=True)
class MatchedDetection:
    """One detection with its offline ground-truth label.

    Attributes:
        class_id: COCO category id.
        score: Raw detector score.
        box: ``(x_min, y_min, x_max, y_max)`` in original-image pixels.
        tp: Matched to a non-crowd ground-truth box (COCO protocol, IoU 0.5).
        ignored: Matched to a crowd region, so neither TP nor FP.
    """

    class_id: int
    score: float
    box: tuple[float, float, float, float]
    tp: bool
    ignored: bool


@dataclass(frozen=True)
class MatchedFrame:
    """One image: its detections (all classes, detector order) and driving GT count."""

    image_id: int
    detections: tuple[MatchedDetection, ...]
    n_gt_driving: int


@dataclass(frozen=True)
class ConditionTables:
    """The two CSV tables of one split and condition."""

    split: str
    condition: str
    detection_rows: list[tuple[Any, ...]]
    frame_rows: list[tuple[Any, ...]]
    n_kept: int
    n_gt_driving: int


# ------------------------------------------------------------------ pure helpers


def parse_condition(key: str) -> tuple[str | None, int]:
    """Split a condition key such as ``fog_3`` into ``("fog", 3)``; ``clean`` is ``(None, 0)``.

    Raises:
        ExportError: If the key is not ``clean`` and does not end in ``_<severity>``.
    """
    if key == CLEAN:
        return None, 0
    name, _, severity = key.rpartition("_")
    if not name or not severity.isdigit():
        raise ExportError(f"not a condition key: {key!r}")
    return name, int(severity)


def parse_selection(item: str) -> tuple[str, str]:
    """Split ``split/condition`` (e.g. ``evaluation/fog_3``) into its two parts."""
    split, sep, condition = item.partition("/")
    if not sep or split not in ("calibration", "evaluation") or not condition:
        raise ExportError(f"expected calibration/<condition> or evaluation/<condition>: {item!r}")
    parse_condition(condition)
    return split, condition


def check_meta(stored: Mapping[str, Any], expected: Mapping[str, Any], source: str) -> None:
    """Require a cache file's ``meta`` to equal detector-reliability's expected ``meta``.

    Equality of the whole dict is exactly detector-reliability's own cache-hit rule.

    Raises:
        ExportError: Naming every differing key with both values.
    """
    keys = sorted(set(stored) | set(expected))
    diffs = [k for k in keys if stored.get(k) != expected.get(k)]
    if diffs:
        detail = "; ".join(
            f"{k}: file={stored.get(k)!r} expected={expected.get(k)!r}" for k in diffs
        )
        raise ExportError(f"{source}: meta does not match detector-reliability v1.0 ({detail})")


def check_image_order(image_ids: Sequence[int], expected: Sequence[int], source: str) -> None:
    """Require the file's images to be exactly the split's images, in split.json order."""
    if list(image_ids) != list(expected):
        raise ExportError(
            f"{source}: image ids differ from results/split.json "
            f"({len(image_ids)} in file, {len(expected)} in split)"
        )


def condition_tables(
    split: str,
    condition: str,
    frames: Sequence[MatchedFrame],
    driving_ids: Iterable[int],
    score_threshold: float,
) -> ConditionTables:
    """Build the detection and frame tables of one condition.

    Only driving-class detections are kept (brief section 11, D5); every frame gets a row,
    so an image with no detections still exists for the count signal. ``frame_index`` is
    the image's position in ``frames``, which is split.json order.

    ``n_kept`` counts what detector-reliability's ``n_det_t<threshold>`` counts: driving
    detections with ``score >= score_threshold`` that are not crowd-ignored.
    """
    driving = set(driving_ids)
    det_rows: list[tuple[Any, ...]] = []
    frame_rows: list[tuple[Any, ...]] = []
    n_kept = 0
    n_gt = 0
    for index, frame in enumerate(frames):
        kept = [d for d in frame.detections if d.class_id in driving]
        for d in kept:
            if d.tp and d.ignored:
                raise ExportError(f"image {frame.image_id}: a detection is both TP and ignored")
            det_rows.append(
                (
                    index,
                    frame.image_id,
                    d.class_id,
                    _num(d.score),
                    *(_num(v) for v in d.box),
                    int(d.tp),
                    int(d.ignored),
                )
            )
            if d.score >= score_threshold and not d.ignored:
                n_kept += 1
        frame_rows.append((index, frame.image_id, frame.n_gt_driving, len(kept)))
        n_gt += frame.n_gt_driving
    return ConditionTables(split, condition, det_rows, frame_rows, n_kept, n_gt)


def _num(value: float) -> str:
    """Format a float32-derived value with 9 significant digits (round-trips float32)."""
    return f"{value:.9g}"


def read_summary_count(
    summary_csv: Path, corruption: str, severity: int, scope: str, column: str
) -> int:
    """Read one integer from detector-reliability's ``results/summary.csv``.

    Raises:
        ExportError: If there is not exactly one matching row, or the column is missing.
    """
    with summary_csv.open(newline="", encoding="utf-8") as f:
        rows = [
            r
            for r in csv.DictReader(f)
            if r["corruption"] == corruption
            and int(r["severity"]) == severity
            and r["scope"] == scope
        ]
    if len(rows) != 1:
        raise ExportError(
            f"{summary_csv.name}: {len(rows)} rows for {corruption},{severity},{scope}"
        )
    if column not in rows[0]:
        raise ExportError(f"{summary_csv.name}: no column {column!r}")
    return int(rows[0][column])


def check_count(actual: int, expected: int, what: str) -> None:
    """Stop on a count mismatch."""
    if actual != expected:
        raise ExportError(f"sanity check failed: {what} is {actual}, summary.csv says {expected}")


def gzip_csv_bytes(header: Sequence[str], rows: Iterable[Sequence[Any]]) -> bytes:
    """Encode rows as gzip CSV, byte-identical across runs (no timestamp or name in header)."""
    text = io.StringIO()
    writer = csv.writer(text, lineterminator="\n")
    writer.writerow(header)
    writer.writerows(rows)
    out = io.BytesIO()
    with gzip.GzipFile(filename="", mode="wb", fileobj=out, mtime=0, compresslevel=9) as gz:
        gz.write(text.getvalue().encode("utf-8"))
    return out.getvalue()


def sha256_bytes(data: bytes) -> str:
    """Hex SHA-256 of a byte string."""
    return hashlib.sha256(data).hexdigest()


def sha256_file(path: Path) -> str:
    """Hex SHA-256 of a file, read in chunks."""
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def encode_outputs(tables: Sequence[ConditionTables]) -> dict[str, tuple[bytes, int]]:
    """Map relative output path -> (file bytes, data row count) for every table."""
    files: dict[str, tuple[bytes, int]] = {}
    for t in tables:
        base = f"{t.split}/{t.condition}"
        files[f"{base}.csv.gz"] = (
            gzip_csv_bytes(DETECTION_HEADER, t.detection_rows),
            len(t.detection_rows),
        )
        files[f"{base}_frames.csv.gz"] = (
            gzip_csv_bytes(FRAME_HEADER, t.frame_rows),
            len(t.frame_rows),
        )
    return files


def build_manifest(
    *,
    source_commit: str,
    export_date: str,
    tables: Sequence[ConditionTables],
    files: Mapping[str, tuple[bytes, int]],
    sources: Mapping[str, str],
    annotations_sha256: str,
    checks: Mapping[str, Any],
    driving_ids: Sequence[int],
    iou_threshold: float,
) -> dict[str, Any]:
    """Build the JSON record of what was exported, from what, and which checks passed."""
    return {
        "version": MANIFEST_VERSION,
        "source": {"repo": SOURCE_REPO, "tag": SOURCE_TAG, "commit": source_commit},
        "export_date": export_date,
        "driving_class_ids": sorted(driving_ids),
        "matching": {
            "protocol": "COCO greedy, crowd regions ignored",
            "iou_threshold": iou_threshold,
        },
        "annotations_sha256": annotations_sha256,
        "columns": {"detections": list(DETECTION_HEADER), "frames": list(FRAME_HEADER)},
        "conditions": [f"{t.split}/{t.condition}" for t in tables],
        "checks": dict(checks),
        "files": {
            path: {
                "rows": rows,
                "sha256": sha256_bytes(data),
                **({"source_sha256": sources[path]} if path in sources else {}),
            }
            for path, (data, rows) in sorted(files.items())
        },
    }


def write_outputs(
    out_dir: Path, files: Mapping[str, tuple[bytes, int]], manifest: dict[str, Any]
) -> None:
    """Write every CSV and then the manifest (last, so a partial export has no manifest)."""
    for rel, (data, _) in files.items():
        path = out_dir / rel
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    (out_dir / "manifest.json").write_text(json.dumps(manifest, indent=1) + "\n", encoding="utf-8")


def check_inputs(
    detrel_repo: Path, cache_dir: Path, annotations: Path, selections: Sequence[tuple[str, str]]
) -> None:
    """Check that every input path exists before any slow step, and list all that do not.

    Raises:
        ExportError: Naming each missing path, so a wrong folder is fixed in one go.
    """
    missing = [
        str(p)
        for p in (
            detrel_repo / "configs" / "default.yaml",
            detrel_repo / "results" / "split.json",
            detrel_repo / "results" / "summary.csv",
            annotations,
            *(cache_dir / split / f"{condition}.pt" for split, condition in selections),
        )
        if not p.is_file()
    ]
    if missing:
        raise ExportError(
            f"{len(missing)} input file(s) not found; check the --detrel-repo, --cache-dir "
            "and --annotations paths:\n  " + "\n  ".join(missing)
        )


# --------------------------------------------------------------- detrel adapter


def check_source_checkout(repo: Path) -> str:
    """Require ``repo`` to be a clean checkout of tag v1.0 that ``detrel`` is imported from.

    Returns:
        The commit hash.
    """

    def git(*args: str) -> str:
        return subprocess.run(
            ["git", "-C", str(repo), *args], check=True, capture_output=True, text=True
        ).stdout.strip()

    head = git("rev-parse", "HEAD")
    tag = git("rev-parse", f"{SOURCE_TAG}^{{commit}}")
    if head != tag:
        raise ExportError(f"{repo} is at {head[:12]}, not {SOURCE_TAG} ({tag[:12]})")
    if git("status", "--porcelain", "--untracked-files=no"):
        raise ExportError(f"{repo} has local changes to tracked files")
    import detrel

    src = (repo / "src").resolve()
    if src not in Path(detrel.__file__).resolve().parents:
        raise ExportError(
            f"detrel is imported from {detrel.__file__}, not from {src}; run: pip install -e {repo}"
        )
    return head


def match_condition(
    pt_path: Path, ground_truth: Mapping[int, Any], driving_ids: Iterable[int], iou_threshold: float
) -> tuple[dict[str, Any], list[MatchedFrame]]:
    """Load one cache file and label every detection with detector-reliability's matcher.

    Matching runs on all classes and is then filtered to driving classes when the tables
    are built; matching is per class, so this equals detector-reliability's
    ``match_detections(..., class_ids=driving)``.
    """
    import numpy as np
    from detrel.matching import match_image
    from detrel.model import load_detections

    driving = np.array(sorted(set(driving_ids)))
    meta, dets = load_detections(pt_path)
    frames = []
    for d in dets:
        gt = ground_truth[d.image_id]
        m = match_image(d.boxes, d.labels, d.scores, gt, iou_threshold)
        n_gt = int((np.isin(gt.labels, driving) & ~gt.iscrowd).sum())
        frames.append(
            MatchedFrame(
                image_id=d.image_id,
                detections=tuple(
                    MatchedDetection(int(c), float(s), tuple(float(v) for v in b), bool(t), bool(i))
                    for c, s, b, t, i in zip(
                        d.labels.tolist(),
                        d.scores.tolist(),
                        d.boxes.tolist(),
                        m.tp.tolist(),
                        m.ignored.tolist(),
                        strict=True,
                    )
                ),
                n_gt_driving=n_gt,
            )
        )
    return meta, frames


def run(args: argparse.Namespace) -> dict[str, Any]:
    """Run every check, then write the export. Returns the manifest."""
    repo = args.detrel_repo.resolve()
    selections = [parse_selection(c) for c in args.conditions]
    check_inputs(repo, args.cache_dir, args.annotations, selections)

    from detrel.config import load_config
    from detrel.data import ground_truth, load_annotations
    from detrel.model import cache_metadata

    commit = check_source_checkout(repo)
    cfg = load_config(repo / "configs" / "default.yaml")
    split_ids = json.loads((repo / "results" / "split.json").read_text(encoding="utf-8"))
    summary_csv = repo / "results" / "summary.csv"
    driving_ids = sorted(cfg["data"]["driving_classes"].values())
    iou = float(cfg["matching"]["iou_threshold"])
    threshold = float(cfg["model"]["score_threshold"])
    column = f"n_det_t{threshold:g}"

    ann_sha = sha256_file(args.annotations)
    if ann_sha != split_ids["annotations_sha256"]:
        raise ExportError(
            f"{args.annotations} has SHA-256 {ann_sha}, split.json expects "
            f"{split_ids['annotations_sha256']}"
        )
    coco = load_annotations(args.annotations)
    gt = ground_truth(coco, split_ids["calibration"] + split_ids["evaluation"])

    tables: list[ConditionTables] = []
    sources: dict[str, str] = {}
    checks: dict[str, Any] = {
        "source_checkout": f"{SOURCE_TAG} at {commit}",
        "annotations_sha256": "matches results/split.json",
        "meta": {},
        "counts": {},
    }
    for split, condition in selections:
        pt_path = args.cache_dir / split / f"{condition}.pt"
        source = f"{split}/{condition}.pt"
        corruption, severity = parse_condition(condition)
        meta, frames = match_condition(pt_path, gt, driving_ids, iou)
        expected = cache_metadata(cfg, split, split_ids[split], corruption, severity)
        check_meta(meta, expected, source)
        check_image_order([f.image_id for f in frames], split_ids[split], source)
        checks["meta"][source] = "matches detector-reliability v1.0"
        t = condition_tables(split, condition, frames, driving_ids, threshold)
        if split == "evaluation":
            want = read_summary_count(summary_csv, corruption or CLEAN, severity, "driving", column)
            check_count(t.n_kept, want, f"{source} driving {column}")
            checks["counts"][f"{source} driving {column}"] = {
                "exported": t.n_kept,
                "summary_csv": want,
            }
            if condition == CLEAN:
                want_gt = read_summary_count(summary_csv, CLEAN, 0, "driving", "n_gt")
                check_count(t.n_gt_driving, want_gt, f"{source} driving n_gt")
                checks["counts"][f"{source} driving n_gt"] = {
                    "exported": t.n_gt_driving,
                    "summary_csv": want_gt,
                }
        tables.append(t)
        sha = sha256_file(pt_path)
        sources[f"{split}/{condition}.csv.gz"] = sha
        sources[f"{split}/{condition}_frames.csv.gz"] = sha
        n_ignored = sum(r[-1] for r in t.detection_rows)
        print(
            f"{source}: {len(t.detection_rows)} detections ({n_ignored} crowd-ignored), "
            f"{len(t.frame_rows)} frames, {column} = {t.n_kept}",
            file=sys.stderr,
        )

    if not any(t.split == "evaluation" and t.condition == CLEAN for t in tables):
        raise ExportError("evaluation/clean must be exported: it carries the brief's sanity check")

    files = encode_outputs(tables)
    manifest = build_manifest(
        source_commit=commit,
        export_date=args.export_date,
        tables=tables,
        files=files,
        sources=sources,
        annotations_sha256=ann_sha,
        checks=checks,
        driving_ids=driving_ids,
        iou_threshold=iou,
    )
    write_outputs(args.out_dir, files, manifest)
    return manifest


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    """Command-line arguments; every path is explicit, nothing is hard-coded."""
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument(
        "--detrel-repo",
        type=Path,
        required=True,
        help="detector-reliability checkout at tag v1.0 (pip install -e'd)",
    )
    p.add_argument(
        "--cache-dir",
        type=Path,
        required=True,
        help="folder holding calibration/ and evaluation/ .pt files",
    )
    p.add_argument("--annotations", type=Path, required=True, help="COCO instances_val2017.json")
    p.add_argument("--out-dir", type=Path, required=True, help="where data/replay is written")
    p.add_argument(
        "--conditions",
        nargs="+",
        default=list(DEFAULT_CONDITIONS),
        help="split/condition items (default: the two scenarios' 12 conditions)",
    )
    p.add_argument(
        "--export-date",
        default=dt.datetime.now(dt.timezone.utc).date().isoformat(),
        help="date recorded in the manifest (default: today, UTC)",
    )
    return p.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    """Entry point; prints the reason and exits 1 if any check fails."""
    args = parse_args(argv)
    try:
        manifest = run(args)
    except ExportError as e:
        print(f"export stopped, nothing written: {e}", file=sys.stderr)
        return 1
    n = sum(f["rows"] for k, f in manifest["files"].items() if not k.endswith("_frames.csv.gz"))
    print(
        f"wrote {len(manifest['files'])} files ({n} detection rows) and manifest.json "
        f"to {args.out_dir}",
        file=sys.stderr,
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
