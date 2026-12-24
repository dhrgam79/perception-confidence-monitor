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
"""Score the monitor's states against ground truth (milestone 8, brief section 6.6).

Inputs are the monitor's own outputs, which hold no ground truth (DECISIONS 12, 25):

- ``offline_runner`` CSVs of the scenarios ``noise_ramp``, ``fog_ramp`` and
  ``clean_control`` (the ramps' 700 images, all clean);
- the ``run_step_streams`` CSV of the held-out step streams (config/evaluation.yaml):
  random orders of the 375 held-out images, clean for ``clean_frames`` frames, then
  under one condition.

The replay's labels are joined here by condition and ``frame_index``. Ground truth per
frame is computed over the same trailing window of W frames the monitor uses
(monitor.yaml's ``window_frames``), counting only *kept* detections (calibrated score
>= ``keep_threshold``, as the monitor counts them):

- windowed precision = TP / kept detections that are not crowd-ignored (DECISIONS 6);
- windowed recall = TP / non-crowd driving ground-truth boxes.

Every window is also scored on the *same images, clean* (the reference). The drop
from reference is what the corruption did; the level alone also moves with the scenes
(DECISIONS 40). As a check that this script counts "kept" exactly as the C++ core does,
its windowed kept count must reproduce ``kept_detections_per_frame`` of every ramp row.

Outputs (``--out-dir``), described in results/evaluation/README.md: monitor_metrics.csv,
gt_tracking.csv, gt_alarm_by_drop.csv, gt_correlation.csv, ramps.csv and
ramp_frames/<scenario>.csv. Same inputs give byte-identical files. Needs only the
standard library and PyYAML (in the ROS image).
"""

from __future__ import annotations

import argparse
import csv
import gzip
import io
import math
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from pathlib import Path

import yaml

CLEAN = "evaluation/clean"
ALARM_STATES = frozenset({"DEGRADED", "UNSAFE"})
STATE_LEVEL = {"NOMINAL": 0, "DEGRADED": 1, "UNSAFE": 2}
STATES = ("NO_INPUT", "NOMINAL", "DEGRADED", "UNSAFE")
CONTROL = "clean_control"
# Relative drop from the same images clean: bin edges of gt_alarm_by_drop.csv.
# The first bin is everything below 0 (better than clean), the last everything >= 0.5.
DROP_EDGES = (0.0, 0.1, 0.2, 0.3, 0.5)


class EvaluationError(Exception):
    """An input file is missing, malformed or inconsistent with another."""


# --------------------------------------------------------------------------- helpers


def fmt(value: float | int | None) -> str:
    """CSV text: empty for None, shortest round-trip text for a float."""
    if value is None:
        return ""
    if isinstance(value, bool):
        return str(int(value))
    if isinstance(value, int):
        return str(value)
    return repr(float(value))


def severity(condition: str) -> int:
    """Number after the last underscore, 0 if none (as condition_severity in C++)."""
    tail = condition.rsplit("_", 1)
    return int(tail[1]) if len(tail) == 2 and tail[1].isdigit() else 0


def family(condition: str) -> str:
    """Corruption name without split and severity: ``evaluation/fog_3`` -> ``fog``."""
    name = condition.split("/", 1)[-1]
    head, _, tail = name.rpartition("_")
    return head if tail.isdigit() else name


def calibrate_score(p: float, temperature: float) -> float:
    """``sigmoid(logit(p) / T)``, computed exactly as ``calibrate_score`` in signals.cpp."""
    if p in (0.0, 1.0) or temperature == 1.0:
        return p
    z = (math.log(p) - math.log1p(-p)) / temperature
    return 1.0 / (1.0 + math.exp(-z))


def mean(values: Iterable[float | None]) -> float | None:
    """Mean of the values that are not None; None if there are none."""
    total = 0.0
    n = 0
    for v in values:
        if v is not None:
            total += v
            n += 1
    return total / n if n else None


def relative_drop(value: float | None, reference: float | None) -> float | None:
    """``1 - value / reference``; None if either is missing or the reference is 0."""
    if value is None or reference is None or reference == 0.0:
        return None
    return 1.0 - value / reference


def nearest_rank(sorted_values: Sequence[float], q: float) -> float:
    """The q-quantile by the nearest-rank rule: element ceil(q * n) - 1 (0-based)."""
    if not sorted_values:
        raise ValueError("nearest_rank of an empty list")
    return sorted_values[max(0, math.ceil(q * len(sorted_values)) - 1)]


def censored_quantile(delays: Sequence[int | None], q: float) -> int | None:
    """Nearest-rank quantile of delays where None means "never within the run".

    A miss counts as longer than any delay. None if the quantile falls on a miss
    or there are no delays at all.
    """
    if not delays:
        return None
    ordered = sorted(math.inf if d is None else float(d) for d in delays)
    value = nearest_rank(ordered, q)
    return None if math.isinf(value) else int(value)


def average_ranks(values: Sequence[float]) -> list[float]:
    """Ranks 1..n, ties sharing the mean of their ranks."""
    order = sorted(range(len(values)), key=lambda i: values[i])
    ranks = [0.0] * len(values)
    i = 0
    while i < len(order):
        j = i
        while j + 1 < len(order) and values[order[j + 1]] == values[order[i]]:
            j += 1
        r = (i + j) / 2.0 + 1.0
        for k in range(i, j + 1):
            ranks[order[k]] = r
        i = j + 1
    return ranks


def spearman(x: Sequence[float], y: Sequence[float]) -> float | None:
    """Spearman rank correlation with average ranks; None if either side is constant."""
    if len(x) != len(y):
        raise ValueError("spearman: lists differ in length")
    n = len(x)
    if n < 2:
        return None
    rx = average_ranks(x)
    ry = average_ranks(y)
    mx = sum(rx) / n
    my = sum(ry) / n
    sxy = sum((a - mx) * (b - my) for a, b in zip(rx, ry, strict=True))
    sxx = sum((a - mx) ** 2 for a in rx)
    syy = sum((b - my) ** 2 for b in ry)
    if sxx == 0.0 or syy == 0.0:
        return None
    return sxy / math.sqrt(sxx * syy)


def drop_bin(drop: float) -> int:
    """Index of the gt_alarm_by_drop bin: 0 for drop < 0, len(DROP_EDGES) for >= last."""
    for i, edge in enumerate(DROP_EDGES):
        if drop < edge:
            return i
    return len(DROP_EDGES)


def first_alarm(states: Sequence[str], start: int, alarm: frozenset[str]) -> int | None:
    """Frames from ``start`` to the first state in ``alarm``, counting frame ``start`` as 1.

    None if no state from ``start`` on is in ``alarm``.
    """
    for k in range(start, len(states)):
        if states[k] in alarm:
            return k - start + 1
    return None


# --------------------------------------------------------------------- ground truth


@dataclass(frozen=True)
class FrameTruth:
    """What the replay labels say about one frame's kept detections."""

    n_kept: int  # kept detections, crowd-ignored included: what the monitor counts
    kept_scored: int  # kept and not crowd-ignored: the precision denominator
    kept_tp: int  # kept and matched to a ground-truth box
    n_gt: int  # non-crowd driving ground-truth boxes


@dataclass(frozen=True)
class WindowTruth:
    """Ground truth over a full trailing window."""

    n_kept: int
    precision: float | None
    recall: float | None


def _read_csv_gz(path: Path) -> list[list[str]]:
    try:
        text = gzip.decompress(path.read_bytes()).decode("utf-8")
    except OSError as e:
        raise EvaluationError(f"{path}: {e}") from e
    return list(csv.reader(io.StringIO(text)))


def read_truth(
    replay_dir: Path,
    condition: str,
    temperature: float,
    keep_threshold: float,
    min_score: float,
) -> list[FrameTruth]:
    """Per-frame ground truth of one replay condition, in frame_index order."""
    frames = _read_csv_gz(replay_dir / f"{condition}_frames.csv.gz")
    dets = _read_csv_gz(replay_dir / f"{condition}.csv.gz")
    if frames[0] != ["frame_index", "image_id", "n_gt_driving", "n_det"]:
        raise EvaluationError(f"{condition}_frames: unexpected header {frames[0]}")
    header = dets[0]
    want = ["frame_index", "score", "tp", "ignored"]
    if any(c not in header for c in want):
        raise EvaluationError(f"{condition}: header lacks one of {want}")
    col = {c: header.index(c) for c in want}
    n = len(frames) - 1
    kept = [0] * n
    scored = [0] * n
    tps = [0] * n
    for row in dets[1:]:
        i = int(row[col["frame_index"]])
        s = calibrate_score(float(row[col["score"]]), temperature)
        if s < min_score or s < keep_threshold:
            continue
        kept[i] += 1
        if row[col["ignored"]] == "1":
            continue
        scored[i] += 1
        tps[i] += row[col["tp"]] == "1"
    out = []
    for k, row in enumerate(frames[1:]):
        if int(row[0]) != k:
            raise EvaluationError(f"{condition}_frames: frame_index {row[0]} at row {k}")
        out.append(FrameTruth(kept[k], scored[k], tps[k], int(row[2])))
    return out


def window_truth(frames: Sequence[FrameTruth], window: int) -> list[WindowTruth | None]:
    """Ground truth over the trailing ``window`` frames; None until the window is full."""
    out: list[WindowTruth | None] = []
    kept = scored = tp = gt = 0
    for k, f in enumerate(frames):
        kept += f.n_kept
        scored += f.kept_scored
        tp += f.kept_tp
        gt += f.n_gt
        if k >= window:
            old = frames[k - window]
            kept -= old.n_kept
            scored -= old.kept_scored
            tp -= old.kept_tp
            gt -= old.n_gt
        if k + 1 < window:
            out.append(None)
            continue
        out.append(WindowTruth(kept, tp / scored if scored else None, tp / gt if gt else None))
    return out


class TruthCache:
    """Reads each replay condition's ground truth once."""

    def __init__(
        self, replay_dir: Path, temperature: float, keep_threshold: float, min_score: float
    ) -> None:
        """Remember where the replay is and how "kept" is defined."""
        self._args = (temperature, keep_threshold, min_score)
        self._dir = replay_dir
        self._cache: dict[str, list[FrameTruth]] = {}

    def get(self, condition: str) -> list[FrameTruth]:
        """Per-frame ground truth of ``condition``."""
        if condition not in self._cache:
            self._cache[condition] = read_truth(self._dir, condition, *self._args)
        return self._cache[condition]


# --------------------------------------------------------------------------- config


@dataclass(frozen=True)
class Settings:
    """What the evaluation needs from the config files."""

    window: int
    temperature: float
    keep_threshold: float
    min_score: float
    baseline_variant: str
    variant_windows: dict[str, int]
    clean_frames: int
    corrupted_frames: int
    streams: int
    variants: tuple[str, ...]
    conditions: tuple[str, ...]


def load_settings(params: Path, calibration: Path, evaluation: Path) -> Settings:
    """Read monitor.yaml, calibration.yaml and evaluation.yaml."""
    p = yaml.safe_load(params.read_text(encoding="utf-8"))["monitor_node"]["ros__parameters"]
    c = yaml.safe_load(calibration.read_text(encoding="utf-8"))["calibration"]
    e = yaml.safe_load(evaluation.read_text(encoding="utf-8"))["evaluation"]
    windows = {v["name"]: int(v["window_frames"]) for v in c["variants"]}
    variants = tuple(e["variants"])
    for v in variants:
        if v not in windows:
            raise EvaluationError(f"variant {v} is not in {calibration}")
    if c["baseline_variant"] not in variants:
        raise EvaluationError("evaluation variants must include the baseline variant")
    return Settings(
        window=int(p["window_frames"]),
        temperature=float(p["temperature"]),
        keep_threshold=float(p["keep_threshold"]),
        min_score=float(p["min_score"]),
        baseline_variant=c["baseline_variant"],
        variant_windows=windows,
        clean_frames=int(e["clean_frames"]),
        corrupted_frames=int(e["corrupted_frames"]),
        streams=int(e["streams"]),
        variants=variants,
        conditions=tuple(e["conditions"]),
    )


def write_csv(path: Path, header: Sequence[str], rows: Iterable[Sequence[object]]) -> None:
    """Write a CSV with LF line ends; values go through fmt unless already text."""
    buf = io.StringIO()
    w = csv.writer(buf, lineterminator="\n")
    w.writerow(header)
    for row in rows:
        w.writerow([v if isinstance(v, str) else fmt(v) for v in row])  # type: ignore[arg-type]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(buf.getvalue().encode("utf-8"))


# ---------------------------------------------------------------------------- ramps


@dataclass
class RampRow:
    """One offline_runner row, as far as the evaluation needs it."""

    step: int
    segment: int
    condition: str
    frame_index: int
    signals: tuple[str, str, str]  # S1, S2, S3 as written by the runner
    state: str


def read_ramp(path: Path) -> list[RampRow]:
    """Read an offline_runner CSV and check its steps are 0, 1, 2, ..."""
    with path.open(encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        rows = [
            RampRow(
                int(r["step"]),
                int(r["segment"]),
                r["condition"],
                int(r["frame_index"]),
                (
                    r["mean_kept_confidence"],
                    r["kept_detections_per_frame"],
                    r["low_confidence_share"],
                ),
                r["state"],
            )
            for r in reader
        ]
    for k, r in enumerate(rows):
        if r.step != k:
            raise EvaluationError(f"{path}: step {r.step} at row {k}")
    return rows


def evaluate_ramps(
    ramps: dict[str, Path], s: Settings, truth: TruthCache, out_dir: Path
) -> list[list[object]]:
    """Per-segment rows of ramps.csv; writes ramp_frames/<scenario>.csv as it goes."""
    if CONTROL not in ramps:
        raise EvaluationError(f"--ramp {CONTROL}=FILE is required")
    runs = {name: read_ramp(path) for name, path in ramps.items()}
    control = runs[CONTROL]
    control_index = [r.frame_index for r in control]
    w = s.window
    clean = truth.get(CLEAN)
    table: list[list[object]] = []
    for name in sorted(runs):
        rows = runs[name]
        if name != CONTROL and [r.frame_index for r in rows] != control_index:
            raise EvaluationError(f"{name} does not play the images of {CONTROL} in its order")
        seq = [truth.get(r.condition)[r.frame_index] for r in rows]
        ref = [clean[r.frame_index] for r in rows]
        wt = window_truth(seq, w)
        wr = window_truth(ref, w)
        # Check: the runner's S2 is the kept count over min(k + 1, W) frames / frames.
        for k, r in enumerate(rows):
            if r.signals[1] == "":
                continue
            lo = max(0, k + 1 - w)
            kept = sum(f.n_kept for f in seq[lo : k + 1])
            if kept / (k + 1 - lo) != float(r.signals[1]):
                raise EvaluationError(
                    f"{name} step {k}: kept count {kept} does not give the runner's S2"
                )
        frame_rows = []
        for k, r in enumerate(rows):
            a = wt[k]
            b = wr[k]
            c = control[k]
            frame_rows.append(
                [
                    k,
                    r.segment,
                    r.condition,
                    severity(r.condition),
                    r.frame_index,
                    *r.signals,
                    r.state,
                    a.precision if a else None,
                    a.recall if a else None,
                    b.precision if b else None,
                    b.recall if b else None,
                    *c.signals,
                    c.state,
                ]
            )
        write_csv(
            out_dir / "ramp_frames" / f"{name}.csv",
            [
                "step",
                "segment",
                "condition",
                "severity",
                "frame_index",
                "mean_kept_confidence",
                "kept_detections_per_frame",
                "low_confidence_share",
                "state",
                "precision",
                "recall",
                "clean_precision",
                "clean_recall",
                "control_mean_kept_confidence",
                "control_kept_detections_per_frame",
                "control_low_confidence_share",
                "control_state",
            ],
            frame_rows,
        )
        states = [r.state for r in rows]
        segments = sorted({r.segment for r in rows})
        for seg in segments:
            idx = [k for k, r in enumerate(rows) if r.segment == seg]
            start, end = idx[0], idx[-1] + 1
            if idx != list(range(start, end)):
                raise EvaluationError(f"{name}: segment {seg} is not contiguous")
            # Steady frames: the whole window lies inside the segment.
            steady = [k for k in range(start + w - 1, end) if states[k] != "NO_INPUT"]
            before = states[start - 1] if start > 0 else "NO_INPUT"
            alarmed = before in ALARM_STATES
            unsafe_before = before == "UNSAFE"
            n = len(steady)
            share = {st: sum(states[k] == st for k in steady) / n if n else None for st in STATES}
            table.append(
                [
                    name,
                    seg,
                    rows[start].condition,
                    severity(rows[start].condition),
                    end - start,
                    n,
                    share["NOMINAL"],
                    share["DEGRADED"],
                    share["UNSAFE"],
                    alarmed,
                    None if alarmed else first_alarm(states[:end], start, ALARM_STATES),
                    unsafe_before,
                    None if unsafe_before else first_alarm(states[:end], start, {"UNSAFE"}),
                    mean(wt[k].precision for k in steady),  # type: ignore[union-attr]
                    mean(wt[k].recall for k in steady),  # type: ignore[union-attr]
                    mean(wr[k].precision for k in steady),  # type: ignore[union-attr]
                    mean(wr[k].recall for k in steady),  # type: ignore[union-attr]
                ]
            )
    return table


RAMP_HEADER = [
    "scenario",
    "segment",
    "condition",
    "severity",
    "frames",
    "steady_frames",
    "nominal_share",
    "degraded_share",
    "unsafe_share",
    "alarmed_at_start",
    "first_alarm_frames",
    "unsafe_at_start",
    "first_unsafe_frames",
    "precision",
    "recall",
    "clean_precision",
    "clean_recall",
]


# -------------------------------------------------------------------------- streams


@dataclass
class Stream:
    """One played step stream: image per position and the state of every variant."""

    frame_index: list[int]
    states: dict[str, list[str]]


def read_streams(path: Path, s: Settings) -> dict[str, list[Stream]]:
    """Read the run_step_streams CSV into streams per condition, checking its shape."""
    length = s.clean_frames + s.corrupted_frames
    out: dict[str, list[Stream]] = {}
    with path.open(encoding="utf-8", newline="") as f:
        reader = csv.reader(f)
        header = next(reader)
        want = ["condition", "stream", "position", "frame_index"] + [
            f"state_{v}" for v in s.variants
        ]
        if header != want:
            raise EvaluationError(f"{path}: header {header}, expected {want}")
        current: Stream | None = None
        for row in reader:
            cond, stream, pos = row[0], int(row[1]), int(row[2])
            streams = out.setdefault(cond, [])
            if pos == 0:
                if stream != len(streams):
                    raise EvaluationError(f"{path}: {cond} stream {stream} out of order")
                current = Stream([], {v: [] for v in s.variants})
                streams.append(current)
            if current is None or pos != len(current.frame_index) or stream != len(streams) - 1:
                raise EvaluationError(f"{path}: {cond} stream {stream} position {pos} out of order")
            current.frame_index.append(int(row[3]))
            for v, st in zip(s.variants, row[4:], strict=True):
                current.states[v].append(st)
    if tuple(out) != s.conditions:
        raise EvaluationError(f"{path}: conditions {list(out)}, expected {list(s.conditions)}")
    for cond, streams in out.items():
        if len(streams) != s.streams or any(len(x.frame_index) != length for x in streams):
            raise EvaluationError(f"{path}: {cond} does not have {s.streams} full streams")
        if any(x.frame_index != y.frame_index for x, y in zip(streams, out[CLEAN], strict=True)):
            raise EvaluationError(f"{path}: {cond} is not played in the clean image orders")
    return out


METRICS_HEADER = [
    "variant",
    "window_frames",
    "condition",
    "severity",
    "streams",
    "clean_frames",
    "clean_not_nominal_rate",
    "alarmed_at_step",
    "detected",
    "detection_rate",
    "delay_median_frames",
    "delay_p90_frames",
    "unsafe_at_step",
    "unsafe_detected",
    "unsafe_delay_median_frames",
    "steady_frames",
    "steady_not_nominal_rate",
    "steady_unsafe_rate",
    "steady_alarm_onsets",
]


def stream_metrics(streams: Sequence[Stream], variant: str, window: int, step: int) -> list:
    """One monitor_metrics.csv row (without variant and condition) for one condition.

    Frames before ``step`` are clean; the clean false-alarm rate counts positions
    window-1 .. step-1. A stream already alarmed (or already UNSAFE) on the frame before
    the step is left out of that delay. Steady frames are those whose whole window is
    after the step; an alarm onset is a steady frame in alarm after one that was not.
    """
    clean_frames = clean_alarms = 0
    alarmed = unsafe_at = 0
    delays: list[int | None] = []
    unsafe_delays: list[int | None] = []
    steady = steady_alarm = steady_unsafe = onsets = 0
    for x in streams:
        st = x.states[variant]
        for k in range(window - 1, step):
            clean_frames += 1
            clean_alarms += st[k] in ALARM_STATES
        if st[step - 1] in ALARM_STATES:
            alarmed += 1
        else:
            delays.append(first_alarm(st, step, ALARM_STATES))
        if st[step - 1] == "UNSAFE":
            unsafe_at += 1
        else:
            unsafe_delays.append(first_alarm(st, step, frozenset({"UNSAFE"})))
        for k in range(step + window - 1, len(st)):
            steady += 1
            steady_alarm += st[k] in ALARM_STATES
            steady_unsafe += st[k] == "UNSAFE"
            onsets += st[k] in ALARM_STATES and st[k - 1] not in ALARM_STATES
    detected = sum(d is not None for d in delays)
    return [
        len(streams),
        clean_frames,
        clean_alarms / clean_frames if clean_frames else None,
        alarmed,
        detected,
        detected / len(delays) if delays else None,
        censored_quantile(delays, 0.5),
        censored_quantile(delays, 0.9),
        unsafe_at,
        sum(d is not None for d in unsafe_delays),
        censored_quantile(unsafe_delays, 0.5),
        steady,
        steady_alarm / steady if steady else None,
        steady_unsafe / steady if steady else None,
        onsets,
    ]


@dataclass(frozen=True)
class SteadyFrame:
    """One steady frame of the baseline variant with its window ground truth."""

    condition: str
    level: int
    precision: float | None
    recall: float | None
    precision_drop: float | None
    recall_drop: float | None


def steady_truth(
    streams: dict[str, list[Stream]], s: Settings, truth: TruthCache
) -> list[SteadyFrame]:
    """Baseline-variant steady frames of every condition, with window ground truth."""
    w = s.window
    step = s.clean_frames
    clean = truth.get(CLEAN)
    out = []
    for cond in s.conditions:
        frames = truth.get(cond)
        for x in streams[cond]:
            seq = [clean[i] if k < step else frames[i] for k, i in enumerate(x.frame_index)]
            ref = [clean[i] for i in x.frame_index]
            wt = window_truth(seq, w)
            wr = window_truth(ref, w)
            st = x.states[s.baseline_variant]
            for k in range(step + w - 1, len(seq)):
                a, b = wt[k], wr[k]
                assert a is not None and b is not None
                out.append(
                    SteadyFrame(
                        cond,
                        STATE_LEVEL[st[k]],
                        a.precision,
                        a.recall,
                        relative_drop(a.precision, b.precision),
                        relative_drop(a.recall, b.recall),
                    )
                )
    return out


def gt_tables(
    steady: Sequence[SteadyFrame], s: Settings, streams: dict[str, list[Stream]], truth: TruthCache
) -> tuple[list[list[object]], list[list[object]], list[list[object]]]:
    """Rows of gt_tracking.csv, gt_alarm_by_drop.csv and gt_correlation.csv."""
    tracking = []
    w = s.window
    clean = truth.get(CLEAN)
    for cond in s.conditions:
        rows = [f for f in steady if f.condition == cond]
        n = len(rows)
        # Reference levels: the same steady windows on the clean images.
        ref_p: list[float | None] = []
        ref_r: list[float | None] = []
        for x in streams[cond]:
            wr = window_truth([clean[i] for i in x.frame_index], w)
            for k in range(s.clean_frames + w - 1, len(x.frame_index)):
                b = wr[k]
                assert b is not None
                ref_p.append(b.precision)
                ref_r.append(b.recall)
        tracking.append(
            [
                cond,
                severity(cond),
                n,
                mean(f.precision for f in rows),
                mean(f.recall for f in rows),
                mean(ref_p),
                mean(ref_r),
                mean(f.precision_drop for f in rows),
                mean(f.recall_drop for f in rows),
                sum(f.level == 0 for f in rows) / n,
                sum(f.level == 1 for f in rows) / n,
                sum(f.level == 2 for f in rows) / n,
            ]
        )

    families = sorted({family(c) for c in s.conditions if c != CLEAN})
    bins: list[list[object]] = []
    corr: list[list[object]] = []
    for fam in families:
        pool = [f for f in steady if f.condition == CLEAN or family(f.condition) == fam]
        for measure in ("precision_drop", "recall_drop"):
            counts = [[0, 0, 0] for _ in range(len(DROP_EDGES) + 1)]
            for f in pool:
                d = getattr(f, measure)
                if d is None:
                    continue
                c = counts[drop_bin(d)]
                c[0] += 1
                c[1] += f.level > 0
                c[2] += f.level == 2
            for i, (n, alarm, unsafe) in enumerate(counts):
                low = DROP_EDGES[i - 1] if i > 0 else None
                high = DROP_EDGES[i] if i < len(DROP_EDGES) else None
                bins.append(
                    [
                        fam,
                        measure,
                        low,
                        high,
                        n,
                        alarm / n if n else None,
                        unsafe / n if n else None,
                    ]
                )
        row: list[object] = [fam, len(pool)]
        for measure in ("precision", "recall", "precision_drop", "recall_drop"):
            pairs = [
                (f.level, getattr(f, measure)) for f in pool if getattr(f, measure) is not None
            ]
            row.append(len(pairs))
            row.append(spearman([float(a) for a, _ in pairs], [b for _, b in pairs]))
        corr.append(row)
    return tracking, bins, corr


TRACKING_HEADER = [
    "condition",
    "severity",
    "steady_frames",
    "precision",
    "recall",
    "clean_precision",
    "clean_recall",
    "precision_drop",
    "recall_drop",
    "nominal_share",
    "degraded_share",
    "unsafe_share",
]
BINS_HEADER = [
    "family",
    "measure",
    "drop_low",
    "drop_high",
    "frames",
    "not_nominal_rate",
    "unsafe_rate",
]
CORR_HEADER = [
    "family",
    "frames",
    "precision_frames",
    "spearman_state_precision",
    "recall_frames",
    "spearman_state_recall",
    "precision_drop_frames",
    "spearman_state_precision_drop",
    "recall_drop_frames",
    "spearman_state_recall_drop",
]


# ----------------------------------------------------------------------------- main


def parse_ramp(text: str) -> tuple[str, Path]:
    """``NAME=FILE`` from the command line."""
    name, sep, path = text.partition("=")
    if not sep or not name or not path:
        raise argparse.ArgumentTypeError(f"expected NAME=FILE, got {text!r}")
    return name, Path(path)


def main(argv: Sequence[str] | None = None) -> int:
    """Run the evaluation and write every output file."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--params", type=Path, required=True, help="config/monitor.yaml")
    ap.add_argument("--calibration", type=Path, required=True, help="config/calibration.yaml")
    ap.add_argument("--evaluation", type=Path, required=True, help="config/evaluation.yaml")
    ap.add_argument("--replay-dir", type=Path, required=True, help="data/replay")
    ap.add_argument("--streams", type=Path, required=True, help="run_step_streams output")
    ap.add_argument(
        "--ramp",
        type=parse_ramp,
        action="append",
        required=True,
        metavar="NAME=FILE",
        help="offline_runner output of a scenario; clean_control is required",
    )
    ap.add_argument("--out-dir", type=Path, required=True, help="results/evaluation")
    a = ap.parse_args(argv)

    s = load_settings(a.params, a.calibration, a.evaluation)
    truth = TruthCache(a.replay_dir, s.temperature, s.keep_threshold, s.min_score)
    ramps = dict(a.ramp)
    if len(ramps) != len(a.ramp):
        raise EvaluationError("a --ramp name is given twice")

    write_csv(a.out_dir / "ramps.csv", RAMP_HEADER, evaluate_ramps(ramps, s, truth, a.out_dir))

    streams = read_streams(a.streams, s)
    metrics = []
    for v in s.variants:
        wv = s.variant_windows[v]
        for cond in s.conditions:
            metrics.append(
                [v, wv, cond, severity(cond), *stream_metrics(streams[cond], v, wv, s.clean_frames)]
            )
    write_csv(a.out_dir / "monitor_metrics.csv", METRICS_HEADER, metrics)

    steady = steady_truth(streams, s, truth)
    tracking, bins, corr = gt_tables(steady, s, streams, truth)
    write_csv(a.out_dir / "gt_tracking.csv", TRACKING_HEADER, tracking)
    write_csv(a.out_dir / "gt_alarm_by_drop.csv", BINS_HEADER, bins)
    write_csv(a.out_dir / "gt_correlation.csv", CORR_HEADER, corr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
