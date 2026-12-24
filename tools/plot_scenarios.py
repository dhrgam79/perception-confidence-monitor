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
"""Draw the README figure of a ramp scenario as SVG (milestone 8, brief section 6.7).

One time axis, five panels: S1, S2 and S3 with the degraded and unsafe bounds of
config/baseline.yaml, the monitor state, and the windowed ground-truth precision and
recall. Every signal and ground-truth line has a grey twin from ``clean_control``: the
same images at the same steps, all clean, so what moves in both lines is the scenes
changing, and only the gap between them is the corruption (DECISIONS 40, 52).

Input is ``results/evaluation/ramp_frames/<scenario>.csv`` from evaluate_monitor.py.
The SVG is written with the standard library only (no plotting package in the ROS
image), with coordinates rounded to 0.1 px, so the same input gives a byte-identical
file.
"""

from __future__ import annotations

import argparse
import csv
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path
from xml.sax.saxutils import escape

import yaml

WIDTH = 860
LEFT = 70
RIGHT = 20
TOP = 64
PANEL_H = 110
STATE_H = 28
GAP = 22
STATE_COLOURS = {
    "NO_INPUT": "#bdbdbd",
    "NOMINAL": "#4caf50",
    "DEGRADED": "#ffb300",
    "UNSAFE": "#e53935",
}
LINE = "#1f5fa8"
SECOND = "#8e44ad"
CONTROL = "#9e9e9e"
DEGRADED = "#ff8f00"
UNSAFE = "#c62828"
SIGNALS = (
    ("mean_kept_confidence", "S1 mean kept confidence"),
    ("kept_detections_per_frame", "S2 kept detections per frame"),
    ("low_confidence_share", "S3 low-confidence share"),
)


def num(x: float) -> str:
    """Coordinate text with one decimal and no trailing ``.0``."""
    text = f"{x:.1f}"
    return text[:-2] if text.endswith(".0") else text


def optional_float(text: str) -> float | None:
    """A CSV field as a float, or None when empty."""
    return float(text) if text != "" else None


@dataclass
class Panel:
    """One panel: a box at ``top`` with a y range, drawing into ``parts``."""

    parts: list[str]
    top: float
    height: float
    y_min: float
    y_max: float
    n_steps: int

    def x(self, step: float) -> float:
        """Horizontal position of a step."""
        return LEFT + (WIDTH - LEFT - RIGHT) * step / self.n_steps

    def y(self, value: float) -> float:
        """Vertical position of a value, clipped to the panel."""
        v = min(max(value, self.y_min), self.y_max)
        return self.top + self.height * (1.0 - (v - self.y_min) / (self.y_max - self.y_min))

    def frame(self, title: str, ticks: Sequence[float]) -> None:
        """Box, title and y ticks."""
        p = self.parts
        p.append(
            f'<rect x="{LEFT}" y="{num(self.top)}" width="{WIDTH - LEFT - RIGHT}" '
            f'height="{num(self.height)}" fill="none" stroke="#424242" stroke-width="0.8"/>'
        )
        p.append(
            f'<text x="{LEFT + 4}" y="{num(self.top - 5)}" font-size="12">{escape(title)}</text>'
        )
        for t in ticks:
            y = self.y(t)
            p.append(
                f'<line x1="{LEFT - 4}" y1="{num(y)}" x2="{LEFT}" y2="{num(y)}" stroke="#424242"/>'
            )
            p.append(
                f'<text x="{LEFT - 7}" y="{num(y + 4)}" font-size="10" '
                f'text-anchor="end">{t:g}</text>'
            )

    def line(self, values: Sequence[float | None], colour: str, dash: str = "") -> None:
        """Polyline through the values, broken where a value is missing."""
        runs: list[list[str]] = []
        current: list[str] = []
        for k, v in enumerate(values):
            if v is None:
                if current:
                    runs.append(current)
                current = []
                continue
            current.append(f"{num(self.x(k + 0.5))},{num(self.y(v))}")
        if current:
            runs.append(current)
        style = f' stroke-dasharray="{dash}"' if dash else ""
        for run in runs:
            if len(run) == 1:
                run = run * 2
            self.parts.append(
                f'<polyline points="{" ".join(run)}" fill="none" stroke="{colour}" '
                f'stroke-width="1.2"{style}/>'
            )

    def hline(self, value: float, colour: str) -> None:
        """Dashed horizontal line across the panel."""
        y = num(self.y(value))
        self.parts.append(
            f'<line x1="{LEFT}" y1="{y}" x2="{WIDTH - RIGHT}" y2="{y}" stroke="{colour}" '
            'stroke-width="1" stroke-dasharray="5,3"/>'
        )


def read_rows(path: Path) -> list[dict[str, str]]:
    """Rows of a ramp_frames CSV."""
    with path.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def bounds(baseline: Path) -> dict[str, dict[str, float]]:
    """Degraded and unsafe bound per signal: ``{signal: {"degraded": x, "unsafe": y}}``."""
    t = yaml.safe_load(baseline.read_text(encoding="utf-8"))["thresholds"]
    out: dict[str, dict[str, float]] = {}
    for key, _ in SIGNALS:
        out[key] = {}
        for level in ("degraded", "unsafe"):
            band = t[key][level]
            for side in ("low", "high"):
                if side in band:
                    out[key][level] = float(band[side])
    return out


def legend(parts: list[str], x: float, y: float, items: Sequence[tuple[str, str, str]]) -> None:
    """Small legend: (colour, dash, label) per item, left to right."""
    for colour, dash, label in items:
        style = f' stroke-dasharray="{dash}"' if dash else ""
        parts.append(
            f'<line x1="{num(x)}" y1="{num(y)}" x2="{num(x + 18)}" y2="{num(y)}" '
            f'stroke="{colour}" stroke-width="1.6"{style}/>'
        )
        parts.append(
            f'<text x="{num(x + 22)}" y="{num(y + 4)}" font-size="10">{escape(label)}</text>'
        )
        x += 30 + 6 * len(label)


def draw(name: str, rows: Sequence[dict[str, str]], limits: dict[str, dict[str, float]]) -> str:
    """The whole SVG document of one ramp."""
    n = len(rows)
    panels_h = 3 * (PANEL_H + GAP) + (STATE_H + GAP) + (PANEL_H + GAP)
    height = TOP + panels_h + 40
    parts: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{WIDTH}" height="{height}" '
        f'viewBox="0 0 {WIDTH} {height}" font-family="DejaVu Sans, Arial, sans-serif">',
        f'<rect width="{WIDTH}" height="{height}" fill="#ffffff"/>',
        f'<text x="{LEFT}" y="24" font-size="15" font-weight="bold">{escape(name)}: '
        "monitor signals, state and ground truth (10 frames per second)</text>",
    ]

    # Segment boundaries and labels, shared by every panel.
    segments: list[tuple[int, int, str]] = []
    for k, r in enumerate(rows):
        label = r["condition"].split("/", 1)[-1]
        if not segments or segments[-1][2] != label:
            segments.append((k, k, label))
        segments[-1] = (segments[-1][0], k + 1, label)
    probe = Panel(parts, TOP, 1, 0, 1, n)
    bottom = TOP + panels_h - GAP
    for start, end, label in segments:
        if start > 0:
            x = num(probe.x(start))
            parts.append(
                f'<line x1="{x}" y1="{TOP - 4}" x2="{x}" y2="{num(bottom)}" stroke="#757575" '
                'stroke-width="0.6" stroke-dasharray="2,2"/>'
            )
        parts.append(
            f'<text x="{num(probe.x((start + end) / 2))}" y="{TOP - 10}" font-size="10" '
            f'text-anchor="middle">{escape(label)}</text>'
        )

    top = TOP + 12
    for key, title in SIGNALS:
        values = [optional_float(r[key]) for r in rows]
        control = [optional_float(r["control_" + key]) for r in rows]
        present = [v for v in values + control if v is not None]
        lo = min(present + list(limits[key].values()))
        hi = max(present + list(limits[key].values()))
        pad = 0.05 * (hi - lo or 1.0)
        panel = Panel(parts, top, PANEL_H, lo - pad, hi + pad, n)
        panel.frame(title, [round(lo, 2), round(hi, 2)])
        for level, colour in (("degraded", DEGRADED), ("unsafe", UNSAFE)):
            if level in limits[key]:
                panel.hline(limits[key][level], colour)
        panel.line(control, CONTROL)
        panel.line(values, LINE)
        top += PANEL_H + GAP
    legend(
        parts,
        LEFT + 260,
        TOP + 12 - 9,
        [
            (LINE, "", "this scenario"),
            (CONTROL, "", "same images, clean"),
            (DEGRADED, "5,3", "degraded bound"),
            (UNSAFE, "5,3", "unsafe bound"),
        ],
    )

    state = Panel(parts, top, STATE_H, 0, 1, n)
    parts.append(f'<text x="{LEFT + 4}" y="{num(top - 5)}" font-size="12">Monitor state</text>')
    k = 0
    while k < n:
        j = k
        while j + 1 < n and rows[j + 1]["state"] == rows[k]["state"]:
            j += 1
        x0, x1 = state.x(k), state.x(j + 1)
        parts.append(
            f'<rect x="{num(x0)}" y="{num(top)}" width="{num(x1 - x0)}" height="{STATE_H}" '
            f'fill="{STATE_COLOURS[rows[k]["state"]]}"/>'
        )
        k = j + 1
    lx = LEFT + 140
    for st, colour in STATE_COLOURS.items():
        parts.append(f'<rect x="{lx}" y="{num(top - 14)}" width="10" height="10" fill="{colour}"/>')
        parts.append(f'<text x="{lx + 13}" y="{num(top - 5)}" font-size="10">{st}</text>')
        lx += 30 + 7 * len(st)
    top += STATE_H + GAP

    gt = Panel(parts, top, PANEL_H, 0.0, 1.0, n)
    gt.frame("Ground truth over the same window (kept detections)", [0, 0.5, 1])
    gt.line([optional_float(r["clean_precision"]) for r in rows], CONTROL, "4,2")
    gt.line([optional_float(r["clean_recall"]) for r in rows], CONTROL)
    gt.line([optional_float(r["precision"]) for r in rows], SECOND)
    gt.line([optional_float(r["recall"]) for r in rows], LINE)
    legend(
        parts,
        LEFT + 330,
        top - 9,
        [
            (SECOND, "", "precision"),
            (LINE, "", "recall"),
            (CONTROL, "4,2", "precision, clean"),
            (CONTROL, "", "recall, clean"),
        ],
    )
    axis_y = top + PANEL_H
    for t in range(0, n + 1, 100):
        x = num(gt.x(t))
        parts.append(
            f'<line x1="{x}" y1="{num(axis_y)}" x2="{x}" y2="{num(axis_y + 4)}" stroke="#424242"/>'
        )
        parts.append(
            f'<text x="{x}" y="{num(axis_y + 16)}" font-size="10" text-anchor="middle">{t}</text>'
        )
    parts.append(
        f'<text x="{num((LEFT + WIDTH - RIGHT) / 2)}" y="{num(axis_y + 32)}" font-size="11" '
        'text-anchor="middle">frame (step)</text>'
    )
    parts.append("</svg>")
    return "\n".join(parts) + "\n"


def main(argv: Sequence[str] | None = None) -> int:
    """Write one SVG per --scenario."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--frames-dir", type=Path, required=True, help="results/evaluation/ramp_frames")
    ap.add_argument("--baseline", type=Path, required=True, help="config/baseline.yaml")
    ap.add_argument("--scenario", action="append", required=True, help="e.g. noise_ramp")
    ap.add_argument("--out-dir", type=Path, required=True, help="results/figures")
    a = ap.parse_args(argv)
    limits = bounds(a.baseline)
    a.out_dir.mkdir(parents=True, exist_ok=True)
    for name in a.scenario:
        svg = draw(name, read_rows(a.frames_dir / f"{name}.csv"), limits)
        (a.out_dir / f"{name}.svg").write_bytes(svg.encode("utf-8"))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
