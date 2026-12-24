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
"""Unit tests of tools/plot_scenarios.py on a small synthetic ramp."""

import xml.etree.ElementTree as ET

import plot_scenarios as ps

SVG = "{http://www.w3.org/2000/svg}"
LIMITS = {
    "mean_kept_confidence": {"degraded": 0.6, "unsafe": 0.5},
    "kept_detections_per_frame": {"degraded": 2.0, "unsafe": 1.0},
    "low_confidence_share": {"degraded": 0.7, "unsafe": 0.8},
}


def rows():
    out = []
    for k in range(20):
        cond = "evaluation/clean" if k < 10 else "evaluation/fog_1"
        full = k >= 3
        out.append(
            {
                "step": str(k),
                "condition": cond,
                "mean_kept_confidence": "0.7" if full else "",
                "kept_detections_per_frame": str(3 - k / 10),
                "low_confidence_share": "0.5",
                "state": "NO_INPUT" if not full else ("NOMINAL" if k < 15 else "DEGRADED"),
                "precision": "0.6" if full else "",
                "recall": "0.8" if full else "",
                "clean_precision": "0.6" if full else "",
                "clean_recall": "0.9" if full else "",
                "control_mean_kept_confidence": "0.72" if full else "",
                "control_kept_detections_per_frame": "3",
                "control_low_confidence_share": "0.45",
            }
        )
    return out


def test_draw_is_valid_svg_and_deterministic():
    a = ps.draw("demo", rows(), LIMITS)
    assert a == ps.draw("demo", rows(), LIMITS)
    root = ET.fromstring(a)
    assert root.tag == SVG + "svg"
    # One state rectangle per run of equal states: NO_INPUT, NOMINAL, DEGRADED.
    fills = [r.get("fill") for r in root.iter(SVG + "rect")]
    for st in ("NO_INPUT", "NOMINAL", "DEGRADED"):
        assert ps.STATE_COLOURS[st] in fills
    texts = [t.text for t in root.iter(SVG + "text")]
    assert "clean" in texts and "fog_1" in texts


def test_missing_values_break_the_line():
    parts: list[str] = []
    panel = ps.Panel(parts, 0, 100, 0.0, 1.0, 5)
    panel.line([0.1, None, 0.2, 0.3, None], "#000")
    lines = [p for p in parts if p.startswith("<polyline")]
    assert len(lines) == 2
    # A lone point is drawn as a zero-length segment, so it stays visible.
    panel.line([None, 0.5, None], "#000")
    assert parts[-1].count(",") == 2


def test_values_are_clipped_to_the_panel():
    panel = ps.Panel([], 10, 100, 0.0, 1.0, 10)
    assert panel.y(2.0) == 10
    assert panel.y(-1.0) == 110
    assert ps.num(3.0) == "3"
    assert ps.num(3.25) == "3.2"
