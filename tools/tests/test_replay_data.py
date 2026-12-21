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
"""Integrity of the committed replay data in data/replay (standard library only)."""

import csv
import gzip
import io
import json
from pathlib import Path

import export_replay as er
import pytest

REPLAY = Path(__file__).resolve().parents[2] / "data" / "replay"
MANIFEST = json.loads((REPLAY / "manifest.json").read_text(encoding="utf-8"))


def rows(rel: str) -> list[list[str]]:
    text = gzip.decompress((REPLAY / rel).read_bytes()).decode("utf-8")
    return list(csv.reader(io.StringIO(text)))


def test_manifest_lists_the_twelve_conditions():
    assert MANIFEST["source"]["tag"] == "v1.0"
    assert MANIFEST["conditions"] == list(er.DEFAULT_CONDITIONS)
    assert len(MANIFEST["files"]) == 24


@pytest.mark.parametrize("rel", sorted(MANIFEST["files"]))
def test_file_matches_manifest(rel):
    entry = MANIFEST["files"][rel]
    assert er.sha256_file(REPLAY / rel) == entry["sha256"]
    table = rows(rel)
    expected_header = er.FRAME_HEADER if rel.endswith("_frames.csv.gz") else er.DETECTION_HEADER
    assert tuple(table[0]) == expected_header
    assert len(table) - 1 == entry["rows"]


@pytest.mark.parametrize("item", er.DEFAULT_CONDITIONS)
def test_every_image_has_a_frame(item):
    frames = rows(f"{item}_frames.csv.gz")[1:]
    n_images = 250 if item.startswith("calibration/") else 750
    assert [int(r[0]) for r in frames] == list(range(n_images))
    dets = rows(f"{item}.csv.gz")[1:]
    assert sum(int(r[3]) for r in frames) == len(dets)


def test_clean_counts_match_detector_reliability():
    counts = MANIFEST["checks"]["counts"]
    assert counts["evaluation/clean.pt driving n_det_t0.05"] == {
        "exported": 10605,
        "summary_csv": 10605,
    }
    assert counts["evaluation/clean.pt driving n_gt"] == {"exported": 3791, "summary_csv": 3791}
    dets = rows("evaluation/clean.csv.gz")[1:]
    assert sum(1 for r in dets if float(r[3]) >= 0.05 and r[9] == "0") == 10605
