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
"""Unit tests of tools/evaluate_monitor.py on small hand-built data."""

import gzip
import math
from pathlib import Path

import evaluate_monitor as em
import pytest

FT = em.FrameTruth


def test_fmt_and_severity():
    assert em.fmt(None) == ""
    assert em.fmt(3) == "3"
    assert em.fmt(True) == "1"
    assert em.fmt(0.1) == "0.1"
    assert em.fmt(1.0) == "1.0"
    assert em.severity("evaluation/fog_3") == 3
    assert em.severity("evaluation/clean") == 0
    assert em.severity("evaluation/gaussian_noise_5") == 5
    assert em.family("evaluation/gaussian_noise_5") == "gaussian_noise"
    assert em.family("evaluation/fog_1") == "fog"


def test_calibrate_score_matches_the_formula():
    assert em.calibrate_score(0.3, 1.0) == 0.3
    assert em.calibrate_score(0.0, 2.0) == 0.0
    assert em.calibrate_score(1.0, 2.0) == 1.0
    p, t = 0.7, 1.043
    z = math.log(p / (1 - p)) / t
    assert em.calibrate_score(p, t) == pytest.approx(1 / (1 + math.exp(-z)), abs=1e-15)
    # T > 1 pulls scores towards 0.5.
    assert 0.5 < em.calibrate_score(0.7, 1.5) < 0.7


def test_window_truth_is_a_trailing_window():
    frames = [FT(2, 2, 1, 4), FT(1, 0, 0, 2), FT(3, 3, 3, 3), FT(0, 0, 0, 0)]
    w = em.window_truth(frames, 2)
    assert w[0] is None
    assert w[1] == em.WindowTruth(3, 0.5, 1 / 6)
    assert w[2] == em.WindowTruth(4, 1.0, 0.6)
    assert w[3] == em.WindowTruth(3, 1.0, 1.0)
    # Nothing scored or no ground truth: no value, not 0.
    assert em.window_truth([FT(1, 0, 0, 0)], 1) == [em.WindowTruth(1, None, None)]


def test_relative_drop():
    assert em.relative_drop(0.5, 1.0) == 0.5
    assert em.relative_drop(1.2, 1.0) == pytest.approx(-0.2)
    assert em.relative_drop(None, 1.0) is None
    assert em.relative_drop(0.5, 0.0) is None
    assert em.relative_drop(0.5, None) is None


def test_censored_quantile_counts_misses_as_longest():
    assert em.censored_quantile([], 0.5) is None
    assert em.censored_quantile([5, 1, 3], 0.5) == 3
    assert em.censored_quantile([1, 2, 3, 4], 0.5) == 2  # nearest rank: ceil(2) - 1
    assert em.censored_quantile([1, 2, 3, 4], 0.9) == 4
    assert em.censored_quantile([1, None, None], 0.5) is None
    assert em.censored_quantile([1, 2, None], 0.5) == 2
    assert em.censored_quantile([1, 2, None], 0.9) is None


def test_spearman_with_ties():
    assert em.average_ranks([3, 1, 3, 2]) == [3.5, 1.0, 3.5, 2.0]
    assert em.spearman([1, 2, 3], [10, 20, 30]) == pytest.approx(1.0)
    assert em.spearman([1, 2, 3], [3, 2, 1]) == pytest.approx(-1.0)
    assert em.spearman([1, 1, 1], [1, 2, 3]) is None
    assert em.spearman([1], [1]) is None
    # Ties: Pearson of the average ranks.
    x, y = [0, 0, 1, 2], [0.1, 0.3, 0.2, 0.9]
    rx, ry = em.average_ranks(x), em.average_ranks(y)
    mx, my = sum(rx) / 4, sum(ry) / 4
    want = sum((a - mx) * (b - my) for a, b in zip(rx, ry, strict=True)) / math.sqrt(
        sum((a - mx) ** 2 for a in rx) * sum((b - my) ** 2 for b in ry)
    )
    assert em.spearman(x, y) == pytest.approx(want)
    with pytest.raises(ValueError):
        em.spearman([1, 2], [1])


def test_drop_bins():
    assert em.drop_bin(-0.01) == 0
    assert em.drop_bin(0.0) == 1
    assert em.drop_bin(0.099) == 1
    assert em.drop_bin(0.1) == 2
    assert em.drop_bin(0.49) == 4
    assert em.drop_bin(0.5) == 5
    assert em.drop_bin(1.0) == 5


def test_first_alarm_counts_the_start_frame_as_one():
    st = ["NO_INPUT", "NOMINAL", "NOMINAL", "DEGRADED", "UNSAFE"]
    assert em.first_alarm(st, 1, em.ALARM_STATES) == 3
    assert em.first_alarm(st, 3, em.ALARM_STATES) == 1
    assert em.first_alarm(st, 1, frozenset({"UNSAFE"})) == 4
    assert em.first_alarm(st[:3], 1, em.ALARM_STATES) is None


def stream(states):
    return em.Stream(list(range(len(states))), {"v": states})


def test_stream_metrics_delays_and_rates():
    n, d, u = "NOMINAL", "DEGRADED", "UNSAFE"
    i = "NO_INPUT"
    # Window 2, step at 4: clean positions 1..3, steady positions 5.. .
    streams = [
        stream([i, n, n, n, n, d, u, u]),  # alarm 2 frames after the step, unsafe 3
        stream([i, n, d, d, d, d, d, d]),  # already alarmed at the step: no delay
        stream([i, n, n, n, n, n, n, n]),  # never: a miss
    ]
    row = em.stream_metrics(streams, "v", 2, 4)
    (
        n_streams,
        clean_frames,
        clean_rate,
        alarmed,
        detected,
        rate,
        median,
        p90,
        unsafe_at,
        unsafe_detected,
        unsafe_median,
        steady,
        steady_rate,
        steady_unsafe,
        onsets,
    ) = row
    assert n_streams == 3
    assert clean_frames == 9
    assert clean_rate == pytest.approx(2 / 9)
    assert alarmed == 1
    assert detected == 1
    assert rate == 0.5
    assert median == 2  # delays [2, miss]: nearest rank 1 of 2
    assert p90 is None
    assert unsafe_at == 0
    assert unsafe_detected == 1
    assert unsafe_median is None  # [3, miss, miss]
    assert steady == 9
    assert steady_rate == pytest.approx(6 / 9)
    assert steady_unsafe == pytest.approx(2 / 9)
    # Stream 1 starts its alarm at position 5; stream 2 was already alarmed at 4.
    assert onsets == 1


def write_gz(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(gzip.compress(text.encode("utf-8"), mtime=0))


def test_read_truth_counts_kept_detections_and_skips_ignored(tmp_path):
    header = "frame_index,image_id,class_id,score,x_min,y_min,x_max,y_max,tp,ignored\n"
    write_gz(
        tmp_path / "evaluation" / "c.csv.gz",
        header
        + "0,7,1,0.9,0,0,1,1,1,0\n"  # kept TP
        + "0,7,1,0.8,0,0,1,1,0,1\n"  # kept, crowd-ignored
        + "0,7,1,0.31,0,0,1,1,0,0\n"  # kept FP
        + "0,7,1,0.2,0,0,1,1,1,0\n"  # below tau: not kept, even if TP
        + "2,9,3,0.5,0,0,1,1,1,0\n",
    )
    write_gz(
        tmp_path / "evaluation" / "c_frames.csv.gz",
        "frame_index,image_id,n_gt_driving,n_det\n0,7,3,4\n1,8,2,0\n2,9,1,1\n",
    )
    t = em.read_truth(tmp_path, "evaluation/c", 1.0, 0.3, 0.05)
    assert t == [FT(3, 2, 1, 3), FT(0, 0, 0, 2), FT(1, 1, 1, 1)]


def test_read_truth_rejects_a_gap_in_frames(tmp_path):
    write_gz(
        tmp_path / "x.csv.gz",
        "frame_index,image_id,class_id,score,x_min,y_min,x_max,y_max,tp,ignored\n",
    )
    write_gz(tmp_path / "x_frames.csv.gz", "frame_index,image_id,n_gt_driving,n_det\n1,7,0,0\n")
    with pytest.raises(em.EvaluationError):
        em.read_truth(tmp_path, "x", 1.0, 0.3, 0.05)


def test_parse_ramp():
    assert em.parse_ramp("a=b/c.csv") == ("a", Path("b/c.csv"))
    with pytest.raises(Exception):  # noqa: B017 (argparse's own error type)
        em.parse_ramp("nofile")
