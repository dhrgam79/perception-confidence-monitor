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
"""Tests for tools/export_replay.py on small synthetic data.

The first part needs only the standard library and runs in CI. The last part runs the
whole export through detector-reliability's own code; it is skipped where ``detrel`` and
PyTorch are not installed (CI), and runs wherever they are (Colab, a dev venv).
"""

import csv
import gzip
import io
import json
import struct
from pathlib import Path

import export_replay as er
import pytest

DRIVING = (1, 2, 3, 4, 6, 8, 10, 13)


def f32(x: float) -> float:
    """Round a float to float32, as detector-reliability stores scores and boxes."""
    return struct.unpack("f", struct.pack("f", x))[0]


def det(class_id, score, tp=False, ignored=False, box=(1.0, 2.0, 3.0, 4.0)):
    return er.MatchedDetection(class_id, f32(score), tuple(f32(v) for v in box), tp, ignored)


def read_gz_csv(data: bytes) -> list[list[str]]:
    return list(csv.reader(io.StringIO(gzip.decompress(data).decode("utf-8"))))


# ------------------------------------------------------------------ conditions


@pytest.mark.parametrize(
    ("key", "expected"),
    [("clean", (None, 0)), ("fog_3", ("fog", 3)), ("gaussian_noise_5", ("gaussian_noise", 5))],
)
def test_parse_condition(key, expected):
    assert er.parse_condition(key) == expected


@pytest.mark.parametrize("key", ["fog", "fog_", "_3", "gaussian_noise_x"])
def test_parse_condition_rejects_bad_keys(key):
    with pytest.raises(er.ExportError):
        er.parse_condition(key)


def test_parse_selection():
    assert er.parse_selection("evaluation/fog_2") == ("evaluation", "fog_2")
    for bad in ("fog_2", "train/clean", "evaluation/", "evaluation/fog"):
        with pytest.raises(er.ExportError):
            er.parse_selection(bad)


def test_default_conditions_cover_both_scenarios():
    assert len(er.DEFAULT_CONDITIONS) == 12
    assert "calibration/clean" in er.DEFAULT_CONDITIONS
    assert "evaluation/gaussian_noise_5" in er.DEFAULT_CONDITIONS
    assert "evaluation/fog_1" in er.DEFAULT_CONDITIONS


# ---------------------------------------------------------------------- checks

META = {"model": "m", "score_threshold": 0.05, "amp": True, "condition": "fog_1"}


def test_check_meta_accepts_equal_meta():
    er.check_meta(dict(META), dict(META), "x.pt")


def test_check_meta_names_every_difference():
    stored = dict(META, amp=False)
    del stored["model"]
    with pytest.raises(er.ExportError) as e:
        er.check_meta(stored, META, "evaluation/fog_1.pt")
    msg = str(e.value)
    assert "evaluation/fog_1.pt" in msg
    assert "amp: file=False expected=True" in msg
    assert "model: file=None expected='m'" in msg


def test_check_meta_rejects_extra_key():
    with pytest.raises(er.ExportError, match="seed"):
        er.check_meta(dict(META, seed=1), META, "x.pt")


def test_check_image_order():
    er.check_image_order([5, 7, 9], [5, 7, 9], "x.pt")
    with pytest.raises(er.ExportError):
        er.check_image_order([7, 5, 9], [5, 7, 9], "x.pt")
    with pytest.raises(er.ExportError):
        er.check_image_order([5, 7], [5, 7, 9], "x.pt")


def test_check_count():
    er.check_count(10605, 10605, "clean")
    with pytest.raises(er.ExportError, match="10604"):
        er.check_count(10604, 10605, "clean")


def write_summary(path: Path, rows):
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["corruption", "severity", "scope", "n_gt", "n_det_t0.05"])
        w.writerows(rows)


def test_read_summary_count(tmp_path):
    p = tmp_path / "summary.csv"
    write_summary(
        p,
        [
            ["clean", 0, "driving", 3791, 10605],
            ["clean", 0, "vru", 1, 2],
            ["fog", 1, "driving", 3791, 9000],
        ],
    )
    assert er.read_summary_count(p, "clean", 0, "driving", "n_det_t0.05") == 10605
    assert er.read_summary_count(p, "clean", 0, "driving", "n_gt") == 3791
    assert er.read_summary_count(p, "fog", 1, "driving", "n_det_t0.05") == 9000
    with pytest.raises(er.ExportError, match="0 rows"):
        er.read_summary_count(p, "fog", 2, "driving", "n_det_t0.05")
    with pytest.raises(er.ExportError, match="no column"):
        er.read_summary_count(p, "clean", 0, "driving", "n_det_t0.3")


def test_read_summary_count_rejects_duplicate_rows(tmp_path):
    p = tmp_path / "summary.csv"
    write_summary(p, [["clean", 0, "driving", 1, 1], ["clean", 0, "driving", 1, 1]])
    with pytest.raises(er.ExportError, match="2 rows"):
        er.read_summary_count(p, "clean", 0, "driving", "n_gt")


def test_check_inputs_lists_every_missing_file(tmp_path):
    repo = tmp_path / "detector-reliability"
    for rel in ("configs/default.yaml", "results/split.json", "results/summary.csv"):
        (repo / rel).parent.mkdir(parents=True, exist_ok=True)
        (repo / rel).write_text("x")
    cache = tmp_path / "cache"
    (cache / "evaluation").mkdir(parents=True)
    (cache / "evaluation" / "clean.pt").write_bytes(b"x")
    ann = tmp_path / "instances_val2017.json"
    selections = [("evaluation", "clean"), ("evaluation", "fog_1"), ("calibration", "clean")]
    with pytest.raises(er.ExportError) as e:
        er.check_inputs(repo, cache, ann, selections)
    msg = str(e.value)
    assert msg.startswith("3 input file(s) not found")
    assert str(ann) in msg
    assert str(cache / "evaluation" / "fog_1.pt") in msg
    assert str(cache / "calibration" / "clean.pt") in msg
    assert str(cache / "evaluation" / "clean.pt") not in msg
    ann.write_text("{}")
    (cache / "evaluation" / "fog_1.pt").write_bytes(b"x")
    (cache / "calibration").mkdir()
    (cache / "calibration" / "clean.pt").write_bytes(b"x")
    er.check_inputs(repo, cache, ann, selections)


def test_main_reports_missing_annotations_without_traceback(tmp_path, capsys):
    args = [
        "--detrel-repo",
        str(tmp_path / "nope"),
        "--cache-dir",
        str(tmp_path / "cache"),
        "--annotations",
        str(tmp_path / "instances_val2017.json"),
        "--out-dir",
        str(tmp_path / "out"),
    ]
    assert er.main(args) == 1
    err = capsys.readouterr().err
    assert "export stopped, nothing written" in err
    assert "instances_val2017.json" in err
    assert not (tmp_path / "out").exists()


# ---------------------------------------------------------------------- tables


def synthetic_frames():
    return [
        er.MatchedFrame(  # driving and non-driving detections
            image_id=139,
            detections=(
                det(1, 0.9, tp=True),
                det(62, 0.8, tp=True),  # chair: not a driving class, dropped
                det(3, 0.3, ignored=True),  # matched a crowd region
                det(3, 0.05),  # exactly at the threshold: counted
            ),
            n_gt_driving=2,
        ),
        er.MatchedFrame(image_id=285, detections=(), n_gt_driving=1),  # no detections at all
        er.MatchedFrame(image_id=632, detections=(det(62, 0.7),), n_gt_driving=0),  # none kept
        er.MatchedFrame(image_id=724, detections=(det(13, 0.049),), n_gt_driving=1),
    ]


def test_tables_keep_every_frame_and_only_driving_classes():
    t = er.condition_tables("evaluation", "fog_1", synthetic_frames(), DRIVING, f32(0.05))
    assert [r[:2] for r in t.frame_rows] == [(0, 139), (1, 285), (2, 632), (3, 724)]
    assert [r[3] for r in t.frame_rows] == [3, 0, 0, 1]  # n_det: driving detections only
    assert [r[2] for r in t.frame_rows] == [2, 1, 0, 1]  # n_gt_driving passed through
    assert t.n_gt_driving == 4
    assert [r[2] for r in t.detection_rows] == [1, 3, 3, 13]
    assert [r[0] for r in t.detection_rows] == [0, 0, 0, 3]  # frame_index, split order
    assert [(r[8], r[9]) for r in t.detection_rows] == [(1, 0), (0, 1), (0, 0), (0, 0)]


def test_kept_count_matches_detector_reliability_definition():
    # n_det_t0.05: driving, score >= 0.05, crowd-ignored excluded.
    t = er.condition_tables("evaluation", "clean", synthetic_frames(), DRIVING, f32(0.05))
    assert t.n_kept == 2  # person 0.9 and car 0.05; not the ignored car, not the 0.049 sign


def test_tables_reject_tp_and_ignored_together():
    frames = [er.MatchedFrame(1, (det(1, 0.5, tp=True, ignored=True),), 1)]
    with pytest.raises(er.ExportError, match="both TP and ignored"):
        er.condition_tables("evaluation", "clean", frames, DRIVING, 0.05)


def test_numbers_round_trip_float32():
    for x in (0.05, 0.1, 0.987654321, 639.123456, 1e-3):
        assert f32(float(er._num(f32(x)))) == f32(x)
    assert er._num(f32(0.1)) == "0.100000001"


# ----------------------------------------------------------------------- files


def test_gzip_csv_is_deterministic_and_readable():
    rows = [(0, 139, 1, "0.5", "1", "2", "3", "4", 1, 0)]
    a = er.gzip_csv_bytes(er.DETECTION_HEADER, rows)
    b = er.gzip_csv_bytes(er.DETECTION_HEADER, rows)
    assert a == b
    assert read_gz_csv(a) == [
        list(er.DETECTION_HEADER),
        ["0", "139", "1", "0.5", "1", "2", "3", "4", "1", "0"],
    ]


def test_header_matches_brief_plus_ignored():
    assert er.DETECTION_HEADER == (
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
    assert er.FRAME_HEADER == ("frame_index", "image_id", "n_gt_driving", "n_det")


def test_outputs_and_manifest(tmp_path):
    t = er.condition_tables("evaluation", "fog_1", synthetic_frames(), DRIVING, f32(0.05))
    files = er.encode_outputs([t])
    assert set(files) == {"evaluation/fog_1.csv.gz", "evaluation/fog_1_frames.csv.gz"}
    assert files["evaluation/fog_1.csv.gz"][1] == 4
    assert files["evaluation/fog_1_frames.csv.gz"][1] == 4
    manifest = er.build_manifest(
        source_commit="abc",
        export_date="2026-12-20",
        tables=[t],
        files=files,
        sources={"evaluation/fog_1.csv.gz": "pt-sha", "evaluation/fog_1_frames.csv.gz": "pt-sha"},
        annotations_sha256="ann",
        checks={"meta": {"evaluation/fog_1.pt": "ok"}},
        driving_ids=DRIVING,
        iou_threshold=0.5,
    )
    er.write_outputs(tmp_path, files, manifest)
    on_disk = json.loads((tmp_path / "manifest.json").read_text())
    assert on_disk == manifest
    assert on_disk["source"] == {"repo": er.SOURCE_REPO, "tag": "v1.0", "commit": "abc"}
    assert on_disk["conditions"] == ["evaluation/fog_1"]
    for rel, entry in on_disk["files"].items():
        assert er.sha256_file(tmp_path / rel) == entry["sha256"]
        assert entry["source_sha256"] == "pt-sha"
    rows = read_gz_csv((tmp_path / "evaluation/fog_1_frames.csv.gz").read_bytes())
    assert rows[0] == list(er.FRAME_HEADER)
    assert rows[2] == ["1", "285", "1", "0"]  # the empty frame is present


# ------------------------------------------ whole export through detrel (skipped in CI)


@pytest.fixture
def detrel_source(tmp_path, monkeypatch):
    """A tiny detector-reliability-shaped source: config, split, summary, annotations, cache."""
    torch = pytest.importorskip("torch")  # noqa: F841
    config = pytest.importorskip("detrel.config")
    model = pytest.importorskip("detrel.model")
    import numpy as np
    import yaml

    repo = tmp_path / "detector-reliability"
    (repo / "configs").mkdir(parents=True)
    (repo / "results").mkdir()
    cfg = yaml.safe_load(config.DEFAULT_CONFIG_PATH.read_text())
    (repo / "configs" / "default.yaml").write_text(yaml.safe_dump(cfg))

    # Two images: 10 has a person, a car and a crowd region; 20 has nothing.
    coco = {
        "images": [
            {"id": 10, "file_name": "a.jpg"},
            {"id": 20, "file_name": "b.jpg"},
            {"id": 30, "file_name": "c.jpg"},
        ],
        "categories": [{"id": 1, "name": "person"}, {"id": 3, "name": "car"}],
        "annotations": [
            {"id": 1, "image_id": 10, "category_id": 1, "bbox": [0, 0, 10, 10], "iscrowd": 0},
            {"id": 2, "image_id": 10, "category_id": 3, "bbox": [50, 50, 20, 20], "iscrowd": 0},
            {"id": 3, "image_id": 10, "category_id": 1, "bbox": [100, 100, 50, 50], "iscrowd": 1},
            {"id": 4, "image_id": 30, "category_id": 3, "bbox": [0, 0, 5, 5], "iscrowd": 0},
        ],
    }
    ann = tmp_path / "instances_val2017.json"
    ann.write_text(json.dumps(coco))
    split = {"annotations_sha256": er.sha256_file(ann), "calibration": [30], "evaluation": [10, 20]}
    (repo / "results" / "split.json").write_text(json.dumps(split))
    write_summary(repo / "results" / "summary.csv", [["clean", 0, "driving", 2, 3]])

    def dets(image_id, rows):
        a = np.array([r[2] for r in rows], dtype=np.float32).reshape(-1, 4)
        return model.ImageDetections(
            image_id,
            a,
            np.array([r[0] for r in rows], dtype=np.int64),
            np.array([r[1] for r in rows], dtype=np.float32),
        )

    cache = tmp_path / "cache"
    evaluation = [
        dets(
            10,
            [
                (1, 0.95, [0, 0, 10, 10]),  # TP person
                (3, 0.9, [50, 50, 70, 70]),  # TP car
                (1, 0.8, [110, 110, 140, 140]),  # inside the crowd region: ignored
                (62, 0.7, [0, 0, 5, 5]),  # chair: dropped
                (3, 0.2, [200, 200, 210, 210]),
            ],
        ),  # FP car
        dets(20, []),
    ]
    meta = model.cache_metadata(cfg, "evaluation", split["evaluation"], None, 0)
    model.save_detections(cache / "evaluation" / "clean.pt", meta, evaluation)
    calibration = [dets(30, [(3, 0.6, [0, 0, 5, 5])])]
    meta = model.cache_metadata(cfg, "calibration", split["calibration"], None, 0)
    model.save_detections(cache / "calibration" / "clean.pt", meta, calibration)

    # The fake repo is not a git checkout of v1.0; that check is tested by hand in Colab.
    monkeypatch.setattr(er, "check_source_checkout", lambda repo: "0" * 40)
    args = er.parse_args(
        [
            "--detrel-repo",
            str(repo),
            "--cache-dir",
            str(cache),
            "--annotations",
            str(ann),
            "--out-dir",
            str(tmp_path / "out"),
            "--export-date",
            "2026-12-20",
            "--conditions",
            "calibration/clean",
            "evaluation/clean",
        ]
    )
    return args


def test_full_export(detrel_source):
    manifest = er.run(detrel_source)
    out = detrel_source.out_dir
    rows = read_gz_csv((out / "evaluation" / "clean.csv.gz").read_bytes())
    assert rows[0] == list(er.DETECTION_HEADER)
    assert [(r[2], r[8], r[9]) for r in rows[1:]] == [
        ("1", "1", "0"),
        ("3", "1", "0"),
        ("1", "0", "1"),
        ("3", "0", "0"),
    ]
    frames = read_gz_csv((out / "evaluation" / "clean_frames.csv.gz").read_bytes())
    assert frames[1:] == [["0", "10", "2", "4"], ["1", "20", "0", "0"]]
    counts = manifest["checks"]["counts"]
    assert counts["evaluation/clean.pt driving n_det_t0.05"] == {"exported": 3, "summary_csv": 3}
    assert counts["evaluation/clean.pt driving n_gt"] == {"exported": 2, "summary_csv": 2}
    assert manifest["files"]["calibration/clean.csv.gz"]["rows"] == 1
    # Deterministic: a second run writes byte-identical CSVs.
    first = {p: (out / p).read_bytes() for p in manifest["files"]}
    er.run(detrel_source)
    assert first == {p: (out / p).read_bytes() for p in manifest["files"]}


def test_count_mismatch_stops_before_writing(detrel_source):
    repo = detrel_source.detrel_repo
    write_summary(repo / "results" / "summary.csv", [["clean", 0, "driving", 2, 4]])
    with pytest.raises(er.ExportError, match="is 3, summary.csv says 4"):
        er.run(detrel_source)
    assert not detrel_source.out_dir.exists()


def test_meta_mismatch_stops_before_writing(detrel_source):
    model = pytest.importorskip("detrel.model")
    path = detrel_source.cache_dir / "evaluation" / "clean.pt"
    meta, dets = model.load_detections(path)
    model.save_detections(path, dict(meta, amp=False), dets)
    with pytest.raises(er.ExportError, match="amp: file=False expected=True"):
        er.run(detrel_source)
    assert not detrel_source.out_dir.exists()


def test_annotation_hash_mismatch_stops(detrel_source):
    detrel_source.annotations.write_text("{}")
    with pytest.raises(er.ExportError, match="SHA-256"):
        er.run(detrel_source)
