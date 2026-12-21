"""Frozen AutoFF holdout scoring on archived analytic fixtures, without hardware."""
import json
import shutil
import struct
import zlib

import numpy as np
import pytest

from App.communication import records, wire
from App.learning import process
from App.learning.holdout import _coverage, evaluate, main
from App.learning.sysid import training_bounds
from App.learning.logs import digest, read_meta
from Tests.test_learning import write_ff


def archive(folder, session, uid, day, load):
    folder.mkdir()
    for i in range(8):
        base = write_ff(folder, i, uid+i, session=session)
        meta = read_meta(base)
        data = np.loadtxt(base.with_suffix(".csv"), delimiter=",", skiprows=1, dtype=int)
        mode = 0x80000000 | session << 8 | i << 4 | meta["mode"]
        blob = struct.pack("<8I", uid+i, len(data), 0, 0, 25, 0, mode, 1)
        blob += b"".join(records.ROW_V2.pack(*r, 0, 0, 0, 0, 0, 0) for r in data.tolist())
        base.with_suffix(".bin").write_bytes(blob)
        header, rows = records.unpack(blob, uid+i, 2)
        base.with_suffix(".csv").write_bytes(records.csv_bytes(rows, 2, meta["mode"]))
        params = dict.fromkeys(wire.PARAMS, 0.)
        params.update(meta["params"], track=170.)
        meta.update(header)
        meta.update(board="1234567812345678", boot_id=f"{uid:016x}", protocol=2,
                    profile=folder.name, calibration_id=1, conditions=dict(day=day, grams=load),
                    csv_sha256=digest(base.with_suffix(".csv").read_bytes()),
                    device_crc32=zlib.crc32(blob), params=params,
                    config_sha256=digest(wire.pack_settings(params)))
        records.write_json(base.with_suffix(".json"), meta)
    return folder


@pytest.fixture(scope="module")
def source(tmp_path_factory):
    root = tmp_path_factory.mktemp("sessions")
    models = root / "models"
    train = archive(root / "train", 100, 1, "Monday", 50)
    for csv_file in sorted(train.glob("*.csv")):
        result = process(csv_file.with_suffix(""), models)
    assert result["status"] == "candidate", result
    holdout = archive(root / "holdout", 101, 11, "Friday", 150)
    return models, result["version"], holdout


def test_frozen_one_or_more_sessions(source, tmp_path, monkeypatch):
    models, version, first = source
    second = archive(tmp_path / "other", 102, 21, "Friday", 150)
    third = archive(tmp_path / "third", 103, 31, "Saturday", 50)

    def forbidden(*args, **kwargs):
        pytest.fail("Refitting or applying coefficients is forbidden")

    monkeypatch.setattr("App.learning.sysid._physical", forbidden)
    monkeypatch.setattr("App.learning.sysid._fit_residual", forbidden)
    monkeypatch.setattr("App.learning.select_model", forbidden)
    before = {p.name: digest(p.read_bytes()) for p in models.iterdir()}
    report = evaluate(models, version, [first, second, third])
    assert report["deployment_approved"] is False
    assert [g["trials"] for g in report["groups"]] == [16, 8]
    assert report["groups"][0]["conditions"] == {"day": "Friday", "grams": 150}
    coverage = report["groups"][0]["coverage"]["left"]
    assert coverage["inside"]["trials"] == 16
    assert sum(g["samples"] for g in coverage.values()) == sum(
        run["left"]["samples"] for s in report["sessions"][:2] for run in s["runs"])
    assert report["source"]["conditions"] == {"day": "Monday", "grams": 50}
    assert report["groups"][0]["run_rmse"]["left"]["median"] < .001
    assert report["groups"][0]["by_direction"]["reverse"]["right"]["max_abs"] < .001
    run = report["sessions"][0]["runs"][0]
    assert run["sha256"] == digest((first/"trial_0011.bin").read_bytes())
    assert run["left"]["samples"] > 50 and run["right"]["p95_abs"] < .002
    for trial in report["sessions"][0]["runs"]:
        for side in ("left", "right"):
            wheel = trial[side]
            assert sum(g["samples"] for g in wheel["coverage"].values()) == wheel["samples"]
            assert wheel["coverage"]["inside"]["samples"] > 0
    assert before == {p.name: digest(p.read_bytes()) for p in models.iterdir()}
    output = tmp_path / "report.json"
    main(["--models", str(models), "--version", version, "--output", str(output),
          str(first), str(second), str(third)])
    assert json.loads(output.read_bytes()) == report


def test_bounds_ignore_selection_and_opposite_motion():
    runs = [(np.array([[s, s*v, v], [-s, -s*999, 999]]), None)
            for s, v in [(1, 20), (-1, 30), (1, 40), (-1, 50), (1, 1000)]]
    assert training_bounds(runs) == {
        "forward": {"mm_s": [20, 40], "mm_s2": [20, 40]},
        "reverse": {"mm_s": [-50, -30], "mm_s2": [30, 50]}}


@pytest.mark.parametrize("direction,sign", [("forward", 1), ("reverse", -1)])
def test_range_errors_include_boundaries(direction, sign):
    bounds = {direction: dict(mm_s=sorted([20*sign, 40*sign]), mm_s2=[-5, 5])}
    x = np.array([[sign, sign*v, a] for v, a in [(20, -5), (40, 5), (41, 0), (30, -6)]])
    errors = np.array([1., -1., 4., -4.])
    groups = _coverage(bounds, direction, x, errors)
    assert groups["inside"]["errors"]["rmse"] == 1
    assert groups["outside"]["errors"]["rmse"] == 4
    assert _coverage(bounds, direction, x[:2], errors[:2])["outside"] == dict(samples=0, errors=None)
    assert _coverage(None, direction, x, errors) is None


@pytest.mark.parametrize("limits", [[1, -1], [False, 2], [0, float("inf")]])
def test_invalid_training_bounds(limits):
    with pytest.raises(ValueError):
        _coverage({"forward": dict(mm_s=limits, mm_s2=[0, 1])}, "forward",
                  np.array([[1, 20, 1]]), np.zeros(1))


def test_no_fit_selection_or_holdout_reuse(source, tmp_path):
    models, version, first = source
    for folders in ([models.parent/"train"], [first, first]):
        with pytest.raises(ValueError, match="重複"):
            evaluate(models, version, folders)
    # New names, different bytes, but the training session ID is still forbidden.
    reidentified = archive(tmp_path / "reused", 100, 50, "Saturday", 180)
    with pytest.raises(ValueError, match="セッションの重複"):
        evaluate(models, version, [reidentified])


@pytest.mark.parametrize("key", ["board", "firmware", "calibration_id", "track", "mmL",
                                 "missing", "fault", "crc", "raw", "csv", "mixed"])
def test_corruption_or_incompatible_conditions(source, tmp_path, key):
    models, version, first = source
    folder = shutil.copytree(first, tmp_path / "copy")
    base = folder / "trial_0011"
    meta = read_meta(base)
    if key in ("board", "firmware", "calibration_id"):
        meta[key] = "different"
    elif key in ("track", "mmL"):
        meta["params"][key] *= 1.01
    elif key == "missing":
        base.with_suffix(".csv").rename(folder/"incomplete.txt")
    elif key == "fault":
        meta["fault"] = 8
    elif key == "crc":
        meta["device_crc32"] ^= 1
    elif key == "raw":
        base.with_suffix(".bin").write_bytes(b"corrupt")
    elif key == "csv":
        path = base.with_suffix(".csv")
        content = path.read_bytes().replace(b"11,0,0,", b"12,0,0,", 1)
        path.write_bytes(content)
        meta["csv_sha256"] = digest(content)
    elif key == "mixed":
        meta["conditions"]["grams"] = 500
    records.write_json(base.with_suffix(".json"), meta)
    with pytest.raises(ValueError):
        evaluate(models, version, [folder])
