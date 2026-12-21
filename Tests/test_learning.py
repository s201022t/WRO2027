"""Synthetic mathematical inputs for the analysis pipeline. Never connect to hardware."""
import json

import numpy as np
import pytest

from App.learning import (learn_ilc, load_model, predict_residual, process,
                          rollback, select_model, suggest)
from App.learning.logs import read_meta, read_rows, stats

FIELDS = ("us left right yaw_deg rate_dps target_l target_r duty_l_1000 duty_r_1000 "
          "line0 line1 line2 line3 exec_us late_us stale_ticks imu_read_us").split()


def write_run(folder, uid=1, mode=3, n=450, gain=2., error=1., tuning=False, **kwargs):
    base = folder / f"trial_{uid:04d}"
    meta = dict(id=uid, mode=mode, count=n, fault=0, miss=0, stride=1, firmware="test",
                profile="synthetic-A", target_mm=40, target_deg=0,
                params=dict(mmL=-.0001, mmR=.0001, cap=.2, kvL=.001, kvR=.001,
                            posGain=gain),
                camera=dict(id=uid, valid=True, calibration="A", distance_mm=40+error,
                            angle_deg=0., distance_error_mm=error, angle_error_deg=0.,
                            lateral_mm=.2, overshoot_mm=0., overshoot_deg=0.,
                            duration_s=.44, settle_s=.02, confidence=.91,
                            uncertainty_mm=.25, uncertainty_deg=.02, sync_ms=.5))
    if tuning:
        meta["tune"] = dict(key="posGain", method="ei", lower=1., upper=4.)
    meta.update(kwargs)
    base.with_suffix(".json").write_text(json.dumps(meta), encoding="utf-8")
    values = np.zeros((n, len(FIELDS)))
    values[:, 0] = np.arange(n)*1000 + uid
    values[:, 1] = -np.arange(n)*900
    values[:, 2] = np.arange(n)*900
    values[:, 5:7] = 100.
    values[:, 7:9] = 100.
    values[:, 13] = 25
    np.savetxt(base.with_suffix(".csv"), values, delimiter=",", header=",".join(FIELDS),
               comments="", fmt="%d")
    return base


def write_ff(folder, index, uid, session=42, amplitude=.16):
    # Analytical position traces with known first and second derivatives.
    # These are input fixtures, with no control loop or motion simulation.
    n = 800
    mode = 1 + ((index % 4) // 2)
    base = write_run(folder, uid, mode, n=n, index=index, session=session, camera=None)
    values = np.loadtxt(base.with_suffix(".csv"), skiprows=1, delimiter=",")
    sign = 1 - 2*(index % 2)
    t = np.arange(n) / 1000
    cap = amplitude * (1 if index < 4 else .9)
    ks = .01
    u = np.minimum(cap, cap*t/.8) if mode == 1 else np.full(n, cap)
    values[:, 7:9] = (sign * np.round(u * 1000))[:, None]
    for column, kv, tau, scale in ((1, .001, .08, -.0001), (2, .0012, .06, .0001)):
        if mode == 1:
            z = np.maximum(0, t - ks*.8/cap)
            x = cap/(.8*kv) * (z*z/2 - tau*z - tau**2*np.expm1(-z/tau))
        else:
            x = (cap-ks)/kv * (t + tau*np.expm1(-t/tau))
        values[:, column] = np.rint(sign*x/scale)
    np.savetxt(base.with_suffix(".csv"), values, delimiter=",", header=",".join(FIELDS),
               comments="", fmt="%d")
    return base


@pytest.mark.parametrize("value", [201, -1, 0, 120])
def test_single_bad_excitation_sample(tmp_path, value):
    from App.learning.sysid import samples
    base = write_ff(tmp_path, 2, 1)
    file = base.with_suffix(".csv")
    rows = np.loadtxt(file, delimiter=",", skiprows=1)
    # The interpolated 1 ms grid excludes the last device row.
    rows[-1 if value else 400, 7] = value
    np.savetxt(file, rows, delimiter=",", header=",".join(FIELDS), comments="", fmt="%d")
    if value in (201, -1):
        assert process(base, tmp_path / "models")["failure"] == "safety"
    else:
        meta = read_meta(base)
        data = read_rows(base, meta)
        with pytest.raises(ValueError, match="励振|原本"):
            samples(data, meta, "left")


def test_pipeline_timing_duplicate_and_error(tmp_path):
    models = tmp_path / "models"
    base = write_run(tmp_path)
    result = process(base, models)
    assert result["status"] == "measured"
    assert result["metrics"]["period_us"]["p99"] == 1000
    assert result["metrics"]["summary"]["distance_error_mm"]["mae"] == 1
    assert process(base, models)["status"] == "duplicate"
    failed = process(write_run(tmp_path, 2, fault=8), models)
    assert not failed["proposal"]
    assert failed["metrics"]["summary"]["success_rate"] == .5
    assert len(json.loads((models/"history.json").read_bytes())["runs"]) == 2


@pytest.mark.parametrize("col,value", [(0, 10), (1, np.nan), (2, np.inf), (9, 4096),
                                      (12, -1), (15, 3), (7, 221)])
def test_csv_anomaly(tmp_path, col, value):
    base = write_run(tmp_path)
    file = base.with_suffix(".csv")
    values = np.loadtxt(file, delimiter=",", skiprows=1)
    values[40, col] = value
    np.savetxt(file, values, delimiter=",", header=",".join(FIELDS), comments="")
    result = process(base, tmp_path / "models")
    assert result["status"] == "rejected"
    assert not result["proposal"]


def test_no_leakage_missing_or_corrupt(tmp_path):
    base = write_run(tmp_path, 7)
    path = base.with_suffix(".csv")
    path.write_text(path.read_text().splitlines()[0] + "\n" +
                    "\n".join(path.read_text().splitlines()[5:]))
    assert process(base, tmp_path)["status"] == "rejected"
    assert process(write_run(tmp_path, 8, firmware=""), tmp_path)["status"] == "rejected"
    no_camera = process(write_run(tmp_path, 9, camera={"valid": False}), tmp_path)
    assert no_camera["status"] == "measured"
    assert no_camera["metrics"]["external"] is None
    assert no_camera["metrics"]["internal"]["slip_mm"] is None
    assert process(write_run(tmp_path, 10, target_mm=50), tmp_path)["status"] == "rejected"
    assert process(write_run(tmp_path, 11, profile="new"), tmp_path)["status"] == "measured"


def test_ff_and_holdout(tmp_path):
    models = tmp_path / "models"
    for i in range(8):
        result = process(write_ff(tmp_path, i, uid=i+1), models)
        assert result["progress"] == i + 1
        assert result["status"] == ("collecting" if i < 7 else "candidate"), result
    proposal = result["proposal"]
    assert proposal["ksL"] == pytest.approx(.01, abs=.0005)
    assert proposal["kvL"] == pytest.approx(.001, rel=.01)
    assert proposal["kaR"] == pytest.approx(.0012*.06, rel=.03)
    model = load_model(models, result["version"])
    assert model["train"] == [1, 2, 3, 4]
    assert model["holdout"] == [5, 6, 7, 8]
    assert model["fit"]["left"]["holdout"]["rmse"] < .001
    diagnostics = model["fit"]["left"]
    assert len(diagnostics["singular_values"]) == len(diagnostics["coefficient_jackknife95"]) == 3
    assert set(diagnostics["window_ms"]) == {"21", "31", "41"}
    assert len(diagnostics["lag1_by_trial"]) == 4
    assert 0 <= diagnostics["best_training_lag_ms"] <= 10
    res = model["fit"]["left"]["residual"]
    assert "gp" in res["cv_rmse"]
    if not res["accepted"]:
        with pytest.raises(ValueError):
            predict_residual(res, [[1, 80, 30]])
    test_payload = dict(res, accepted=True)
    query = [[1., 80., 70.], [1., 900., 10.]]
    pred = predict_residual(test_payload, query)
    assert pred[1] == 0 and np.max(abs(pred)) <= .02
    assert np.allclose(predict_residual(test_payload, query), pred)


def test_duplicate_index_and_mixed_calibration(tmp_path):
    assert process(write_ff(tmp_path, 0, 1), tmp_path)["progress"] == 1
    assert process(write_ff(tmp_path, 0, 2), tmp_path)["status"] == "rejected"
    other = write_ff(tmp_path, 1, 3)
    meta = read_meta(other)
    meta["params"]["mmR"] *= 2
    other.with_suffix(".json").write_text(json.dumps(meta))
    assert process(other, tmp_path)["progress"] == 1


@pytest.mark.parametrize("method", ["ei", "lcb"])
def test_optimization(tmp_path, method):
    records = []
    for i, gain in enumerate([1., 2., 3., 2.]):
        result = process(write_run(tmp_path, i+1, gain=gain, tuning=True,
                                   error=(gain-2.)**2 * 4), tmp_path)
        if i < 2:
            assert not result["proposal"]
    state = json.loads((tmp_path / "history.json").read_text("utf-8"))
    records.extend(state["runs"])
    tune = dict(key="posGain", lower=1, upper=4, method=method)
    proposal, info, _ = suggest(records, tune)
    assert 1 < proposal["posGain"] < 3 and proposal["posGain"] != 2
    assert info["sigma"] > 0 and info["saturation_upper"] < .1
    assert result["version"]
    first, second = [r["version"] for r in records[2:]]
    assert select_model(tmp_path, first) == {"posGain": 2.}
    select_model(tmp_path, second)
    assert rollback(tmp_path, records[0]["group"]) == {"posGain": 2.}
    with pytest.raises(ValueError):
        rollback(tmp_path, records[0]["group"])
    file = tmp_path / f"model-{first}.json"
    file.write_text("{}")
    with pytest.raises(ValueError):
        load_model(tmp_path, first)
    rejected = process(write_run(tmp_path, 7, gain=2.1, tuning=True, miss=1), tmp_path)
    assert not rejected["proposal"]
    blocked = process(write_run(tmp_path, 8, gain=1.8, tuning=True), tmp_path)
    assert not blocked["proposal"]


def test_ilc_and_slip(tmp_path):
    logs = []
    for uid in range(1, 4):
        base = write_run(tmp_path, uid, error=0.)
        m = read_meta(base)
        logs.append((m, read_rows(base, m)))
        result = process(base, tmp_path)
    model = load_model(tmp_path, result["version"])
    wave = model["ilc"]
    assert np.allclose(wave["left"], .001, atol=1e-6)
    assert np.allclose(learn_ilc(logs, wave)["right"], .00195, atol=1e-6)
    logs[0][0]["camera"].update(distance_mm=60, distance_error_mm=20)
    with pytest.raises(ValueError, match="滑り"):
        learn_ilc(logs)


def test_statistics():
    summary = stats([1, -1, 2, -2])
    assert summary["bias"] == 0
    assert summary["p95_abs"] == 2
    assert summary["rmse"] == pytest.approx(2.5**.5)
