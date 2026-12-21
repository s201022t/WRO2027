"""Unit tests on analytic arrays and persisted logs, never machine performance claims."""
from concurrent.futures import ThreadPoolExecutor
import json
import sqlite3

import numpy as np
import pytest

from App.communication.records import FIELDS_V2, PROGRAM_FIELDS
from App.learning import compare, history, load_model, process, propose
from App.learning.logs import digest, read_meta
from App.learning.optimize import search_space
from App.learning.sysid import _correction
from Tests.test_learning import write_run

LIMITS = dict(distance_error_mm=2, angle_error_deg=.5, stop_speed=10, stop_rate=1,
              improvement=.05)
TUNE = dict(bounds=dict(kpL=[.001, .005], kpR=[.001, .005]), max_step=.05, budget=8,
            limits=LIMITS)


def v2(folder, uid, *, board="ab", boot_id="cd", tune=None, **changes):
    folder.mkdir(exist_ok=True)
    base = write_run(folder, uid, board=board, boot_id=boot_id, camera=None, schema=2, tune=tune)
    meta = read_meta(base)
    meta["params"].update(kpL=.002, kpR=.002)
    data = np.zeros((450, len(FIELDS_V2)), dtype=int)
    data[:, 0] = np.arange(len(data))*1000
    data[:, 9] = uid
    data[10:410, 5:7] = 110
    data[10:410, 7:9] = 100
    data[10:410, 17:19] = 100
    data[10:430, 19] = 1
    data[10:410, 21] = 1
    data[410:430, 21] = 3
    data[:, 2] = np.clip(np.arange(len(data))-10, 0, 400)*1000
    data[:, 1] = -data[:, 2]
    np.savetxt(base.with_suffix(".csv"), data, delimiter=",", header=",".join(FIELDS_V2),
               comments="", fmt="%d")
    meta["csv_sha256"] = digest(base.with_suffix(".csv").read_bytes())
    meta.update(changes)
    base.with_suffix(".json").write_text(json.dumps(meta))
    return base


def test_camera_independent_cross_directory_ilc(tmp_path):
    index = tmp_path / "index"
    for i in range(1, 4):
        result = process(v2(tmp_path / str(i), i), index)
        assert result["status"] == "measured", result
    m = result["metrics"]
    assert m["external"] is None
    assert m["internal"]["distance_mm"] == pytest.approx(40)
    assert m["internal"]["speed_rmse"] == pytest.approx(10*np.sqrt(400/420))
    assert m["internal"]["stop_speed"] == m["internal"]["stop_rate"] == 0
    assert m["phases"]["seconds"]["settling"] == pytest.approx(.02)
    assert m["phases"]["total_s"] == pytest.approx(.42)
    assert sum(m["phases"]["seconds"].values()) == pytest.approx(.42)
    model = load_model(index, result["version"])
    assert model["ilc_sources"] == [1, 2, 3] and model["status"] == "analysis_only"
    assert all(x["csv_sha256"] for x in model["data"])
    assert not (index / "history.json").exists()


def test_program_decimation_and_line_event_time(tmp_path):
    base = write_run(tmp_path, mode=5, schema=2, stride=20, n=7)
    x = np.zeros((7, len(PROGRAM_FIELDS)), int)
    x[:, 0] = np.arange(7)*20000
    x[:, 19] = [0, 1, 1, 1, 2, 2, 0]
    x[:, 21] = [0, 1, 1 | (1 << 5), 3, 5, 5, 0]
    x[2, 22] = 1 | (3 << 4)
    x[2, -1] = 14
    np.savetxt(base.with_suffix(".csv"), x, delimiter=",", header=",".join(PROGRAM_FIELDS),
               comments="", fmt="%d")
    result = process(base, tmp_path)
    assert result["status"] == "diagnostic" and not result["proposal"]
    phases = result["metrics"]["phases"]
    assert phases["events"][0]["line_detected_us_estimate"] == 26000
    assert phases["seconds"]["arm_wait"] == pytest.approx(.04)
    assert phases["concurrent_servo_s"] == pytest.approx(.02)
    assert phases["total_s"] == pytest.approx(.10)


@pytest.mark.parametrize("stride", [1, 20])
def test_segment_phases_and_waits_partition_active_span(stride):
    from App.learning.quality import breakdown
    rows = np.zeros(12, dtype=[(k, float) for k in PROGRAM_FIELDS])
    rows["us"] = np.arange(len(rows))*stride*1000
    rows["us"][6] += 120  # Account on the measured clock.
    rows["segment_id"] = [0, 3, 3, 3, 3, 0, 0, 1, 1, 3, 3, 0]
    rows["phase_flags"] = [0, 1, 1 | 32 | 16, 2, 3, 0, 0, 5, 4, 1, 3, 0]
    rows["measured_r"][2] = -60
    out = breakdown(rows)
    tick = stride / 1000
    assert [s["id"] for s in out["segments"]] == [3, 1, 3]
    a, b, c = out["segments"]
    assert a["phase_s"] == pytest.approx(dict(slow=tick, tracking=tick, braking=tick, settling=tick))
    assert a["concurrent_servo_s"] == a["saturated_s"] == pytest.approx(tick)
    assert b["phase_s"] == pytest.approx(dict(arm_wait=tick, holding=tick))
    assert c["phase_s"] == pytest.approx(dict(slow=tick, settling=tick))
    assert [j["between_s"] for j in out["joins"]] == pytest.approx([2*tick, 0])
    assert out["end_observed"] and out["max_sample_gap_us"] == stride*1000+120
    accounted = sum(s["seconds"] for s in out["segments"]) + sum(j["between_s"] for j in out["joins"])
    assert accounted == pytest.approx(out["total_s"])
    assert accounted == pytest.approx(10*tick)


def test_only_final_row_active_is_not_a_zero_second_run():
    from App.learning.quality import breakdown
    rows = np.zeros(3, dtype=[(k, float) for k in PROGRAM_FIELDS])
    rows["us"] = [0, 20000, 40000]
    rows["phase_flags"] = [0, 0, 1]
    with pytest.raises(ValueError, match="所要時間"):
        breakdown(rows)
    rows["phase_flags"] = [0, 1, 0]
    assert breakdown(rows)["total_s"] == pytest.approx(.02)


def test_no_invented_tail_when_last_sample_is_active():
    from App.learning.quality import breakdown
    rows = np.zeros(3, dtype=[(k, float) for k in PROGRAM_FIELDS])
    rows["us"] = [0, 20000, 40000]
    rows["phase_flags"] = [0, 1, 3]
    out = breakdown(rows)
    assert not out["end_observed"] and not out["joins"]
    assert out["total_s"] == pytest.approx(.02)
    assert out["segments"][0]["phase_s"]["settling"] == 0


def test_concurrent_resume_and_boards(tmp_path):
    base = v2(tmp_path / "one", 1)
    with ThreadPoolExecutor(4) as executor:
        results = list(executor.map(lambda _: process(base, tmp_path), range(4)))
    assert sorted(r["status"] for r in results) == ["duplicate"]*3 + ["measured"]
    assert all(r["metrics"] == results[0]["metrics"] for r in results)
    other = v2(tmp_path / "two", 1, board="ff")
    assert process(other, tmp_path)["status"] == "measured"
    meta = read_meta(base)
    meta["firmware"] = "changed"
    base.with_suffix(".json").write_text(json.dumps(meta))
    assert process(base, tmp_path)["failure"] == "data"
    with pytest.raises(RuntimeError), history.transaction(tmp_path) as db:
        db.execute("DELETE FROM runs")
        raise RuntimeError("interrupted before commit")
    with history.transaction(tmp_path) as db:
        assert db.execute("SELECT COUNT(*) FROM runs").fetchone() == (3,)


def test_legacy_index_migration(tmp_path):
    old = dict(schema=1, runs=[dict(id=99, ok=True, status="measured")], selected={})
    (tmp_path / "history.json").write_text(json.dumps(old))
    assert process(v2(tmp_path, 1), tmp_path)["status"] == "measured"
    with sqlite3.connect(tmp_path / "history.sqlite3") as db:
        assert db.execute("SELECT COUNT(*) FROM runs").fetchone() == (2,)
    assert json.loads((tmp_path / "history.json").read_text()) == old


@pytest.mark.parametrize("fault,expected", [
    (dict(fault=5), "safety"), (dict(miss=1), "safety"), (dict(csv_sha256="ab"), "data"),
    (dict(config_sha256="ab"), "data"), (dict(count=449), "data"),
    (dict(anomalies=["missing"]), "data")])
def test_bad_log_rejected(tmp_path, fault, expected):
    result = process(v2(tmp_path, 1, **fault), tmp_path)
    assert result["failure"] == expected
    assert not result["proposal"]


@pytest.mark.parametrize("kind", ["short", "drift", "deadline"])
def test_short_period_total_drift_and_deadline(tmp_path, kind):
    base = write_run(tmp_path, camera=None)
    data = base.with_suffix(".csv")
    values = np.loadtxt(data, delimiter=",", skiprows=1)
    if kind == "short":
        values[50, 0] -= 601
    elif kind == "drift":
        values[:, 0] += 3*np.arange(len(values))
    else:
        values[50, 13:15] = (999, 1)
    np.savetxt(data, values, delimiter=",", header=",".join(FIELDS_V2[:17]), comments="", fmt="%d")
    result = process(base, tmp_path)
    assert result["failure"] == ("safety" if kind == "deadline" else "data")


def test_multivariate_search_pipeline(tmp_path):
    for i in range(1, 6):
        result = process(v2(tmp_path, i, tune=TUNE), tmp_path)
        if i < 5:
            assert not result["proposal"]
    assert result["status"] == "candidate"
    version = load_model(tmp_path, result["version"])
    candidate = result["proposal"]
    assert candidate == version["proposal"]
    assert set(candidate) == {"kpL", "kpR"}
    assert 0 < max(abs(x-.002) for x in candidate.values()) <= .05*.004
    assert result["metrics"]["search"]["saturation_upper"] < .1
    repeated = process(v2(tmp_path, 5, tune=TUNE), tmp_path)
    assert repeated["original_status"] == "candidate" and repeated["proposal"] == candidate
    assert process(v2(tmp_path, 6, tune=TUNE, fault=8), tmp_path)["failure"] == "safety"
    blocked = process(v2(tmp_path, 7, tune=TUNE), tmp_path)
    assert not blocked["proposal"] and blocked["failure"] == "safety"


@pytest.mark.parametrize("change", [
    dict(bounds={"cap": [.1, .2]}), dict(bounds={"kpL": [0, .01], "posGain": [1, 5]}),
    dict(bounds={"kvL": [0, .02]}), dict(budget=31), dict(max_step=.2), dict(max_step=np.nan)])
def test_unapproved_search_space(change):
    with pytest.raises(ValueError):
        search_space(TUNE | change)


def point(uid, config, duration):
    return dict(run_id=uid, config=config, condition="fixed", duration_s=duration,
                distance_error_mm=.2, angle_error_deg=.1, stop_speed=0, stop_rate=0,
                speed_rmse=1., saturation=.01, deadline_misses=0, ok=True)


def test_random_baseline_budget_and_exclusion():
    baseline = dict(kpL=.002, kpR=.002)
    runs = [dict(ok=True, gains=baseline, measurement=point(i, "a", 2)) for i in range(5)]
    tune = TUNE | {"method": "random"}
    candidate, _, _ = propose(runs, tune)
    assert candidate
    runs.append(dict(ok=False, gains=candidate, failure="performance"))
    runs.append(runs[0])
    another, info, _ = propose(runs, tune)
    assert info["excluded"] == [candidate] and candidate != another
    assert not propose(runs+[runs[0]], tune)[0]


def test_independent_acceptance_gate():
    pairs = [[point(i, "a", 2), point(i+10, "b", 1.8)] for i in range(5)]
    result = compare(pairs, LIMITS)
    assert result["pass_gate"] and result["improvement"] == pytest.approx(.10)
    assert result["candidate"]["success_lower95"] < .99
    assert not compare(pairs[:4], LIMITS)["pass_gate"]
    assert not compare(pairs+[pairs[0]], LIMITS)["pass_gate"]
    for change in [dict(config="a"), dict(condition="different"), dict(stop_speed=11),
                   dict(deadline_misses=1), dict(ok=False), dict(angle_error_deg=1)]:
        updated = pairs[:-1] + [[pairs[-1][0], pairs[-1][1] | change]]
        assert not compare(updated, LIMITS)["pass_gate"]
    assert not compare(pairs, LIMITS | dict(improvement=.15))["pass_gate"]
    pairs[-1][1]["speed_rmse"] = 2.
    assert not compare(pairs, LIMITS, final=True)["pass_gate"]


def test_residual_joint_support_and_slew():
    class Constant:
        @staticmethod
        def predict(x):
            return np.full(len(x), .2)

    training = np.array([[1, 20, 100], [1, 100, 20]])
    unseen = [1, 100, 100]  # In each marginal range, far from both observed pairs.
    query = np.array([unseen] + [[1, 20, 100]]*30 + [unseen])
    correction = _correction(Constant(), training, query, ordered=True)
    assert correction[0] == correction[-1] == 0 and correction.max() == pytest.approx(.02)
    assert np.max(abs(np.diff(correction))) <= .00200001
