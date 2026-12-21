"""Offline comparisons using the collect flow and analytic records."""
import asyncio
import json
from dataclasses import replace

import pytest
import numpy as np

from App.communication.records import PROGRAM_FIELDS
from App.learning.quality import breakdown
from App.routes import compare, summarize
from App.session import Session
from Tests.test_session import BOARD, Device


def capture(root, name, boot, *, fault=False, route="A", firmware=None):
    dev = Device()
    dev.s = replace(dev.s, boot=boot, build=firmware or dev.s.build)
    dev.fault = fault
    dev.session = Session(root, BOARD, name, conditions=dict(route=route, calibration="fixture"))
    asyncio.run(dev.session.sync(dev))
    return dev.session.folder


def test_halted_runs_count_as_failures_only(tmp_path):
    good = capture(tmp_path, "good", b"aaaaaaaa")
    stopped = capture(tmp_path, "stopped", b"bbbbbbbb", fault=True)
    other = capture(tmp_path, "other", b"cccccccc", firmware=b"f"*16)
    a, = compare([good, stopped])["groups"]
    assert a["trials"] == 2 and a["failure_rate"] == .5 and a["failures"] == {"safety": 1}
    assert a["observed_total_s"]["n"] == 1
    assert a["sequences"][0]["segments"][0]["seconds"]["median"] == pytest.approx(.28)
    b, = compare([stopped])["groups"]
    assert b["observed_total_s"] is None and b["failure_rate"] == 1
    assert b["external_coverage"] is None
    assert all(group["n"] == 0 for group in b["by_end"].values())
    with pytest.raises(ValueError, match="同一原本"):
        compare([good, other])


def test_competition_outcomes_and_clock(tmp_path):
    folders = [capture(tmp_path, "good", b"aaaaaaaa"),
               capture(tmp_path, "halt", b"bbbbbbbb", fault=True)]
    initial, = compare(folders)["groups"]
    assert initial["competition"]["unknown"] == 1
    assert initial["competition"]["success_lower95"] is None
    assert initial["competition"]["success_rate"] is None
    good, halt = [dict(run=s["run"], sha256=s["sha256"], success=True)
                  for s in initial["sources"]]
    clock = [dict(run=good["run"], sha256=good["sha256"], seconds=.31)]
    result, = compare(folders, clock, [good])["groups"]
    comp = result["competition"]
    assert comp["success_rate"] == .5 and comp["failures"] == 1
    assert comp["success_lower95"] == pytest.approx(1-.95**.5)
    assert comp["successful_timing"]["external_s"]["median"] == .31
    lost, = compare(folders, clock, [good | dict(success=False)])["groups"]
    assert lost["failure_rate"] == .5
    assert lost["competition"]["success_lower95"] == 0
    assert lost["competition"]["successful_timing"]["external_s"] is None
    with pytest.raises(ValueError, match="異常試行"):
        compare(folders, outcomes=[halt])


@pytest.mark.parametrize("change", [dict(success=1), dict(success="false"), dict(success=None),
                                    dict(run="other"), dict(sha256="bad")])
def test_invalid_outcomes(tmp_path, change):
    folder = capture(tmp_path, "good", b"aaaaaaaa")
    source = compare([folder])["groups"][0]["sources"][0]
    entry = dict(run=source["run"], sha256=source["sha256"], success=True)
    with pytest.raises(ValueError):
        compare([folder], outcomes=[entry | change])


def test_duplicate_outcomes_and_small_sample(tmp_path):
    folder = capture(tmp_path, "good", b"aaaaaaaa")
    source = compare([folder])["groups"][0]["sources"][0]
    entry = dict(run=source["run"], sha256=source["sha256"], success=True)
    with pytest.raises(ValueError, match="重複"):
        compare([folder], outcomes=[entry, entry])
    result, = compare([folder], outcomes=[entry])["groups"]
    assert result["competition"]["success_lower95"] == pytest.approx(.05)


def test_reject_duplicate_mixed_and_damaged_sources(tmp_path):
    folder = capture(tmp_path, "first", b"aaaaaaaa")
    other = capture(tmp_path, "second", b"bbbbbbbb", route="B", fault=True)
    with pytest.raises(ValueError, match="重複"):
        compare([folder, folder])
    with pytest.raises(ValueError, match="混在"):
        compare([folder, other])
    next(folder.glob("run_*.csv")).write_bytes(b"broken")
    with pytest.raises(ValueError, match="破損"):
        compare([folder])


@pytest.mark.parametrize("stride", [1, 20])
@pytest.mark.parametrize("sign", [1, -1])
def test_segment_yaw_uses_fresh_samples_and_measured_intervals(stride, sign):
    rows = np.zeros(8, dtype=[(k, float) for k in PROGRAM_FIELDS])
    rows["us"] = np.arange(8)*1000*stride
    rows["us"][3] += 100
    rows["phase_flags"] = [1, 1, 2, 3, 0, 1, 1, 0]
    rows["segment_id"] = 3
    rows["rate_dps"] = sign*np.array([5, 5, -1, -2, 100, 8, 8, 0])
    rows["stale_ticks"] = [0, 1, 0, 0, 0, 0, 1, 0]
    rows["yaw_deg"] = sign*np.array([2, 3, 6, 5, 8, 9, 10, 11])
    timing = breakdown(rows)
    first, second = [s["yaw"] for s in timing["segments"]]
    assert first["fresh_samples"] == 3 and first["stale_samples"] == 1
    assert first["peak_abs_dps"] == 5 and first["delta_deg"] == 3*sign
    assert first["reversals"] == 1 and second["reversals"] is None
    a, b = .002*stride, .001*stride+.0001
    assert first["acceleration_rms_dps2"] == pytest.approx(np.sqrt((36/a+1/b)/(a+b)))
    assert second["peak_abs_dps"] == 8 and second["delta_deg"] is None
    rows["stale_ticks"][:4] = [1, 2, 0, 1]
    report = summarize([dict(failure=None, timing=t) for t in (timing, breakdown(rows))])
    group, tail = report["sequences"][0]["segments"]
    assert group["yaw"]["insufficient"] == 1
    assert group["yaw"]["delta_deg"]["median"] == 3*sign
    assert group["yaw"]["abs_delta_deg"]["median"] == 3
    assert group["yaw"]["reversals"]["n"] == 1
    assert tail["yaw"]["acceleration_rms_dps2"] is None


def test_yaw_deadband_and_missing_observations():
    rows = np.zeros(4, dtype=[(k, float) for k in PROGRAM_FIELDS])
    rows["us"] = np.arange(4)*1000
    rows["phase_flags"] = [1, 1, 0, 0]
    rows["rate_dps"] = [1, -1, 0, 0]
    assert breakdown(rows)["segments"][0]["yaw"]["reversals"] == 0
    rows["stale_ticks"][:2] = [1, 2]
    yaw = breakdown(rows)["segments"][0]["yaw"]
    assert yaw["peak_abs_dps"] is None and yaw["reversals"] is None


@pytest.mark.parametrize("stride", [1, 20])
def test_repeated_braking_and_hold_excursion(stride):
    rows = np.zeros(11, dtype=[(k, float) for k in PROGRAM_FIELDS])
    rows["us"] = np.arange(11)*stride*1000
    rows["phase_flags"] = [2, 2|16, 1, 2, 2, 3, 3, 4, 4, 4, 0]
    rows["left"] = [0, -4, -100, -200, -202, -203, -204, -204, -207, -204, 0]
    rows["right"] = -rows["left"]
    rows["measured_l"] = [-70, -20, 500, 40, 10, 5, 0, 0, -10, 0, 0]
    result = breakdown(rows, params=dict(mmL=-.5, mmR=.25))
    first, second, settle, hold = result["segments"][0]["stop_windows"]
    assert first["left"]["delta_mm"] == 2 and first["right"]["delta_mm"] == 1
    assert first["left"]["entry_mm_s"] == -70 and first["left"]["last_mm_s"] == -20
    assert second["left"]["delta_mm"] == 1 and settle["phase"] == "settling"
    assert hold["left"]["delta_mm"] == 0 and hold["left"]["peak_excursion_mm"] == 1.5
    rows["phase_flags"][3:5] = 1
    other = breakdown(rows, params=dict(mmL=-.25, mmR=.25))
    report = summarize([dict(failure=None, timing=t) for t in (result, other)])
    stops = report["sequences"][0]["segments"][0]["stops"]
    brake = stops["braking"]
    assert brake["runs"] == 2 and brake["windows"] == 3
    assert brake["left"]["peak_abs_mm_s"]["maximum"] == 70
    assert brake["left"]["peak_excursion_mm"]["median"] == 1.5
    assert stops["holding"]["right"]["abs_delta_mm"]["maximum"] == 0


@pytest.mark.parametrize("scale", [None, 0, True, float("nan"), 11])
def test_missing_wheel_scale_and_single_hold_sample(scale):
    rows = np.zeros(4, dtype=[(k, float) for k in PROGRAM_FIELDS])
    rows["us"] = np.arange(4)*1000
    rows["phase_flags"] = [3, 3, 4, 0]
    result = breakdown(rows, params=dict(mmL=scale, mmR=.25))
    report = summarize([dict(failure=None, timing=result)])
    stops = report["sequences"][0]["segments"][0]["stops"]
    assert "braking" not in stops and stops["holding"]["single_samples"] == 1
    assert stops["holding"]["right"]["abs_delta_mm"] is None
    assert stops["settling"]["left"]["peak_excursion_mm"] is None
    assert stops["settling"]["right"]["peak_excursion_mm"]["maximum"] == 0


def test_wait_distribution_and_different_segment_sequences():
    def run(ids, wait):
        segments = [dict(id=i, motion_type=1, seconds=.2, phase_s={"tracking": .2},
                         saturated_s=0.) for i in ids]
        return dict(failure=None, timing=dict(total_s=.2*len(ids)+wait, end_observed=False,
                    segments=segments, joins=[dict(between_s=wait)]))
    report = summarize([run([1, 2], .1), run([1, 2], .3), run([2], 0)])
    a, b = report["sequences"]
    assert a["n"] == 2 and b["n"] == 1 and report["unobserved_ends"] == 3
    stats = a["segments"][0]["wait_to_next_s"]
    assert stats["median"] == pytest.approx(.2) and stats["std"] == pytest.approx(.1)
    assert stats["p95"] == pytest.approx(.29)
    assert b["segments"][0]["wait_to_next_s"] is None


def test_external_timing_counts_only_matched_successes(tmp_path):
    good = capture(tmp_path, "good", b"aaaaaaaa")
    stopped = capture(tmp_path, "stopped", b"bbbbbbbb", fault=True)
    folders = [good, stopped]
    group, = compare(folders)["groups"]
    assert group["external_s"] is None and group["missing_external"] == 1
    entries = [dict(run=s["run"], sha256=s["sha256"], seconds=t)
               for s, t in zip(group["sources"], [.27, .1])]
    result, = compare(folders, entries)["groups"]
    assert result["external_pairs"] == 1 and result["missing_external"] == 0
    assert result["external_minus_observed_s"]["median"] == pytest.approx(-.01)
    assert result["absolute_difference_s"]["median"] == pytest.approx(.01)
    assert result["sources"][1]["observed_s"] is None
    assert result["sources"][1]["external_minus_observed_s"] is None
    assert result["sources"][0]["external_minus_observed_s"] == pytest.approx(-.01)
    assert result["observed_total_s"] == group["observed_total_s"]
    assert result["failure_rate"] == .5


def test_end_coverage_separates_missing_and_failed_runs():
    def run(end, elapsed, clock):
        return dict(failure=None, external_s=clock,
                    timing=dict(segments=[], total_s=elapsed, end_observed=end))

    result = summarize([run(True, 1., .98), run(False, 1.1, 1.2), run(False, 3., None),
                        dict(failure="safety", external_s=.5, timing=None)])
    a, b = result["by_end"]["observed"], result["by_end"]["unobserved"]
    assert a["external_coverage"] == 1 and a["n"] == 1
    assert a["external_minus_observed_s"]["median"] == pytest.approx(-.02)
    assert b["external_coverage"] == .5 and b["missing_external"] == 1
    assert b["external_minus_observed_s"]["median"] == pytest.approx(.1)
    assert b["observed_total_s"]["n"] == 2 and b["paired_observed_s"]["median"] == 1.1
    assert result["external_pairs"] == 2 and result["failure_rate"] == .25
    assert result["unobserved_ends"] == 2 and result["external_coverage"] == pytest.approx(2/3)


def test_invalid_or_unrelated_external_timing(tmp_path):
    folder = capture(tmp_path, "good", b"aaaaaaaa")
    source = compare([folder])["groups"][0]["sources"][0]
    entry = dict(run=source["run"], sha256=source["sha256"], seconds=.31)
    for changes in ({"sha256": "bad"}, {"run": "other"}, {"seconds": True},
                    {"seconds": 0}, {"seconds": float("nan")}, {"seconds": -1}):
        with pytest.raises(ValueError):
            compare([folder], [entry | changes])
    with pytest.raises(ValueError, match="重複"):
        compare([folder], [entry, entry])


@pytest.mark.parametrize("field", ["initial_calibration", "profile"])
def test_check_collect_calibration_and_profile(tmp_path, field):
    from App.communication import records
    folder = capture(tmp_path, "good", b"aaaaaaaa")
    path = folder / "checkpoint.json"
    state = json.loads(path.read_bytes())["state"]
    if field == "profile":
        state["contract"]["profile"] = "different"
    else:
        state[field] += 1
    records.write_json(path, dict(state=state, sha256=records.sha(records.encode(state))))
    with pytest.raises(ValueError, match="校正"):
        compare([folder])
