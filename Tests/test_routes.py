"""Offline comparisons using the collect flow and analytic records."""
import asyncio
from dataclasses import replace

import pytest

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
    with pytest.raises(ValueError, match="同一原本"):
        compare([good, other])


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
