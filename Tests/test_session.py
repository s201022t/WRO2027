"""Fault injection at PC transaction boundaries, using synthetic Track records only."""
import asyncio
from dataclasses import replace
import json
import struct
import subprocess
import sys
import zlib

import pytest

from App.communication import records, wire
from App.communication.wire import Op, PARAM_FORMAT, PARAMS, pack_settings
from App.session import Session, candidate, config_hash, crc, owner, validate_plan

BOARD = "3132333435363738"
BASELINE = dict(zip(PARAMS, PARAM_FORMAT.unpack(PARAM_FORMAT.pack(
    .1, .1, 170, .01, .001, .0001, .0015, .02, .01, .001, .0001, .0015, .02,
    1, 2, .5, .2, 1, .3, 10, 3))))
PLAN = dict(firmware="0123456789abcdef", config_sha256=config_hash(BASELINE),
            conditions={"calibration": "test"}, target_mm=2, target_deg=0, duration_s=.2,
            tune=dict(bounds={"kpL": [.001, .002], "kpR": [.001, .002]}, max_step=.05, budget=6),
            limits=dict(distance_error_mm=1, angle_error_deg=.3, stop_speed=10, stop_rate=3,
                        improvement=.05), save=True)


def binary(uid, ticks, fault=0):
    """Fixed analytic data for testing data flow, with a distinct timestamp per run."""
    raw = bytearray(struct.pack("<8I", uid, ticks+20, fault, 0, 100, 50, 3, 1))
    for i in range(ticks+20):
        count = min(20, round(i*20/ticks))
        v = 10 if i < ticks-1 else 0
        raw.extend(records.ROW_V2.pack(uid+1000*i, count, count, 0, 0, v, v, v*10, v*10,
                                       1, 2, 3, 4, 100, 0, 0, 30, v, v, 0, 1, int(i < ticks), 0))
    return raw


class Device:
    def __init__(self):
        self.settings_now = BASELINE
        self.s = wire.Status(2, 3, 71, 0, 0, 115200, 3, 0, 2., 0., .2, 0,
                             PLAN["firmware"].encode(), b"x"*16, bytes.fromhex(BOARD),
                             b"abcdefgh", 0, crc(BASELINE))
        self.actions = []
        self.drop_after = set()
        self.degrade = False
        self.fault = False

    async def settings(self):
        return self.settings_now

    async def diagnostics(self):
        return dict(calibration_version=1, bias_dps=.1, log_drops=0)

    async def info(self):
        # The fixture provides the next complete local run only at the wait boundary.
        d = self.session.state
        if not self.s.uid and d["phase"] == "WAIT_LOCAL_START":
            uid = len(d["trials"])+1
            ticks = 280 if self.settings_now == BASELINE else 220
            if self.degrade and d["stage"] == "final" and self.settings_now != BASELINE:
                ticks = 290
            self.payload = binary(uid, ticks, fault=8 if self.fault else 0)
            self.s = replace(self.s, uid=uid, total=len(self.payload), log_crc=zlib.crc32(self.payload))
        return self.s

    async def call(self, op, arg, body):
        assert op == Op.BLOCK and struct.unpack("<I", body)[0] == self.s.uid
        return self.payload[arg:arg+512]

    async def signed(self, op, arg=0, body=b"", *, status):
        assert status == self.s
        d = self.session.state
        if op == Op.ACK:
            assert d["phase"] == "ACK" and arg == self.s.uid
            meta = records.verify(self.session.folder / d["base"], d["metadata_hash"])
            assert meta["id"] == arg and meta["params"] == self.settings_now
            assert meta["diagnostics"]["bias_dps"] == .1
            self.s = replace(self.s, uid=0, total=0, acknowledged=arg, flags=87, log_crc=0)
        elif op == Op.SET:
            assert d["phase"] == "SET" and body != pack_settings(self.settings_now)
            self.settings_now = dict(zip(PARAMS, PARAM_FORMAT.unpack(body)))
            assert self.settings_now["cap"] == BASELINE["cap"]
            self.s = replace(self.s, flags=71)
        else:
            assert op == Op.SAVE and self.s.flags & 16 and d["phase"] == "SAVE"
            assert d["reports"]["final"]["pass_gate"]
            self.s = replace(self.s, generation=1, stored_crc=crc(self.settings_now), flags=71)
        self.actions.append(op)
        if op in self.drop_after:
            self.drop_after.remove(op)
            raise ConnectionError("response lost")


def run_session(tmp_path, dev, plan=PLAN):
    for attempt in range(4):
        dev.session = Session(tmp_path, BOARD, "trial", plan=plan)
        try:
            asyncio.run(dev.session.sync(dev))
        except ConnectionError:
            if attempt == 3:
                raise
        else:
            dev.session.finish()
            return dev.session.state


def test_same_budget_interleaved_trials_and_lost_set_save_ack(tmp_path):
    dev = Device()
    dev.drop_after = {Op.ACK, Op.SET, Op.SAVE}
    state = run_session(tmp_path, dev)
    assert state["phase"] == "SAVED"
    assert dev.actions.count(Op.ACK) == 26 and dev.actions.count(Op.SAVE) == 1
    trials = state["trials"]
    assert [t["stage"] for t in trials] == ["search"]*6+["validation"]*10+["final"]*10
    assert [t["role"] for t in trials[6:]] == ["baseline", "selected"]*10
    assert len({t["run"] for t in trials}) == 26
    assert not dev.drop_after
    assert run_session(tmp_path, dev) == state and dev.actions.count(Op.SAVE) == 1
    manifest = next((tmp_path / "artifacts/models").glob("*/manifest.json"))
    assert json.loads(manifest.read_bytes())["adopted"] == dev.settings_now != BASELINE


def test_degradation_on_unseen_runs_restores_full_baseline(tmp_path):
    dev = Device()
    dev.degrade = True
    state = run_session(tmp_path, dev)
    assert state["reports"]["validation"]["pass_gate"]
    assert not state["reports"]["final"]["pass_gate"]
    assert state["phase"] == "RESTORED" and dev.settings_now == BASELINE
    assert Op.SAVE not in dev.actions


def test_hardware_fault_stops_without_new_settings(tmp_path):
    dev = Device()
    dev.fault = True
    state = run_session(tmp_path, dev)
    assert state["phase"] == "HALTED"
    assert dev.actions == [Op.ACK] and state["trials"][0]["failure"] == "safety"


def test_disk_failure_cannot_ack_and_boot_change_cannot_resume(tmp_path, monkeypatch):
    dev = Device()
    dev.session = Session(tmp_path, BOARD, "trial")
    original = records.atomic

    def fail(path, raw, **kwargs):
        if path.suffix == ".csv":
            raise OSError("disk full")
        return original(path, raw, **kwargs)

    monkeypatch.setattr(records, "atomic", fail)
    with pytest.raises(OSError, match="disk full"):
        asyncio.run(dev.session.sync(dev))
    assert not dev.actions
    monkeypatch.setattr(records, "atomic", original)
    dev.s = replace(dev.s, boot=b"new boot")
    with pytest.raises(ValueError, match="電源"):
        run_session(tmp_path, dev, None)
    assert not dev.actions
    dev.s = replace(dev.s, boot=b"abcdefgh")
    assert run_session(tmp_path, dev, None)["phase"] == "COLLECTED"
    assert dev.actions == [Op.ACK]


def test_no_wrong_board_or_out_of_range_write(tmp_path):
    dev = Device()
    dev.s = replace(dev.s, board=b"87654321")
    with pytest.raises(ValueError, match="別機体"):
        run_session(tmp_path, dev)
    with pytest.raises(ValueError):
        validate_plan(PLAN | {"config_sha256": "0"*64}, dev.s, BASELINE)
    with pytest.raises(ValueError):
        candidate(PLAN, BASELINE, {"cap": .3})
    with pytest.raises(ValueError):
        candidate(PLAN, BASELINE, {"kpL": .0018, "kpR": .0015})
    assert not dev.actions


def test_calibration_change_before_final_reverts_candidate(tmp_path):
    class Recalibrated(Device):
        async def diagnostics(self):
            version = 2 if self.session.state["stage"] == "final" else 1
            return dict(calibration_version=version, log_drops=0, bias_dps=.1)

    dev = Recalibrated()
    state = run_session(tmp_path, dev)
    assert state["phase"] == "RESTORED" and "校正" in state["reason"]
    assert len(state["trials"]) == 16
    assert Op.SAVE not in dev.actions and dev.settings_now == BASELINE


def test_cross_process_board_owner(tmp_path):
    script = """
from App.session import owner
from pathlib import Path
import sys
try:
    with owner(Path(sys.argv[1])):
        pass
except OSError:
    sys.exit(5)
"""
    args = [sys.executable, "-c", script, str(tmp_path)]
    with owner(tmp_path):
        assert subprocess.run(args, timeout=30).returncode == 5
    assert subprocess.run(args, timeout=30).returncode == 0
