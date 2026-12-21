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
from App.session import Session, candidate, config_hash, crc, owner, validate_plan, verify_report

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
        self.s = replace(self.s, challenge=len(self.actions).to_bytes(16, "little"))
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
    assert verify_report(manifest.parent, BOARD)["runs"] == 26
    checked = verify_report(manifest.parent, BOARD, dev.session.folder)
    assert checked["raw_verified"] and checked["recomputed_runs"] == 26
    with pytest.raises(ValueError):
        verify_report(manifest.parent, "deadbeefdeadbeef")
    report = manifest.parent / "evaluation.json"
    assert "nonce" not in json.loads(report.read_bytes())
    report.write_bytes(report.read_bytes()+b" ")
    with pytest.raises(ValueError, match="ハッシュ"):
        verify_report(manifest.parent, BOARD)


def test_verify_recomputes_metrics_even_if_report_hash_is_updated(tmp_path):
    dev = Device()
    state = run_session(tmp_path, dev)
    # Repack an incorrect derived value that does not participate in the adoption gate.
    state["trials"][0]["internal"]["speed_mae"] += 1
    dev.session.finish()
    directory = tmp_path / "artifacts/models" / records.sha(records.encode(state))[:20]
    assert verify_report(directory, BOARD)["recomputed_runs"] == 0
    with pytest.raises(ValueError, match="走行指標"):
        verify_report(directory, BOARD, dev.session.folder)


def test_degradation_on_unseen_runs_restores_full_baseline(tmp_path):
    dev = Device()
    dev.degrade = True
    state = run_session(tmp_path, dev)
    assert state["reports"]["validation"]["pass_gate"]
    assert not state["reports"]["final"]["pass_gate"]
    assert state["phase"] == "RESTORED" and dev.settings_now == BASELINE
    assert Op.SAVE not in dev.actions


@pytest.mark.parametrize(("stage", "count"), [("validation", 8), ("final", 18)])
def test_first_out_of_tolerance_run_ends_comparison(tmp_path, stage, count):
    class Inaccurate(Device):
        async def info(self):
            s = await super().info()
            d = self.session.state
            if d["phase"] == "WAIT_LOCAL_START" and d["stage"] == stage and d["role"] == "selected":
                # A clean frame with a 0.5 degree yaw error, exceeding the 0.3 degree limit.
                struct.pack_into("<f", self.payload, len(self.payload)-records.ROW_V2.size+12, .5)
                self.s = replace(s, log_crc=zlib.crc32(self.payload))
            return self.s

    dev = Inaccurate()
    state = run_session(tmp_path, dev)
    assert state["phase"] == "RESTORED" and dev.settings_now == BASELINE
    assert Op.SAVE not in dev.actions and len(state["trials"]) == count
    trial = state["trials"][-1]
    assert trial["failure"] == "performance" and trial["internal"]["angle_error_deg"] == .5
    report = json.loads((dev.session.folder / "analysis" / (state["base"] + ".json")).read_bytes())
    assert report["trial"] == trial and report["metrics"]["phases"]["total_s"] > 0
    assert not report["proposal"]


def test_collect_conditions_and_analysis_survive_restart(tmp_path, monkeypatch):
    dev = Device()
    conditions = {"load": "A", "day": "day1", "surface": "mat1"}
    dev.session = Session(tmp_path, BOARD, "trial", conditions=conditions)
    checkpoint = dev.session.checkpoint

    def interrupt_after_analysis(phase, **changes):
        if phase == "COLLECTED":
            raise OSError("interrupted")
        checkpoint(phase, **changes)

    monkeypatch.setattr(dev.session, "checkpoint", interrupt_after_analysis)
    with pytest.raises(OSError, match="interrupted"):
        asyncio.run(dev.session.sync(dev))
    with pytest.raises(ValueError, match="別の試験条件"):
        Session(tmp_path, BOARD, "trial", conditions={"load": "B"})
    dev.session = Session(tmp_path, BOARD, "trial", conditions=conditions)
    asyncio.run(dev.session.sync(dev))
    d = dev.session.state
    assert dev.actions == [Op.ACK] and d["phase"] == "COLLECTED" and len(d["trials"]) == 1
    meta = records.verify(dev.session.folder / d["base"], d["metadata_hash"])
    assert meta["conditions"] == conditions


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


@pytest.mark.parametrize("stage", ["part", "bin", "ack", "evaluate", "short", "crc", "foreign", "changed"])
def test_offline_recovery_never_acknowledges_or_advances(tmp_path, monkeypatch, stage):
    from argparse import Namespace
    from App.session import run
    dev = Device()
    dev.session = Session(tmp_path, BOARD, "archive", plan=PLAN)
    original = records.atomic
    def interrupt(path, raw, **kwargs):
        if ((stage in ("part", "short", "crc", "foreign") and path.suffix == ".bin")
                or (stage == "bin" and path.suffix == ".csv")
                or (stage in ("ack", "changed") and path.name == "checkpoint.json"
                    and json.loads(raw)["state"]["phase"] == "EVALUATE")
                or (stage == "evaluate" and path.parent.name == "analysis")):
            raise OSError("interrupted")
        original(path, raw, **kwargs)
    monkeypatch.setattr(records, "atomic", interrupt)
    with pytest.raises(OSError, match="interrupted"):
        asyncio.run(dev.session.sync(dev))
    monkeypatch.setattr(records, "atomic", original)
    monkeypatch.setattr(wire, "ROOT", tmp_path)
    monkeypatch.setattr(wire, "connect", lambda *_: pytest.fail("unexpected BLE connection"))
    folder = dev.session.folder
    if stage in ("short", "crc", "foreign"):
        path = next(folder.glob("*.part"))
        raw = bytearray(path.read_bytes())
        raw[0 if stage == "foreign" else -1] ^= 1
        path.write_bytes(raw[:-8] if stage == "short" else raw)
    if stage == "changed":
        next(folder.glob("*.csv")).write_bytes(b"changed")
    def snapshot():
        return {p.name: p.read_bytes() for p in folder.iterdir() if p.is_file()}
    before, writes = snapshot(), dev.actions.copy()
    args = Namespace(action="recover", board=BOARD, profile="archive")
    if stage in ("short", "crc", "foreign", "changed"):
        with pytest.raises(ValueError):
            asyncio.run(run(args))
        assert not list((folder / "recovered").glob("*.bin"))
    else:
        for _ in range(2):
            assert asyncio.run(run(args)) == 0
        path = next((folder / "recovered").glob("*.json"))
        assert path.with_suffix(".bin").read_bytes() == dev.payload
        meta = records.verify(path.with_suffix(""), records.sha(path.read_bytes()))
        assert meta["trial_number"] == 1 and meta["conditions"] == PLAN["conditions"]
    assert before == snapshot() and dev.actions == writes


@pytest.mark.parametrize("case", ["resume", "redownload", "lost_ack", "changed_size",
                                  "missing", ".bin", ".csv", ".json", "after_ack"])
def test_receive_after_offline_recovery(tmp_path, monkeypatch, case):
    dev = Device()
    dev.session = Session(tmp_path, BOARD, "resume")
    original = records.atomic

    def interrupt(path, raw, **kwargs):
        if path.suffix == ".bin":
            raise OSError("PC stopped after final block")
        original(path, raw, **kwargs)

    with monkeypatch.context() as patch:
        patch.setattr(records, "atomic", interrupt)
        with pytest.raises(OSError, match="final block"):
            asyncio.run(dev.session.sync(dev))
    recovered = dev.session.recover()
    assert not dev.actions
    folder = dev.session.folder
    if case == "redownload":
        next(folder.glob("*.part")).write_bytes(b"")
    if case in (".bin", ".csv", ".json"):
        with recovered.with_suffix(case).open("ab") as file:
            file.write(b"x")
    if case == "missing":
        recovered.with_suffix(".csv").unlink()
    if case in ("lost_ack", "after_ack"):
        dev.drop_after = {Op.ACK}
    if case == "changed_size":
        info = dev.info
        async def changed_size():
            s = await info()
            return replace(s, total=s.total+1) if dev.session.state["phase"] == "ACK" else s
        monkeypatch.setattr(dev, "info", changed_size)

    def resume():
        dev.session = Session(tmp_path, BOARD, "resume")
        asyncio.run(dev.session.sync(dev))

    if case in (".bin", ".csv", ".json", "missing", "changed_size"):
        with pytest.raises(ValueError, match="復旧コピー|ACK 対象"):
            resume()
        assert dev.actions == [] and dev.session.state["phase"] == "ACK"
        if case != "missing":
            return
        dev.session.recover()  # Rebuild only the missing file, without ACK.
        assert not dev.actions
    if dev.drop_after:
        with pytest.raises(ConnectionError):
            resume()
        if case == "after_ack":
            recovered.with_suffix(".bin").write_bytes(b"")
            with pytest.raises(ValueError, match="復旧コピー"):
                resume()
            assert dev.actions == [Op.ACK] and not dev.session.state["trials"]
            return
    resume()
    assert dev.session.state["phase"] == "COLLECTED"
    assert len(dev.session.state["trials"]) == 1 and dev.actions == [Op.ACK]
    for ext in (".bin", ".csv", ".json"):
        assert (folder / recovered.name).with_suffix(ext).read_bytes() == recovered.with_suffix(ext).read_bytes()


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


def interrupted(tmp_path):
    dev = Device()
    dev.session = Session(tmp_path, BOARD, "trial", plan=PLAN)
    dev.session.start(dev.s, BASELINE, 1)
    trial = candidate(PLAN, BASELINE, {"kpL": .00152, "kpR": .00152})
    dev.session.apply(trial, "probe")
    dev.session = Session(tmp_path, BOARD, "trial", plan=PLAN)
    return dev, trial


def test_cancel_ambiguous_set_only_restores_known_config(tmp_path):
    dev, trial = interrupted(tmp_path)
    dev.settings_now = trial
    dev.drop_after = {Op.SET}
    with pytest.raises(ConnectionError):
        asyncio.run(dev.session.restore(dev))
    dev.session = Session(tmp_path, BOARD, "trial", plan=PLAN)
    asyncio.run(dev.session.restore(dev))
    assert dev.actions == [Op.SET] and dev.settings_now == BASELINE
    assert dev.session.state["phase"] == "RESTORED"


def test_cancel_unapplied_candidate_sends_nothing(tmp_path):
    dev, _ = interrupted(tmp_path)
    asyncio.run(dev.session.restore(dev))
    assert not dev.actions and dev.session.state["phase"] == "RESTORED"


@pytest.mark.parametrize("change", ["settings", "ack", "pending", "boot", "generation"])
def test_foreign_changes_prevent_resume_and_restore(tmp_path, change):
    dev, _ = interrupted(tmp_path)
    if change == "settings":
        dev.settings_now = BASELINE | {"kpL": .00148}
    else:
        dev.s = replace(dev.s, **{"ack": {"acknowledged": 123}, "pending": {"uid": 8},
                                  "boot": {"boot": b"new boot"},
                                  "generation": {"generation": 1}}[change])
    for action in (dev.session.sync, dev.session.restore):
        with pytest.raises(ValueError):
            asyncio.run(action(dev))
    assert not dev.actions


def test_changed_nonce_blocks_blind_candidate_retry(tmp_path):
    dev, _ = interrupted(tmp_path)
    dev.s = replace(dev.s, challenge=b"y"*16)
    with pytest.raises(ValueError, match="別の操作"):
        asyncio.run(dev.session.sync(dev))
    assert not dev.actions


def test_old_checkpoint_cannot_resume_unsafely(tmp_path):
    dev, _ = interrupted(tmp_path)
    state = dev.session.state
    del state["nonce"]
    state["schema"] = 1
    records.write_json(dev.session.path, dict(state=state, sha256=records.sha(records.encode(state))))
    with pytest.raises(ValueError, match="旧版"):
        Session(tmp_path, BOARD, "trial", plan=PLAN)


def test_presave_audit_detects_swapped_trials(tmp_path):
    class Swapped(Device):
        async def info(self):
            d = self.session.state
            if d["phase"] == "SAVE":
                d["trials"][0], d["trials"][2] = d["trials"][2], d["trials"][0]
            return await super().info()
    dev = Swapped()
    with pytest.raises(ValueError, match="試験条件"):
        run_session(tmp_path, dev)
    assert Op.SAVE not in dev.actions
