"""One persistent experiment per board/profile. There is no remote start command.

Run with python -m App.session. Only the tune command can apply a candidate.
"""
import argparse
import asyncio
from contextlib import contextmanager
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
import struct
from types import SimpleNamespace
import zlib

from .communication import records, wire
from .communication.records import encode, sha
from .communication.wire import PARAMS, PARAM_FORMAT, Flag, Op, pack_settings

TRACK = 3
MAX_CAP = struct.unpack("<f", struct.pack("<f", .30))[0]
TERMINAL = {"COLLECTED", "RESTORED", "SAVED", "HALTED"}


def require(ok, message):
    if not ok:
        raise ValueError(message)


def now():
    return datetime.now(timezone.utc).isoformat()


def config_hash(params):
    return sha(pack_settings(params))


def crc(params):
    return zlib.crc32(pack_settings(params))


def numeric(x):
    return type(x) in (int, float) and math.isfinite(x)


def validate_plan(plan, status, params):
    """Pin a commissioned baseline, test route and immutable, local safety bounds."""
    from .learning.optimize import search_space
    from .learning.quality import tolerances
    require(status.protocol == 2 and status.mode == status.selected == TRACK
            and status.ready and status.keyed and status.flags & Flag.MOUNTED
            and status.flags & Flag.ENABLED and not status.uid,
            "校正・鍵登録済みの Track READY が必要です。保留ログは先に collect してください")
    require(plan["firmware"] == status.firmware and plan["config_sha256"] == config_hash(params)
            and crc(params) == status.stored_crc, "保存済み基準設定または firmware 不一致")
    require(0 < params["cap"] <= MAX_CAP and params["mmL"] and params["mmR"],
            "出力上限または車輪校正が不正です")
    route = [plan[k] for k in ("target_mm", "target_deg", "duration_s")]
    require(all(map(numeric, route)) and struct.pack("<3f", *route) ==
            struct.pack("<3f", status.distance, status.angle, status.duration),
            "試験軌道が異なります")
    require(isinstance(plan["conditions"], dict) and plan["conditions"].get("calibration")
            and type(plan["save"]) is bool, "校正版・試験条件と保存方針を明示してください")
    tune = plan["tune"]
    require({"max_step", "budget", "bounds"} <= set(tune) <= {"max_step", "budget", "bounds", "method"},
            "試行上限・最大変更幅・探索範囲を明示してください")
    search_space(tune)
    for key, (lo, hi) in tune["bounds"].items():
        require(lo <= params[key] <= hi, f"{key} の承認済み探索範囲を確認してください")
    limits = plan["limits"]
    caps = tolerances(limits)
    require(set(limits) <= set(caps) | {"improvement"}
            and numeric(limits["improvement"]) and 0 < limits["improvement"] < 1,
            "採用条件を事前指定してください")


def candidate(plan, baseline, delta):
    """No geometry, tolerances or output limits can change during search."""
    tune = plan["tune"]
    bounds = tune["bounds"]
    require(set(delta) == set(bounds), "未承認の調整係数")
    for key, value in delta.items():
        lo, hi = bounds[key]
        require(numeric(value) and lo <= value <= hi
                and abs(value - baseline[key]) <= (hi-lo)*tune["max_step"] + 1e-12,
                f"{key} の変更幅が承認範囲外です")
    raw = pack_settings(baseline | delta)
    return dict(zip(PARAMS, PARAM_FORMAT.unpack(raw)))


@contextmanager
def owner(directory):
    """One writer per hardware ID, released by the OS even on process death."""
    directory.mkdir(parents=True, exist_ok=True)
    with (directory / ".owner").open("a+b") as f:
        f.seek(0)
        if os.name == "nt":
            import msvcrt
            msvcrt.locking(f.fileno(), msvcrt.LK_NBLCK, 1)
        else:
            import fcntl
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield


class Session:
    def __init__(self, root, board, profile, *, plan=None, runs=1, conditions=None):
        require(re.fullmatch("[0-9a-f]{16}", board), "board は16桁の16進数です")
        require(re.fullmatch("[A-Za-z0-9_-]{1,64}", profile), "profile 名が不正です")
        self.root = Path(root)
        self.folder = self.root / "Logs" / board / profile
        self.folder.mkdir(exist_ok=True, parents=True)
        self.path = self.folder / "checkpoint.json"
        self.models = self.root / "Models" / "local" / board / profile
        self.plan = plan
        self.profile = profile
        self.board = board
        contract = dict(board=board, profile=profile, plan=plan, runs=runs)
        if conditions is not None:
            require(plan is None and isinstance(conditions, dict) and conditions,
                    "collect の試験条件は空でない JSON オブジェクトで指定してください")
            contract["conditions"] = conditions
        self.state = dict(schema=2, contract=contract, phase="IDENTIFY", trials=[],
                          stage="search" if plan is not None else "collect", reports={})
        if self.path.exists():
            saved = json.loads(self.path.read_bytes())
            require(sha(encode(saved["state"])) == saved["sha256"], "中断情報が破損しています")
            self.state = saved["state"]
            require(self.state.get("schema") == 2 and
                    (self.state.get("phase") in TERMINAL or
                     {"nonce", "acknowledged", "initial_calibration"} <= self.state.keys()),
                    "旧版または不完全な中断情報です。機体を点検し新しい試験名を使用してください")
            require(self.state["contract"] == contract,
                    "別の試験条件または版です。同じ条件で再開してください")

    def checkpoint(self, phase, **changes):
        pending = dict(self.state, phase=phase, **changes)
        if phase in TERMINAL:
            pending.pop("nonce", None)
        records.write_json(self.path, dict(state=pending, sha256=sha(encode(pending))))
        self.state.clear()
        self.state.update(pending)
        if phase == "WAIT_LOCAL_START":
            print(f"{self.profile} {self.state['stage']} {self.state['role']} "
                  f"#{len(self.state['trials'])+1} 設定照合済み。安全確認後に物理ボタンで開始",
                  flush=True)

    def start(self, status, params, calibration):
        if self.plan is not None:
            validate_plan(self.plan, status, params)
            require(calibration, "起動時の校正が未完了です")
        self.checkpoint("WAIT_LOCAL_START", firmware=status.firmware, protocol=status.protocol,
                        boot=status.boot.hex(), generation=status.generation,
                        stored_crc=status.stored_crc, baseline=params, expected=params,
                        acknowledged=status.acknowledged, nonce=status.challenge.hex(),
                        route=[status.selected, status.distance, status.angle, status.duration],
                        role="baseline", started_at=now(), initial_calibration=calibration)

    def identity(self, status):
        require(status.board.hex() == self.board, "別機体です。通信を中止します")
        d = self.state
        if d["phase"] == "IDENTIFY":
            return
        require((status.protocol, status.firmware) == (d["protocol"], d["firmware"])
                and d["route"] == [status.selected, status.distance, status.angle, status.duration],
                "firmware または軌道が変更されました")
        if d["phase"] not in ("SAVE", "CHECK_SAVE"):
            require(status.boot.hex() == d["boot"], "電源再投入を検出。点検後、新規試験が必要です")
            require((status.generation, status.stored_crc) == (d["generation"], d["stored_crc"]),
                    "保存済み基準が外部で変更されました")

    def context(self):
        d = self.state
        ctx = dict(profile=self.profile + "-" + d["stage"], stage=d["stage"], role=d["role"],
                   trial_number=len(d["trials"])+1,
                   params=d["expected"], config_sha256=config_hash(d["expected"]),
                   received_at=d["received_at"], conditions=(self.plan or d["contract"]).get("conditions", {}),
                   diagnostics=d["diagnostics"], calibration_id=d["diagnostics"].get("calibration_version"),
                   trajectory_id=sha(encode(d["route"])), voltage=None, external_position_mm=None)
        if d["stage"] == "search":
            ctx["tune"] = self.plan["tune"] | dict(limits=self.plan["limits"])
        elif self.plan is not None:
            # Holdout runs must enforce the same limits without enabling new proposals.
            ctx["assessment_limits"] = self.plan["limits"]
        return ctx

    def apply(self, params, role, *, restore=False):
        d = self.state
        # All explorations use a local trust region. Never jump across it.
        if not restore:
            tune = self.plan["tune"]
            for key, (lo, hi) in tune["bounds"].items():
                limit = tune["max_step"]*(hi-lo)
                if abs(params[key]-d["expected"][key]) > limit + 1e-7*hi:
                    return self.rollback("候補間の変更幅が上限を超えました")
        self.checkpoint("SET", target=params, role=role, restore=restore)

    def rollback(self, reason):
        self.state["reason"] = reason
        self.apply(self.state["baseline"], "baseline", restore=True)

    async def restore(self, link):
        """Cancel a pending experiment without ever installing a trial candidate."""
        d = self.state
        require(self.plan is not None and d["phase"] not in TERMINAL | {"IDENTIFY", "CHECK_SAVE"},
                "復元可能な中断試験がありません")
        s = await link.info()
        self.identity(s)
        require(s.ready and not s.uid and s.boot.hex() == d["boot"]
                and s.generation == d["generation"] and s.stored_crc == crc(d["baseline"])
                and self.plan["config_sha256"] == config_hash(d["baseline"]),
                "保留ログ、電源、保存設定、または機体状態が変化しています")
        active = await link.settings()
        known = [d["expected"], d["baseline"]]
        if d["phase"] in ("SET", "READBACK"):
            known.append(d["target"])
        require(active in known, "別の設定が適用されています。復元中止")
        require(s.acknowledged == d["acknowledged"] or
                (d["phase"] in ("ACK", "EVALUATE") and s.acknowledged == d["uid"]),
                "別の走行を検出しました。復元中止")
        d.update(expected=active, acknowledged=s.acknowledged, nonce=s.challenge.hex())
        self.rollback("中断試験を取り消し、保存済み基準へ復元")
        await self.sync(link)

    def verify_pending(self):
        """Match the persisted recording to this exact trial before ACK or analysis."""
        d = self.state
        require(isinstance(d["base"], str) and Path(d["base"]).name == d["base"],
                "保存ログ名が不正です")
        base = self.folder / d["base"]
        meta = records.verify(base, d["metadata_hash"])
        require(meta["id"] == d["uid"] and meta["board"] == self.board
                and meta["firmware"] == d["firmware"] and meta["protocol"] == d["protocol"]
                and meta["config_sha256"] == config_hash(d["expected"])
                and meta["trajectory_id"] == sha(encode(d["route"])),
                "保存ログと試験条件が不一致です")
        if d["protocol"] == 2:
            require(meta["boot_id"] == d["boot"] and meta["device_crc32"] == d["log_crc"]
                    and meta["trial_number"] == len(d["trials"])+1,
                    "保存ログの起動・CRC・試行順が不一致です")
            copy = self.folder / "recovered" / base.name
            if any(copy.with_suffix(ext).exists() for ext in (".bin", ".csv", ".json")):
                try:
                    records.verify(copy, d["metadata_hash"])
                except (OSError, ValueError) as error:
                    raise ValueError("復旧コピーが不完全か通常受信と不一致です。原本を点検してください") from error
        return base, meta

    def evaluate(self):
        from .learning import process
        d = self.state
        base, meta = self.verify_pending()
        result = process(base, self.models)
        status = result.get("original_status", result["status"])
        metrics = result["metrics"]
        internal = metrics.get("internal", {})
        evidence = dict(stage=d["stage"], role=d["role"], run=meta["run_uuid"],
                        sha256=meta["sha256"], meta_sha256=d["metadata_hash"],
                        config_sha256=meta["config_sha256"], status=status, version=result["version"],
                        failure=result.get("failure"), internal=internal)
        analysis = self.folder / "analysis"
        analysis.mkdir(exist_ok=True)
        records.write_json(analysis / (base.name + ".json"), dict(
            schema=1, trial=evidence, diagnostics=meta["diagnostics"],
            metrics={k: v for k, v in metrics.items() if k != "internal"},
            proposal=result["proposal"]), immutable=True)
        d["trials"].append(evidence)
        print(f"{meta['id']:08x} {status} {result['message']}", flush=True)
        if meta["fault"] or meta["miss"] or result.get("failure") == "safety":
            self.checkpoint("HALTED", reason="機体異常。点検し電源再投入後に保存済み設定を確認")
        elif self.plan is None:
            finished = len(d["trials"]) >= d["contract"]["runs"]
            self.checkpoint("COLLECTED" if finished else "WAIT_LOCAL_START")
        elif meta["calibration_id"] != d["initial_calibration"]:
            self.rollback("途中で校正が変更されたため試験終了")
        elif (meta["anomalies"] or status == "rejected" or result.get("failure")
              or not internal.get("ok")):
            self.rollback("計測または制御性能の基準違反。点検後に再測定")
        elif d["stage"] == "search":
            self.search(result)
        else:
            self.compare()

    def search(self, result):
        d = self.state
        count = len(d["trials"])
        if count < 5:
            self.checkpoint("WAIT_LOCAL_START")
            return
        proposed = result["proposal"]
        if count < self.plan["tune"]["budget"] and proposed:
            self.apply(candidate(self.plan, d["baseline"], proposed), "probe")
            return
        best = result["metrics"].get("search", {}).get("best")
        if not best:
            return self.rollback("安全範囲内に有効な候補がありません")
        selected = candidate(self.plan, d["baseline"], best)
        if selected == d["baseline"] or not any(
                r["config_sha256"] == config_hash(selected) for r in d["trials"]):
            return self.rollback("基準を上回る実測候補がありません")
        d.update(stage="validation", selected=selected)
        self.apply(d["baseline"], "baseline")

    def compare(self):
        from .learning import compare
        d = self.state
        group = [r for r in d["trials"] if r["stage"] == d["stage"]]
        require(len({r["internal"]["run_id"] for r in d["trials"]}) == len(d["trials"]),
                "評価用の走行が重複しています")
        if len(group) < 10:
            which = "baseline" if len(group) % 2 == 0 else "selected"
            self.apply(d[which], which)
            return
        final = d["stage"] == "final"
        pairs = [[a["internal"], b["internal"]] for a, b in zip(group[::2], group[1::2])]
        report = compare(pairs, self.plan["limits"], final=final)
        d["reports"][d["stage"]] = report
        if not report["pass_gate"]:
            return self.rollback(report["reason"])
        if not final:
            d["stage"] = "final"
            self.apply(d["baseline"], "baseline")
        elif self.plan["save"]:
            self.checkpoint("SAVE")
        else:
            self.rollback("独立評価通過。保存は指定されていないため基準へ復元")

    async def sync(self, link):
        """Every write has a durable intent. Re-read after success or reconnect."""
        d = self.state
        while d["phase"] not in TERMINAL:
            s = await link.info()
            self.identity(s)
            current = await link.settings()
            phase = d["phase"]
            if phase == "IDENTIFY":
                diag = await link.diagnostics() if s.protocol == 2 else {}
                self.start(s, current, diag.get("calibration_version"))
                continue
            # A physical trial can finish while the PC is disconnected. Never
            # attribute another operator's completion to our pending write.
            if self.plan is not None and phase not in ("ACK", "EVALUATE") and not s.uid:
                if s.boot.hex() == d["boot"]:
                    require(s.acknowledged == d["acknowledged"], "別の走行が ACK されました")
            if phase in ("SAVE", "CHECK_SAVE"):
                require(not s.uid and current == d["selected"] and current == d["expected"],
                        "保存前の設定が一致しません")
                if s.generation == d["generation"]+1 and s.stored_crc == crc(current):
                    self.checkpoint("SAVED", saved_generation=s.generation)
                else:
                    require(phase == "SAVE" and s.generation == d["generation"] and s.stored_crc == d["stored_crc"]
                            and s.boot.hex() == d["boot"] and s.ready,
                            "保存結果が不明です。設定を確認してください")
                    if (await link.diagnostics())["calibration_version"] != d["initial_calibration"]:
                        self.rollback("保存前に校正が変更されました")
                        continue
                    require(s.flags & Flag.PROVED, "採用予定設定での正常走行が必要です")
                    require(s.challenge.hex() == d["nonce"], "保存前に別の操作を検出しました")
                    verify_trials(d, self.folder)
                    await link.signed(Op.SAVE, status=s)
                    self.checkpoint("CHECK_SAVE")
                continue
            if phase in ("SET", "READBACK"):
                require(not s.uid and s.ready, "設定中に状態が変化しました")
                if not d["restore"] and (await link.diagnostics())["calibration_version"] != d["initial_calibration"]:
                    require(current in (d["expected"], d["target"]), "想定外の設定変更です")
                    d["expected"] = current
                    self.rollback("設定前後に校正が変更されました")
                    continue
                if current == d["target"]:
                    self.checkpoint("RESTORED" if d["restore"] else "WAIT_LOCAL_START", expected=current,
                                    nonce=s.challenge.hex())
                else:
                    require(phase == "SET" and current == d["expected"], "設定読戻し不一致。点検してください")
                    require(d["restore"] or s.challenge.hex() == d["nonce"],
                            "設定送信前に別の操作を検出しました")
                    await link.signed(Op.SET, body=pack_settings(d["target"]), status=s)
                    self.checkpoint("READBACK")
                continue
            require(current == d["expected"], "想定外の設定変更です。点検してください")
            if phase == "WAIT_LOCAL_START":
                diag = await link.diagnostics() if s.protocol == 2 else {}
                if self.plan is not None and diag["calibration_version"] == d["initial_calibration"]:
                    require(s.challenge.hex() == d["nonce"], "待機中に別の操作を検出しました")
                if not s.uid:
                    require(s.ready, "開始できません。機体状態を確認してください")
                    if self.plan is not None and diag["calibration_version"] != d["initial_calibration"]:
                        self.rollback("開始前に校正が変更されました")
                        continue
                    await asyncio.sleep(.4)
                    continue
                self.checkpoint("RECEIVE", uid=s.uid, log_crc=s.log_crc, total=s.total,
                                received_at=now(), diagnostics=diag)
            elif phase == "RECEIVE":
                require(s.uid == d["uid"] and s.log_crc == d["log_crc"]
                        and s.total == d.get("total", s.total), "受信中にログが変化しました")
                base, meta = await records.receive(link, s, self.folder, context=self.context())
                self.checkpoint("ACK", base=base.name, metadata_hash=sha(encode(meta)))
            elif phase == "ACK":
                self.verify_pending()
                if s.uid:
                    require(s.uid == d["uid"] and s.log_crc == d["log_crc"]
                            and s.total == d.get("total", s.total), "ACK 対象が異なります")
                    await link.signed(Op.ACK, s.uid, status=s)
                else:
                    require(s.protocol == 1 or s.acknowledged == d["uid"], "ACK 結果が不明です")
                self.checkpoint("EVALUATE")
            elif phase == "EVALUATE":
                require(not s.uid and (s.protocol == 1 or s.acknowledged == d["uid"]),
                        "ACK 結果が不明または別の走行を検出しました")
                d.update(acknowledged=s.acknowledged, nonce=s.challenge.hex())
                self.evaluate()
            else:
                raise ValueError("中断状態が不明です")

    def recover(self):
        """Copy a complete local V2 recording without acknowledging or advancing the trial."""
        d = self.state
        require(d["phase"] in ("RECEIVE", "ACK", "EVALUATE") and d["protocol"] == 2,
                "復旧対象は受信中・ACK待ち・評価待ちの V2 ログです")
        selected, distance, angle, duration = d["route"]
        s = SimpleNamespace(protocol=2, board=bytes.fromhex(self.board), boot=bytes.fromhex(d["boot"]),
                            uid=d["uid"], firmware=d["firmware"], build=d["firmware"].encode("ascii"),
                            log_crc=d["log_crc"], selected=selected, distance=distance,
                            angle=angle, duration=duration)
        source = records.run_base(self.folder, s)
        binary = source.with_suffix(".bin")
        if binary.exists():
            blob = binary.read_bytes()
            s.total = d.get("total", len(blob))
        else:
            s.total = d.get("total", 0)
            require(32 <= s.total <= 448032, "受信予定サイズが不明です")
            with source.with_suffix(".part").open("rb") as file:
                blob = records.read_blocks(file, s)
                require(not file.read(1), "部分ファイルの余剰データまたは破損")
        require(32 <= s.total <= 448032 and len(blob) == s.total and zlib.crc32(blob) == s.log_crc,
                "未受信データまたは CRC 不一致。復旧できません")
        expected = None
        if d["phase"] != "RECEIVE":
            require(source.name == d["base"], "復旧対象の走行が異なります")
            expected = d["metadata_hash"]
        dest = self.folder / "recovered" / source.name
        dest.parent.mkdir(exist_ok=True)
        records.persist(dest, s, blob, self.context(), source=source, expected_hash=expected)
        return dest

    def finish(self):
        d = self.state
        if self.plan is not None:
            report = encode({k: v for k, v in d.items() if k != "nonce"})
            version = sha(report)[:20]
            dest = self.root / "artifacts" / "models" / version
            dest.mkdir(parents=True, exist_ok=True)
            records.atomic(dest / "evaluation.json", report, immutable=True)
            records.write_json(dest / "manifest.json", dict(
                version=version, evaluation_sha256=sha(report), status=d["phase"], board=self.board,
                firmware=d["firmware"], parent=config_hash(d["baseline"]),
                adopted=d["expected"] if d["phase"] == "SAVED" else None,
                command=f"python -m App.session tune --board {self.board} "
                        f"--profile {self.profile} --plan plan.json",
                plan=d["contract"]["plan"]), immutable=True)
        print(d["phase"], d.get("reason", ""), self.path)
        return 2 if d["phase"] == "HALTED" else 0


def verify_trials(d, logs):
    """Apply identical evidence checks before SAVE and during offline replay."""
    from .learning import compare
    from .learning.logs import read_rows
    from .learning.quality import internal, passes, tolerances

    board = d["contract"]["board"]
    plan = d["contract"]["plan"]
    trials = d["trials"]
    promoted = d["phase"] in ("SAVED", "SAVE")
    require(len({r["run"] for r in trials}) == len(trials), "走行重複")
    recomputed = 0
    if logs is not None:
        sources = {}
        for path in Path(logs).glob("run_*.json"):
            if path.name.endswith(".vision.json"):
                continue
            meta = json.loads(path.read_bytes())
            require(meta["run_uuid"] not in sources, "原本の走行 ID が重複しています")
            sources[meta["run_uuid"]] = path.with_suffix("")
        for ordinal, r in enumerate(trials, 1):
            require(r["run"] in sources, "対応する原本がありません")
            base = sources[r["run"]]
            meta = records.verify(base, r["meta_sha256"])
            if promoted:
                require(meta.get("trial_number") == ordinal and meta["calibration_id"] == d["initial_calibration"]
                        and meta["mode"] == TRACK and meta["schema"] == d["protocol"]
                        and meta["profile"] == d["contract"]["profile"] + "-" + r["stage"]
                        and meta["trajectory_id"] == sha(encode(d["route"]))
                        and [meta["mode"], meta["target_mm"], meta["target_deg"],
                             meta["duration_s"]] == d["route"],
                        "校正・軌道・試験条件が変更されています")
            require(meta["sha256"] == r["sha256"] and meta["board"] == board
                    and meta["firmware"] == d["firmware"] and meta["boot_id"] == d["boot"]
                    and meta["conditions"] == plan["conditions"] and meta["stage"] == r["stage"]
                    and meta["role"] == r["role"] and
                    config_hash(meta["params"]) == r["config_sha256"], "原本の条件が異なります")
            # A fault can have a valid archive but no usable Track measurements.
            if r["internal"]:
                actual = internal(meta, read_rows(base, meta))
                expected = r["internal"]
                require(actual.keys() == expected.keys() and all(
                    (numeric(expected[k]) and math.isclose(v, expected[k], rel_tol=1e-10, abs_tol=1e-12))
                    if numeric(v) else v == expected[k] for k, v in actual.items()),
                    "原本から走行指標を再現できません")
                recomputed += 1
    if promoted:
        search = trials[:-20]
        caps = tolerances(plan["limits"])
        gains = {name: d["selected"][name] for name in plan["tune"]["bounds"]}
        require(plan["save"] and plan["config_sha256"] == config_hash(d["baseline"])
                and d["expected"] == d["selected"] == candidate(plan, d["baseline"], gains),
                "保存対象の条件が一致しません")
        require(6 <= len(search) <= plan["tune"]["budget"] and
                [r["stage"] for r in trials] == ["search"]*len(search)+["validation"]*10+["final"]*10
                and all(r["role"] == "baseline" and r["config_sha256"] == config_hash(d["baseline"])
                        for r in search[:5])
                and all(r["role"] == "probe" for r in search[5:])
                and any(r["role"] == "probe" and r["config_sha256"] == config_hash(d["selected"])
                        for r in search[5:]), "探索試験の基準または候補が不一致です")
        require(len({r["internal"]["run_id"] for r in trials}) == len(trials)
                and all(not r["failure"] and passes(r["internal"], caps) for r in trials),
                "内部評価の重複または許容値違反です")
        for stage in ("validation", "final"):
            group = [r for r in trials if r["stage"] == stage]
            require([r["role"] for r in group] == ["baseline", "selected"]*5 and all(
                r["config_sha256"] == config_hash(d[r["role"]]) and not r["failure"] for r in group),
                "交互試験の条件不一致")
            pairs = [(a["internal"], b["internal"]) for a, b in zip(group[::2], group[1::2])]
            report = compare(pairs, plan["limits"], final=stage == "final")
            require(report["pass_gate"] and report == d["reports"][stage], "採否判定を再現できません")
    return recomputed


def verify_report(directory, board, logs=None):
    """Verify portable evidence offline. No BLE discovery, model fitting or writes."""
    directory = Path(directory)
    manifest = json.loads((directory / "manifest.json").read_bytes())
    raw = (directory / "evaluation.json").read_bytes()
    digest = sha(raw)
    require(digest == manifest["evaluation_sha256"] and digest[:20] == manifest["version"]
            and directory.name == manifest["version"], "評価ハッシュまたは版が不一致です")
    d = json.loads(raw)
    plan = d["contract"]["plan"]
    require(board == d["contract"]["board"] == manifest["board"] and
            manifest["firmware"] == d["firmware"] == plan["firmware"]
            and manifest["plan"] == plan and d["phase"] == manifest["status"] in TERMINAL
            and manifest["parent"] == config_hash(d["baseline"]) == plan["config_sha256"],
            "機体・設定・試験条件が一致しません")
    recomputed = verify_trials(d, logs)
    if d["phase"] == "SAVED":
        require(plan["save"] and manifest["adopted"] == d["expected"] == d["selected"] and
                d["saved_generation"] == d["generation"]+1, "採用情報不一致")
    else:
        require(manifest["adopted"] is None, "未採用設定が採用扱いです")
    return {"status": d["phase"], "version": manifest["version"], "board": board,
            "firmware": d["firmware"], "runs": len(d["trials"]), "raw_verified": logs is not None,
            "recomputed_runs": recomputed}


async def run(args):
    if args.action == "verify":
        print(encode(verify_report(args.directory, args.board, args.logs)).decode(), end="")
        return 0
    if args.action == "inspect":
        async with wire.connect(args.address) as link:
            s = await link.info()
            params = await link.settings()
            print(encode(dict(board=s.board.hex(), firmware=s.firmware, protocol=s.protocol,
                              boot_id=s.boot.hex(), flags=s.flags, pending=s.uid,
                              mode=wire.MODES[s.selected], config_sha256=config_hash(params),
                              target_mm=s.distance, target_deg=s.angle, duration_s=s.duration,
                              diagnostics=await link.diagnostics() if s.protocol == 2 else {},
                              params=params)).decode(), end="")
        return 0
    require(re.fullmatch("[0-9a-f]{16}", args.board), "board は16桁の16進数です")
    with owner(wire.ROOT / "Logs" / args.board):
        if args.action == "recover":
            require(re.fullmatch("[A-Za-z0-9_-]{1,64}", args.profile), "profile 名が不正です")
            path = wire.ROOT / "Logs" / args.board / args.profile / "checkpoint.json"
            contract = json.loads(path.read_bytes())["state"]["contract"]
            session = Session(wire.ROOT, args.board, args.profile, plan=contract["plan"],
                              runs=contract["runs"], conditions=contract.get("conditions"))
            print("ローカル復旧のみ。機体状態・ACK は未確認", session.recover())
            return 0
        planned = args.action in ("tune", "restore")
        plan = json.loads(args.plan.read_text("utf-8-sig")) if planned else None
        require(not planned or isinstance(plan, dict), "plan が必要です")
        source = getattr(args, "conditions", None)
        conditions = json.loads(source.read_text("utf-8-sig")) if source else None
        require(not source or conditions is not None, "試験条件が空です")
        session = Session(wire.ROOT, args.board, args.profile, plan=plan, runs=getattr(args, "runs", 1),
                          conditions=conditions)
        if args.action == "restore":
            require(session.state["phase"] not in TERMINAL - {"RESTORED"},
                    "終了した試験は復元対象外です")
        for retry in range(6):
            if session.state["phase"] in TERMINAL:
                break
            try:
                async with wire.connect(args.address) as link:
                    if args.action == "restore":
                        await session.restore(link)
                    else:
                        await session.sync(link)
            except (ConnectionError, TimeoutError) as exc:
                if retry == 5:
                    raise
                print(f"通信再開 {retry+1}/5 {exc}", flush=True)
                await asyncio.sleep(1)
        return session.finish()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest="action", required=True)
    recovery = actions.add_parser("recover", help="完全受信済みの原本をオフライン復旧")
    recovery.add_argument("--board", required=True, type=str.lower)
    recovery.add_argument("--profile", required=True)
    verify = actions.add_parser("verify", help="共有評価をオフラインで再検証")
    verify.add_argument("directory", type=Path)
    verify.add_argument("--board", required=True, type=str.lower)
    verify.add_argument("--logs", type=Path, help="対応する走行原本フォルダ")
    for action in ("inspect", "collect", "tune", "restore"):
        cmd = actions.add_parser(action)
        cmd.add_argument("--address", default="")
        if action != "inspect":
            cmd.add_argument("--board", required=True, type=str.lower)
            cmd.add_argument("--profile", required=True)
        if action in ("tune", "restore"):
            cmd.add_argument("--plan", type=Path, required=True)
        elif action == "collect":
            cmd.add_argument("--runs", type=int, default=1, choices=range(1, 301), metavar="N")
            cmd.add_argument("--conditions", type=Path, help="路面・負荷・電池などの試験条件 JSON")
    try:
        return asyncio.run(run(parser.parse_args()))
    except (OSError, ValueError, TypeError, KeyError, KeyboardInterrupt) as exc:
        parser.exit(2, f"中断 {exc}。一時設定の可能性があるため再走行せず確認してください。\n")


if __name__ == "__main__":
    raise SystemExit(main())
