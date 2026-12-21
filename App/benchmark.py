"""Compare two offline Passive 120 s captures against their Robot build images."""
import argparse
import json
from pathlib import Path
import re
import uuid

import numpy as np

from .communication import records, wire
from .learning.logs import read_rows
from .session import config_hash, require


BUILD = wire.ROOT / "Robot" / ".pio" / "build"


def build_info(image):
    # Build provenance for accidental mix-ups, not an authenticity check.
    data = Path(image).read_bytes()
    match = re.search(rb"WRO2350:([0-9a-f]{16})\x00(single|dual):([0-9a-f]{16})\x00", data)
    require(4096 <= len(data) <= 900*1024 and data.count(b"WRO2350:") == 1 and match,
            "Robot のビルド ID・コア構成・ソース ID が不正または未収録です")
    build, mode, source = (v.decode("ascii") for v in match.groups())
    return build, mode, source, records.sha(data)


def capture(path, build):
    """Verify the immutable run against the collect checkpoint before computing metrics."""
    path = Path(path)
    require(re.fullmatch(r"run_[0-9a-f]{16}_[0-9a-f]{16}_[0-9a-f]{8}\.json", path.name),
            "collect の run_*.json を指定してください")
    saved = json.loads((path.parent / "checkpoint.json").read_bytes())
    state = saved["state"]
    require(records.sha(records.encode(state)) == saved["sha256"], "checkpoint の破損")
    contract = state["contract"]
    run = str(uuid.uuid5(uuid.NAMESPACE_URL, path.stem))
    trials = [r for r in state["trials"] if r["run"] == run]
    require(state["schema"] in (1, 2) and state["stage"] == "collect" and contract["plan"] is None
            and len(trials) == 1, "collect の走行記録が一意に見つかりません")
    trial = trials[0]
    base = path.with_suffix("")
    meta = records.verify(base, trial["meta_sha256"])
    require(meta["firmware"] == state["firmware"] == build, "指定バイナリのビルド ID と不一致")
    require(meta["board"] == contract["board"] and meta["boot_id"] == state["boot"]
            and path.stem == f"run_{meta['board']}_{meta['boot_id']}_{meta['id']:08x}"
            and trial["sha256"] == meta["sha256"] and meta["run_uuid"] == run
            and trial["stage"] == meta["stage"] == "collect"
            and meta["profile"] == contract["profile"] + "-collect"
            and meta["config_sha256"] == trial["config_sha256"] == config_hash(state["baseline"])
            and meta["params"] == state["baseline"], "機体・設定・走行 ID 不一致")
    conditions = meta["conditions"]
    require(isinstance(conditions, dict) and conditions and
            records.encode(conditions) == records.encode(contract.get("conditions")),
            "collect で同じ空でない --conditions を記録してください")
    route = [meta[k] for k in ("mode", "target_mm", "target_deg", "duration_s")]
    require(meta["mode"] == 0 and "session" not in meta and route == state["route"]
            and meta["trajectory_id"] == records.sha(records.encode(route))
            and meta["protocol"] == meta["schema"] == state["protocol"] == 2
            and meta["stride"] == 20 and meta["count"] == 6000
            and meta["units"] == records.UNITS and type(meta["device_crc32"]) is int,
            "V2 Passive の t 記録（6000行、stride 20）が必要です")
    diag = meta["diagnostics"]
    require(isinstance(diag, dict) and diag.get("stage") == 3 and diag.get("fault") == 0
            and meta["calibration_id"] == diag["calibration_version"] > 0, "READY・校正情報が不正です")
    require(not meta["fault"] and not meta["miss"] and not diag.get("log_drops"),
            f"試験不合格 fault={meta['fault']} miss={meta['miss']} drops={diag.get('log_drops')}")
    data = read_rows(base, meta)
    # Per-row execution time ends BEFORE enqueue, and only one in 20 ticks is
    # retained. The header and diagnostics are from the all-tick timer.
    require(not any(np.any(data[k]) for k in (
        "target_l", "target_r", "duty_l_1000", "duty_r_1000", "measured_l", "measured_r",
        "segment_id", "motion_type", "phase_flags", "transition_flags")),
        "Passive に駆動・停止操作の記録があります")
    require(np.array_equal(data["us"], np.arange(6000)*20000 + data["late_us"])
            and data["exec_us"].max() <= meta["max_exec_us"]
            and data["late_us"].max() <= meta["max_late_us"], "時刻または機体集計値に矛盾があります")
    p999 = diag.get("p999_us")
    drops = diag.get("log_drops")
    require((p999 is None or type(p999) is int and 0 < p999 <= min(1001, meta["max_exec_us"]))
            and (drops is None or type(drops) is int), "診断値が範囲外です")
    known = p999 is not None and drops is not None
    failed = meta["max_exec_us"] >= 1000 or (p999 is not None and p999 > 500)
    return dict(board=meta["board"], firmware=build, config_sha256=meta["config_sha256"],
                conditions=conditions, trajectory_id=meta["trajectory_id"], boot_id=meta["boot_id"],
                run_uuid=run, sha256=meta["sha256"], metadata_sha256=trial["meta_sha256"],
                all_ticks=dict(max_exec_us=meta["max_exec_us"], max_late_us=meta["max_late_us"],
                               p999_us=p999, misses=meta["miss"], log_drops=drops),
                sampled=dict(rows=len(data), stride=20, span_us=int(data["us"][-1]-data["us"][0]),
                             stale_rows=int(np.count_nonzero(data["stale_ticks"]))),
                missing=[key for key in ("p999_us", "log_drops") if diag.get(key) is None],
                meets_targets=False if failed else True if known else None)


def compare(single, dual, single_image, dual_image):
    sa, mode_a, source_a, sha = build_info(single_image)
    db, mode_b, source_b, shb = build_info(dual_image)
    require(sa != db, "同一ビルド同士は比較できません")
    require((mode_a, mode_b) == ("single", "dual"), "ビルドのコア構成が指定と不一致")
    require(source_a == source_b, "Robot ソース ID が不一致")
    a, b = capture(single, sa), capture(dual, db)
    a["image_sha256"], b["image_sha256"] = sha, shb
    require(a["boot_id"] != b["boot_id"] and a["run_uuid"] != b["run_uuid"]
            and all(records.encode(a[k]) == records.encode(b[k])
                    for k in ("board", "config_sha256", "conditions", "trajectory_id")),
            "機体・設定・条件・再起動を照合できません")
    delta = {k: None if v is None or a["all_ticks"][k] is None else v-a["all_ticks"][k]
             for k, v in b["all_ticks"].items()}
    return dict(scope="Passive t", source_id=source_a, nominal_ticks=120000, nominal_period_us=1000,
                targets=dict(max_exec_us_exclusive=1000, p999_us_inclusive=500, misses=0, log_drops=0),
                unavailable=["actual_duration_us", "all_tick_period_jitter_us", "speed_estimator_delay_us"],
                single=a, dual=b, dual_minus_single=delta)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--single", type=Path, required=True, help="single の collect/run_*.json")
    parser.add_argument("--dual", type=Path, required=True, help="motion2350 の collect/run_*.json")
    parser.add_argument("--single-image", type=Path, default=BUILD / "single" / "firmware.bin")
    parser.add_argument("--dual-image", type=Path, default=BUILD / "motion2350" / "firmware.bin")
    args = parser.parse_args(argv)
    try:
        report = compare(args.single, args.dual, args.single_image, args.dual_image)
        print(records.encode(report).decode(), end="")
    except (OSError, KeyError, TypeError, ValueError, OverflowError) as exc:
        parser.exit(2, f"比較中止 {exc}\n")
    return 0 if all(report[side]["meets_targets"] for side in ("single", "dual")) else 1


if __name__ == "__main__":
    raise SystemExit(main())
