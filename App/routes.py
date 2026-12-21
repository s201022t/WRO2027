"""Compare completed collect profiles offline, including stopped trials."""
import argparse
from collections import Counter, defaultdict
import json
import os
from pathlib import Path

if __name__ == "__main__":
    os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import numpy as np

from .communication import records
from .learning.logs import read_rows
from .learning.quality import breakdown
from .session import config_hash, require


def distribution(values):
    if not values:
        return None
    return dict(n=len(values), median=float(np.median(values)), p95=float(np.percentile(values, 95)),
                maximum=float(max(values)), std=float(np.std(values)))


def summarize(runs):
    valid = [r["timing"] for r in runs if r["failure"] is None]
    failures = Counter(r["failure"] for r in runs if r["failure"] is not None)
    # Preserve repeated IDs and never line up two different observed sequences by index.
    sequences = defaultdict(list)
    for timing in valid:
        key = tuple((s["id"], s["motion_type"]) for s in timing["segments"])
        sequences[key].append(timing)
    paths = []
    for path, times in sequences.items():
        segments = []
        for i, (segment, motion) in enumerate(path):
            spans = [t["segments"][i] for t in times]
            phases = sorted(set().union(*(s["phase_s"] for s in spans)))
            segments.append(dict(id=segment, motion_type=motion,
                seconds=distribution([s["seconds"] for s in spans]),
                phase_s={k: distribution([s["phase_s"].get(k, 0.) for s in spans]) for k in phases},
                saturated_s=distribution([s["saturated_s"] for s in spans]),
                wait_to_next_s=distribution([t["joins"][i]["between_s"] for t in times])
                if i+1 < len(path) else None))
        paths.append(dict(n=len(times), segments=segments))
    return dict(trials=len(runs), failures=dict(failures), failure_rate=sum(failures.values())/len(runs),
                observed_total_s=distribution([t["total_s"] for t in valid]),
                unobserved_ends=sum(not t["end_observed"] for t in valid), sequences=paths,
                sources=[{k: v for k, v in r.items() if k != "timing"} for r in runs])


def compare(folders):
    groups = defaultdict(list)
    seen = set()
    recordings = set()
    common = None
    for folder in map(Path, folders):
        checkpoint = json.loads((folder / "checkpoint.json").read_bytes())
        state = checkpoint["state"]
        contract = state["contract"]
        require(records.sha(records.encode(state)) == checkpoint["sha256"], "checkpoint 破損")
        require(state["stage"] == "collect" and contract["plan"] is None and state["trials"]
                and (state["phase"] == "HALTED" or state["phase"] == "COLLECTED"
                     and len(state["trials"]) == contract["runs"]), "未完了または collect 以外の試験です")
        conditions = contract.get("conditions") or {}
        require(conditions.get("route") and conditions.get("calibration"),
                "conditions に route と calibration が必要です")
        files = {}
        for path in folder.glob("run_*.json"):
            if path.name.endswith(".vision.json"):
                continue
            uid = json.loads(path.read_bytes())["run_uuid"]
            require(uid not in files, "走行 ID 重複")
            files[uid] = path.with_suffix("")
        require(len(files) == len(state["trials"]), "原本と試験数が不一致です")
        for trial in state["trials"]:
            uid = trial["run"]
            require(uid in files and uid not in seen, "原本がないか走行 ID が重複しています")
            seen.add(uid)
            base = files[uid]
            meta = records.verify(base, trial["meta_sha256"])
            require(meta["sha256"] not in recordings, "同一原本の重複です")
            recordings.add(meta["sha256"])
            route = [meta[k] for k in ("mode", "target_mm", "target_deg", "duration_s")]
            require(meta["board"] == contract["board"] and meta["boot_id"] == state["boot"]
                    and route == state["route"] and meta["trajectory_id"] == records.sha(records.encode(route))
                    and meta["firmware"] == state["firmware"] and meta["conditions"] == conditions
                    and meta["mode"] in (3, 5) and meta["schema"] == 2
                    and meta["sha256"] == trial["sha256"] and meta["stage"] == "collect"
                    and meta["params"] == state["baseline"] and meta["config_sha256"] ==
                    trial["config_sha256"] == config_hash(meta["params"]), "走行条件が不一致です")
            context = dict(board=meta["board"], conditions=conditions, mode=meta["mode"],
                           stride=meta["stride"], trajectory=meta["trajectory_id"],
                           geometry=[meta["params"][k] for k in ("mmL", "mmR", "track")])
            if common is None:
                common = context
            require(context == common, "機体・路線・校正・計測条件が混在しています")
            failure = trial["failure"]
            if meta["fault"] or meta["miss"]:
                failure = "safety"
            elif meta["anomalies"] or trial["status"] == "rejected":
                failure = failure or "data"
            timing = None if failure else breakdown(read_rows(base, meta))
            groups[meta["firmware"], meta["config_sha256"]].append(
                dict(run=uid, sha256=meta["sha256"], failure=failure, fault=meta["fault"], timing=timing))
    require(groups, "走行記録がありません")
    return dict(context=common, groups=[dict(firmware=fw, config_sha256=cfg, **summarize(runs))
                                        for (fw, cfg), runs in groups.items()])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders", nargs="+", type=Path)
    args = parser.parse_args()
    try:
        print(records.encode(compare(args.folders)).decode(), end="")
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as error:
        parser.exit(2, f"比較中止 {error}\n")


if __name__ == "__main__":
    main()
