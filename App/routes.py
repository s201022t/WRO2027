"""Compare completed collect profiles offline, including stopped trials."""
import argparse
from collections import Counter, defaultdict
import json
import math
import os
from pathlib import Path

if __name__ == "__main__":
    os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import numpy as np

from .communication import records
from .learning.logs import read_rows
from .learning.quality import breakdown, success_lower95
from .session import config_hash, require


def distribution(values):
    if not values:
        return None
    return dict(n=len(values), median=float(np.median(values)), p95=float(np.percentile(values, 95)),
                maximum=float(max(values)), std=float(np.std(values)))


def timing_summary(valid):
    """Compare like-for-like pairs without imputing absent clocks or missing tails."""
    paired = [r for r in valid if r.get("external_s") is not None]
    observed = [r["timing"]["total_s"] for r in paired]
    external = [r["external_s"] for r in paired]
    differences = [x-y for x, y in zip(external, observed)]
    return dict(external_pairs=len(paired), missing_external=len(valid)-len(paired),
                external_coverage=len(paired)/len(valid) if valid else None,
                paired_observed_s=distribution(observed), external_s=distribution(external),
                external_minus_observed_s=distribution(differences),
                absolute_difference_s=distribution([abs(x) for x in differences]),
                observed_total_s=distribution([r["timing"]["total_s"] for r in valid]))


def competition_summary(runs):
    passed = [r for r in runs if r["failure"] is None and r.get("success") is True]
    failed = sum(r["failure"] is not None or r.get("success") is False for r in runs)
    n = len(runs)
    unknown = n - len(passed) - failed
    return dict(successes=len(passed), failures=failed, unknown=unknown,
                success_rate=None if unknown else len(passed)/n,
                success_lower95=None if unknown else success_lower95(len(passed), n),
                successful_timing=timing_summary(passed))


def stop_summary(spans):
    """Weight each run once, using its worst observed window per metric."""
    result = {}
    for phase in ("braking", "settling", "holding"):
        groups = [[w for w in s.get("stop_windows", []) if w["phase"] == phase] for s in spans]
        present = [g for g in groups if g]
        if not present:
            continue
        summary = dict(runs=len(present), windows=sum(map(len, present)),
                       single_samples=sum(w["samples"] == 1 for g in present for w in g))
        for side in ("left", "right"):
            metrics = {}
            for key in ("peak_abs_mm_s", "peak_excursion_mm", "delta_mm"):
                maxima = []
                for group in present:
                    values = [abs(w[side][key]) for w in group if w[side][key] is not None]
                    if values:
                        maxima.append(max(values))
                metrics["abs_delta_mm" if key == "delta_mm" else key] = distribution(maxima)
            summary[side] = metrics
        result[phase] = summary
    return result


def summarize(runs):
    valid = [r for r in runs if r["failure"] is None]
    failures = Counter(r["failure"] for r in runs if r["failure"] is not None)
    # Preserve repeated IDs and never line up two different observed sequences by index.
    sequences = defaultdict(list)
    for run in valid:
        timing = run["timing"]
        key = tuple((s["id"], s["motion_type"]) for s in timing["segments"])
        sequences[key].append(timing)
    paths = []
    for path, times in sequences.items():
        segments = []
        for i, (segment, motion) in enumerate(path):
            spans = [t["segments"][i] for t in times]
            phases = sorted(set().union(*(s["phase_s"] for s in spans)))
            yaw = [s["yaw"] for s in spans if "yaw" in s]
            yaw_stats = {key: distribution([r[key] for r in yaw if r[key] is not None])
                         for key in ("fresh_samples", "stale_samples", "peak_abs_dps",
                                     "reversals", "acceleration_rms_dps2")}
            # Preserve the direction of clockwise-positive angle changes.
            deltas = [r["delta_deg"] for r in yaw if r["delta_deg"] is not None]
            yaw_stats.update(delta_deg=distribution(deltas),
                             abs_delta_deg=distribution([abs(v) for v in deltas]),
                             insufficient=len(spans)-len(deltas))
            segments.append(dict(id=segment, motion_type=motion,
                yaw=yaw_stats,
                stops=stop_summary(spans),
                seconds=distribution([s["seconds"] for s in spans]),
                phase_s={k: distribution([s["phase_s"].get(k, 0.) for s in spans]) for k in phases},
                saturated_s=distribution([s["saturated_s"] for s in spans]),
                wait_to_next_s=distribution([t["joins"][i]["between_s"] for t in times])
                if i+1 < len(path) else None))
        paths.append(dict(n=len(times), segments=segments))
    by_end = {}
    for name, observed in (("observed", True), ("unobserved", False)):
        subset = [r for r in valid if r["timing"]["end_observed"] == observed]
        by_end[name] = dict(n=len(subset), **timing_summary(subset))
    return dict(trials=len(runs), failures=dict(failures), failure_rate=sum(failures.values())/len(runs),
                **timing_summary(valid), by_end=by_end, competition=competition_summary(runs),
                unobserved_ends=by_end["unobserved"]["n"], sequences=paths,
                sources=[{k: v for k, v in r.items() if k != "timing"} for r in runs])


def compare(folders, timing=None, outcomes=None):
    results = {}
    if outcomes is not None:
        require(isinstance(outcomes, list) and outcomes, "競技結果は空でない配列で指定してください")
        for entry in outcomes:
            require(isinstance(entry, dict) and type(entry.get("success")) is bool,
                    "競技結果の success は真偽値で指定してください")
            require(entry["run"] not in results, "競技結果の走行 ID 重複")
            results[entry["run"]] = entry
    measurements = {}
    if timing is not None:
        require(isinstance(timing, list) and timing, "外部計時は空でない配列で指定してください")
        for entry in timing:
            seconds = entry["seconds"]
            require(type(seconds) in (int, float) and math.isfinite(seconds) and seconds > 0,
                    "外部計時の秒数が不正です")
            require(entry["run"] not in measurements, "外部計時の走行 ID 重複")
            measurements[entry["run"]] = entry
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
        for ordinal, trial in enumerate(state["trials"], 1):
            uid = trial["run"]
            require(uid in files and uid not in seen, "原本がないか走行 ID が重複しています")
            seen.add(uid)
            base = files[uid]
            meta = records.verify(base, trial["meta_sha256"])
            require(meta["profile"] == contract["profile"] + "-collect"
                    and (state["schema"] == 1 or meta.get("trial_number") == ordinal)
                    and meta["calibration_id"] == meta["diagnostics"]["calibration_version"]
                    == state["initial_calibration"], "試行順または校正が一致しません")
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
            observed = None if failure else breakdown(read_rows(base, meta), params=meta["params"])
            measurement = measurements.pop(uid, None)
            if measurement is not None:
                require(measurement["sha256"] == meta["sha256"], "外部計時と原本が不一致です")
            external = measurement["seconds"] if measurement is not None else None
            outcome = results.pop(uid, None)
            if outcome is not None:
                require(outcome["sha256"] == meta["sha256"], "競技結果と原本が不一致です")
                require(not outcome["success"] or failure is None, "異常試行は成功にできません")
            groups[meta["firmware"], meta["config_sha256"]].append(
                dict(run=uid, sha256=meta["sha256"], failure=failure, fault=meta["fault"],
                     success=outcome["success"] if outcome else None,
                     external_minus_observed_s=external-observed["total_s"]
                     if observed and external is not None else None,
                     timing=observed, external_s=external,
                     observed_s=observed["total_s"] if observed else None,
                     end_observed=observed["end_observed"] if observed else None))
    require(not measurements, "対象外の走行の外部計時があります")
    require(not results, "対象外の走行の競技結果があります")
    require(groups, "走行記録がありません")
    return dict(context=common, groups=[dict(firmware=fw, config_sha256=cfg, **summarize(runs))
                                        for (fw, cfg), runs in groups.items()])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders", nargs="+", type=Path)
    parser.add_argument("--timing", type=Path, help="同じ動作を外部計時した JSON 配列")
    parser.add_argument("--outcomes", type=Path, help="走行別の競技成否を記録した JSON 配列")
    args = parser.parse_args()
    try:
        timing = json.loads(args.timing.read_text("utf-8-sig")) if args.timing else None
        require(not args.timing or timing is not None, "外部計時が空です")
        outcomes = json.loads(args.outcomes.read_text("utf-8-sig")) if args.outcomes else None
        require(not args.outcomes or outcomes is not None, "競技結果が空です")
        print(records.encode(compare(args.folders, timing, outcomes)).decode(), end="")
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as error:
        parser.exit(2, f"比較中止 {error}\n")


if __name__ == "__main__":
    main()
