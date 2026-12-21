"""Evaluate frozen physical AutoFF coefficients on complete independent sessions.

Each directory is one archived AutoFF session. No fitting, residual prediction,
device access, model selection or history writes. Duty errors are predicted minus
recorded duty, not measurements of positioning accuracy or closed-loop quality.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import re

from ..communication import records
from . import load_model
from .logs import canonical, digest, number, read_meta, read_rows, run_key, stats
from .sysid import amplitude, samples

SIDES = ("left", "right")
HASHES = ("meta_sha256", "csv_sha256", "sha256")


def _check(ok, message):
    if not ok:
        raise ValueError(message)


def _register(seen, row):
    for key in ("run_key", *HASHES):
        value = row.get(key)
        if key != "run_key":
            _check(isinstance(value, str) and re.fullmatch("[0-9a-f]{64}", value),
                   f"原本参照 {key} がありません")
        _check(value and value not in seen[key], f"学習・選択・評価間で {key} が重複しています")
        seen[key].add(value)


def _session(seen, obj):
    session, boot = obj["session"], obj.get("boot_id")
    _check(type(session) is int and 0 <= session < 2**23, "AutoFF セッション番号が不正です")
    _check(session not in seen["session"] and (not boot or boot not in seen["boot_id"]),
           "学習・選択・評価セッションの重複です")
    seen["session"].add(session)
    seen["boot_id"].add(boot)


def _source(model, seen):
    context = model["context"]
    _check(context["kind"] == "AutoFF" and context.get("board") and context.get("firmware")
           and context["fixed"] == model["params"], "機体識別付きの AutoFF モデルが必要です")
    _session(seen, context)
    ids = model["train"] + model["holdout"]
    _check(len(model["train"]) == len(model["holdout"]) == 4 and len(set(ids)) == 8
           and sorted(ids) == sorted(model["sources"]) and len(model["data"]) == 8,
           "学習・選択元の 8 本を特定できません")
    for row in model["data"]:
        _register(seen, row)
    _check({run_key(dict(context, id=i)) for i in ids} == seen["run_key"],
           "モデルの元走行と原本一覧が一致しません")
    return {side: [number(model["fit"][side][k], k) for k in ("ks", "kv", "ka")]
            for side in SIDES}


def _read(base, src, seen):
    meta = read_meta(base)
    _check(meta["mode"] in (1, 2) and type(meta.get("index")) is int
           and 0 <= meta["index"] < 8, "AutoFF の種別または試行番号が不正です")
    for key in ("board", "firmware", "calibration_id", "schema"):
        _check(meta.get(key) == src.get(key), f"{key} がモデルと一致しません")
    for key in ("mmL", "mmR", "track"):
        _check(number(meta["params"][key], key) == number(src["fixed"][key], key),
               f"機体の {key} がモデルと一致しません")
    conditions = meta.get("conditions") or {}
    _check(conditions.get("calibration") == (src.get("conditions") or {}).get("calibration"),
           "校正条件がモデルと一致しません")
    if meta.get("schema") == 2:
        _check(meta.get("boot_id") and meta.get("calibration_id") and meta.get("config_sha256")
               and meta.get("device_crc32") is not None, "V2 ログの機体・校正・設定・CRC 情報不足")
        _check(meta.get("diagnostics", {}).get("calibration_version", meta["calibration_id"])
               == meta["calibration_id"], "校正版と診断記録が一致しません")
    # read_rows cross-checks the header, session, trial index, raw and CSV
    # contents against one another using the same decoder as acquisition.
    data = read_rows(base, meta)
    provenance = dict(run_key=run_key(meta), meta_sha256=digest(canonical(meta)),
                      csv_sha256=meta.get("csv_sha256"), sha256=meta.get("sha256"))
    _register(seen, provenance)
    return meta, data, provenance


def _summarize(runs):
    # Equal weight per run, even for unequal excitation lengths.
    def summary(items):
        return {side: stats([r[side]["rmse"] for r in items]) for side in SIDES}
    coverage = {}
    for side in SIDES:
        groups = [r[side]["coverage"] for r in runs]
        if any(g is None for g in groups):
            coverage[side] = None
            continue
        coverage[side] = {}
        for name in ("inside", "outside"):
            rows = [g[name] for g in groups if g[name]["samples"]]
            rmses = [row["errors"]["rmse"] for row in rows]
            coverage[side][name] = dict(trials=len(rows), samples=sum(row["samples"] for row in rows),
                                        run_rmse=stats(rmses) if rmses else None)
    return dict(trials=len(runs), run_rmse=summary(runs), coverage=coverage,
                by_direction={d: summary([r for r in runs if r["direction"] == d])
                              for d in ("forward", "reverse")})


def _coverage(bounds, direction, features, errors):
    if bounds is None:
        return None
    inside = features[:, 0] == (1 if direction == "forward" else -1)
    for key, column in zip(("mm_s", "mm_s2"), features[:, 1:].T):
        low, high = bounds[direction][key]
        low, high = number(low, key), number(high, key)
        _check(low <= high, "学習範囲の上下限が逆です")
        inside &= (low <= column) & (column <= high)

    def subset(mask):
        return dict(samples=int(mask.sum()), errors=stats(errors[mask]) if mask.any() else None)
    return dict(inside=subset(inside), outside=subset(~inside))


def _evaluate_session(folder, src, coef, bounds, seen):
    files = [p for p in Path(folder).glob("*.csv") if not p.name.endswith(".vision.csv")]
    _check(len(files) == 8, f"{folder} に AutoFF の 8 本が必要です")
    loaded = [_read(p.with_suffix(""), src, seen) for p in files]
    loaded.sort(key=lambda x: x[0]["index"])
    _check([m["index"] for m, _, _ in loaded] == list(range(8)), "試行番号の重複・欠落です")
    first = loaded[0][0]
    _session(seen, first)
    keys = ("boot_id", "session", "conditions", "profile", "duration_s", "params", "trajectory_id")
    runs = []
    for meta, data, provenance in loaded:
        _check(all(meta.get(k) == first.get(k) for k in keys), "評価セッション内で試験条件が変化しました")
        i = meta["index"]
        run = dict(provenance, id=meta["id"], index=i,
                   direction="reverse" if i % 2 else "forward",
                   excitation="ramp" if meta["mode"] == 1 else "step",
                   received_at=meta.get("received_at"), voltage=meta.get("voltage"))
        for side in SIDES:
            X, duty = samples(data, meta, side)
            errors = X @ coef[side] - duty
            peak = amplitude(data, side)
            if i >= 4:
                _check(abs(peak - .9*runs[i-4][side]["amplitude"]) <= .004,
                       "AutoFF 低振幅試験が 90% と一致しません")
            run[side] = dict(stats(errors), samples=len(duty), amplitude=peak,
                             coverage=_coverage(bounds[side], run["direction"], X, errors),
                             min_mm_s=float(X[:, 1].min()), max_mm_s=float(X[:, 1].max()))
        runs.append(run)
    return dict(profile=first["profile"], session=first["session"], boot_id=first.get("boot_id"),
                conditions=first.get("conditions"), config_sha256=first.get("config_sha256"),
                runs=runs, summary=_summarize(runs))


def evaluate(models, version, folders):
    """Score a fixed snapshot without reusing its training or selection sessions."""
    seen = {key: set() for key in ("session", "boot_id", "run_key", *HASHES)}
    model = load_model(Path(models), version)
    coef = _source(model, seen)
    src = model["context"]
    bounds = {side: model["fit"][side].get("training_bounds") for side in SIDES}
    sessions = [_evaluate_session(folder, src, coef, bounds, seen) for folder in folders]
    _check(sessions, "独立セッションが必要です")
    groups = {}
    for session in sessions:
        groups.setdefault(canonical(session["conditions"]), []).extend(session["runs"])
    return dict(schema=1, scope="offline_physical_duty_prediction", deployment_approved=False,
                version=version, model_sha256=digest(canonical(model)), source=src,
                source_data=model["data"], train_ids=model["train"], selection_ids=model["holdout"],
                coefficient_order=["ks", "kv", "ka"], coefficients=coef, window_ms=31,
                training_bounds=bounds,
                error="predicted minus recorded duty fraction", sessions=sessions,
                groups=[dict(conditions=json.loads(k), **_summarize(v)) for k, v in groups.items()])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--models", type=Path, required=True)
    parser.add_argument("--version", required=True)
    parser.add_argument("--output", type=Path, help="検証結果 JSON。省略時は標準出力")
    parser.add_argument("folders", nargs="+", type=Path)
    args = parser.parse_args(argv)
    try:
        report = evaluate(args.models, args.version, args.folders)
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            records.write_json(args.output, report, immutable=True)
        else:
            print(records.encode(report).decode(), end="")
    except (OSError, ValueError, TypeError, KeyError, AttributeError, ArithmeticError) as error:
        parser.exit(2, f"独立評価を中止しました。{error}\n")


if __name__ == "__main__":
    main()
