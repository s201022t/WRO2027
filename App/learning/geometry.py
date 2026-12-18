"""Fit signed travel per count and effective track against an external camera."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from .logs import digest, number, read_meta, read_rows, stats
from .optimize import measure


def estimate_geometry(bases, counts_per_rev=None):
    """Reserve the last observation in each direction before fitting.

    The caller supplies chronological extension-free file paths. The effective
    tire diameter is only identifiable when counts per revolution were measured.
    """
    groups = {key: [] for key in ("forward", "backward", "cw", "ccw")}
    first = None
    ids, hashes = set(), set()
    for base in map(Path, bases):
        m = read_meta(base)
        rows = read_rows(base, m)
        y = measure(m, rows)
        if not y["ok"] or m["mode"] != 3:
            raise ValueError("飽和のない Track 試験が必要です")
        fingerprint = digest(base.with_suffix(".csv").read_bytes())
        if m["id"] in ids or fingerprint in hashes:
            raise ValueError("走行 ID または CSV が重複しています")
        ids.add(m["id"])
        hashes.add(fingerprint)
        key = [m.get(k) for k in ("profile", "firmware", "conditions", "params")]
        key.extend((m["camera"]["calibration"], m.get("board"), m.get("calibration_id")))
        if first is not None and first != key:
            raise ValueError("機体、荷重、校正、ファームまたは設定が異なります")
        first = key
        if m["target_deg"] == 0 and abs(m["target_mm"]) >= 100:
            kind = "forward" if m["target_mm"] > 0 else "backward"
            if abs(y["angle_deg"]) > 5 or abs(y["lateral_mm"]) > .05*abs(y["distance_mm"]):
                raise ValueError("直進時の方位・横ずれが過大です")
        elif m["target_mm"] == 0 and abs(m["target_deg"]) >= 45:
            kind = "cw" if m["target_deg"] > 0 else "ccw"
            if abs(y["distance_mm"]) > 10:
                raise ValueError("その場旋回中の移動量が過大です")
        else:
            raise ValueError("100 mm 以上の直進または 45 度以上のその場旋回が必要です")
        counts = [rows[k][-1] - rows[k][0] for k in ("left", "right")]
        groups[kind].append((m["id"], *counts, y["distance_mm"], np.deg2rad(y["angle_deg"])))
    if min(map(len, groups.values())) < 3:
        raise ValueError("前後進・左右旋回の各 3 本以上が必要です")
    train = [r for g in groups.values() for r in g[:-1]]
    test = [g[-1] for g in groups.values()]

    # L = d + b*theta/2 and R = d - b*theta/2 for clockwise positive.
    X = np.array([pair for _, l, r, _, theta in train
                  for pair in ((l, 0, -.5*theta), (0, r, .5*theta))])
    y = np.repeat([r[3] for r in train], 2)
    scale = np.linalg.norm(X, axis=0)
    if np.any(scale == 0) or np.linalg.cond(X/scale) > 30:
        raise ValueError("実移動量が不足し、幾何パラメーターを識別できません")
    A = X/scale
    result = least_squares(lambda z: A@z - y, np.linalg.lstsq(A, y, rcond=None)[0],
                           loss="soft_l1", f_scale=1.)
    fit = result.x / scale
    nominal = np.array([number(first[3][key], key) for key in ("mmL", "mmR", "track")])
    if (not result.success or not 50 <= fit[2] <= 400 or np.any(nominal == 0)
            or np.any(abs(fit/nominal-1) > .1)
            or min(abs(fit[:2])) < .0001 or max(abs(fit[:2])) > 10):
        raise ValueError("校正結果が設定範囲外または変化率 10% 超です。極性と滑りを確認してください")

    def errors(coeff):
        _, l, r, d, theta = np.asarray(test).T
        l, r = l*coeff[0], r*coeff[1]
        return dict(mm=stats(.5*(l+r)-d), deg=stats(np.rad2deg((l-r)/coeff[2]-theta)))

    before, after = errors(nominal), errors(fit)
    better = (all(after[k]["rmse"] <= before[k]["rmse"]+1e-6 for k in after)
              and any(after[k]["rmse"] < before[k]["rmse"]-1e-6 for k in after))
    outcome = dict(profile=first[0], firmware=first[1], calibration=first[4],
                   board=first[5], calibration_id=first[6],
                   train=[r[0] for r in train], holdout=[r[0] for r in test],
                   before=before, after=after, accepted=better,
                   proposal=dict(zip(("mmL", "mmR", "track"), map(float, fit))) if better else {})
    if counts_per_rev is not None:
        cpr = np.asarray(counts_per_rev, dtype=float)
        if cpr.shape != (2,) or not np.all(np.isfinite(cpr) & (cpr > 0)):
            raise ValueError("実測した左右各 1 回転のカウント絶対値を指定してください")
        outcome["diameter_mm"] = (cpr * abs(fit[:2]) / np.pi).tolist()
    return outcome


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="外部計測から左右 mm/count とトレッドを推定")
    parser.add_argument("folder", type=Path)
    parser.add_argument("--profile", required=True)
    parser.add_argument("--cpr", type=float, nargs=2)
    args = parser.parse_args()
    selected = []
    for csv in sorted(args.folder.glob("*.csv")):
        if csv.name.endswith(".vision.csv"):
            continue
        base = csv.with_suffix("")
        meta = read_meta(base)
        if meta.get("profile") == args.profile and meta.get("mode") == 3:
            selected.append(base)
    print(json.dumps(estimate_geometry(selected, args.cpr), indent=2, ensure_ascii=False))
