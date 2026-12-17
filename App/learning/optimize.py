"""One-parameter constrained search and offline iterative learning control."""
from __future__ import annotations

import math

import numpy as np
from scipy.signal import savgol_filter
from scipy.special import ndtr

from .logs import number, stats, trace

# Deliberately omit polarity, conversion scales and output limits.
TUNABLE = ("posGain", "yawGain", "rateGain", "kpL", "kpR", "kiL", "kiR",
           "ksL", "ksR", "kvL", "kvR", "kaL", "kaR")
SAT_LIMIT = .10


def measure(meta, rows):
    cam = meta.get("camera")
    if not isinstance(cam, dict) or cam.get("valid") is not True:
        reason = cam.get("reason", "") if isinstance(cam, dict) else ""
        raise ValueError("カメラの有効な計測値がありません " + str(reason))
    if (cam.get("id") != meta["id"] or not cam.get("calibration")
            or not isinstance(cam["calibration"], str)):
        raise ValueError("カメラの走行 ID または校正 ID が一致しません")
    keys = ("distance_mm", "angle_deg", "distance_error_mm", "angle_error_deg",
            "lateral_mm", "overshoot_mm", "overshoot_deg", "duration_s", "settle_s",
            "confidence", "uncertainty_mm", "uncertainty_deg", "sync_ms")
    y = {k: number(cam.get(k), k) for k in keys}
    for unit, label in (("mm", "distance"), ("deg", "angle")):
        goal = number(meta.get("target_" + unit), "target_" + unit)
        error = y[label + "_" + unit] - goal
        if not math.isclose(error, y[label + "_error_" + unit], abs_tol=.001):
            raise ValueError("カメラと機体の試験指令が一致しません")
    if not .7 <= y["confidence"] <= 1 or y["duration_s"] <= 0 or y["settle_s"] < 0:
        raise ValueError("カメラの信頼度または静止判定を確認してください")
    if y["uncertainty_mm"] < 0 or y["uncertainty_deg"] < 0:
        raise ValueError("測定不確かさを確認してください")
    p = meta["params"]
    cap = number(p.get("cap"), "cap")
    duty = np.maximum(abs(rows["duty_l_1000"]), abs(rows["duty_r_1000"]))
    active = duty > 0
    if not 0 < cap <= 1 or duty.max() > cap*1000+.51 or not active.any():
        raise ValueError("出力上限または走行データを確認してください")
    y["saturation"] = float(np.mean(duty[active] >= cap * 1000 - .51))
    y["ok"] = y["saturation"] <= SAT_LIMIT
    return y


def summarize(records):
    """All trials count towards success. Error statistics require a measurement."""
    observed = [r["measurement"] for r in records if r.get("measurement")]
    success = sum(r["ok"] for r in records)
    summary = dict(attempts=len(records), measured=len(observed), passed=success,
                   success_rate=success/len(records) if records else None)
    for key in ("distance_error_mm", "angle_error_deg", "lateral_mm", "overshoot_mm",
                "overshoot_deg", "duration_s", "settle_s", "saturation"):
        if observed:
            summary[key] = stats([m[key] for m in observed])
    return summary


def _score(group, mm, deg):
    signed = np.asarray([[y["distance_error_mm"]/mm, y["angle_error_deg"]/deg,
                          y["lateral_mm"]/(2*mm)] for y in group])
    variation = float(np.mean(np.std(signed, axis=0)))
    overshoot = np.array([max(abs(y["overshoot_mm"])/mm, abs(y["overshoot_deg"])/deg)
                          for y in group])
    time = np.array([y["duration_s"] for y in group])
    # Weights sum to one. Nominal units for the first 4 terms are mm and deg.
    score = abs(signed) @ [.30, .25, .15] + .10*overshoot + .10*time + .10*variation
    return float(score.mean()), float(score.std()), variation


def suggest(records, tune, target_deg=0):
    """Return (candidate delta, diagnostics, reason). Every failed run blocks search."""
    from sklearn.gaussian_process import GaussianProcessRegressor
    from sklearn.gaussian_process.kernels import RBF

    name, method = tune["key"], tune.get("method", "ei")
    lo, hi = number(tune["lower"], "lower"), number(tune["upper"], "upper")
    if name not in TUNABLE or method not in ("ei", "lcb") or not 0 <= lo < hi:
        raise ValueError("探索対象・範囲・獲得関数を確認してください")
    if any(not r["ok"] for r in records):
        return {}, {}, "失敗を含むため探索停止。原因解消後は別の試験名を使ってください"
    groups = {}
    for r in records:
        g = number(r["gain"], name)
        if not lo <= g <= hi:
            raise ValueError("実際の係数が探索範囲外です")
        groups.setdefault(g, []).append(r["measurement"])
    if len(groups) < 3:
        return {}, {}, f"探索の初期値を収集中　{len(groups)} / 3 種類"
    gains = sorted(groups)
    rows = [r["measurement"] for r in records]
    mm = max(1., max(r["uncertainty_mm"] for r in rows))
    deg = max(.2 if abs(target_deg) >= 180 else .1,
              max(r["uncertainty_deg"] for r in rows))
    scores = [_score(groups[x], mm, deg) for x in gains]
    costs, stds, variances = np.array(scores).T
    best = int(np.argmin(costs))
    info = dict(gains=gains, J=costs.tolist(), best=gains[best], scales=[mm, deg],
                repeats=[len(groups[x]) for x in gains], variation=variances.tolist())
    if len(records) >= 30:
        return {}, info, "試行上限に到達。最良候補を独立に検証してください"
    if len(groups[gains[best]]) < 2:
        return {name: gains[best]}, info, "最良候補の再現性を確認します"
    # No extrapolation beyond the actually tested interval.
    X = ((np.array(gains)-lo)/(hi-lo))[:, None]
    grid = np.linspace(X.min(), X.max(), 301)[:, None]
    near = np.min(abs(grid - X.T), axis=1)
    candidates = (near > .005) & (near <= .12)
    # An independent upper confidence bound on saturation constrains the search.
    sat = np.array([max(z["saturation"] for z in groups[x]) for x in gains])
    constraint = GaussianProcessRegressor(RBF(.22), optimizer=None, alpha=.005)
    mean, sd = constraint.fit(X, sat/SAT_LIMIT).predict(grid, return_std=True)
    candidates &= mean + 2*sd < 1
    if not candidates.any():
        return {}, info, "飽和率と探索幅の制約を満たす未試行点がありません"
    noise = .01 + (stds / max(costs.std(), .02))**2 / info["repeats"]
    gp = GaussianProcessRegressor(RBF(.23), normalize_y=True, optimizer=None, alpha=noise)
    mu, sigma = gp.fit(X, costs).predict(grid, return_std=True)
    improvement = costs.min() - mu - .005
    z = improvement / np.maximum(sigma, 1e-10)
    ei = improvement * ndtr(z) + sigma*np.exp(-z*z/2)/np.sqrt(2*np.pi)
    if ei[candidates].max() < .001:
        return {}, info, "期待改善量が小さいため停止します"
    merit = ei if method == "ei" else 1.5*sigma - mu
    index = int(np.argmax(np.where(candidates, merit, -np.inf)))
    candidate = float(lo + grid[index, 0]*(hi-lo))
    info.update(predicted=float(mu[index]), sigma=float(sigma[index]), ei=float(ei[index]),
                saturation_upper=float((mean[index]+2*sd[index])*SAT_LIMIT))
    return {name: candidate}, info, f"{method.upper()} による次回候補です"


def learn_ilc(logs, previous=None):
    """Generate an offline duty correction only for repeated straight moves.

    logs contains (meta, rows) tuples; previous is a waveform actually applied
    to ALL input runs. It must have the very same sample support.
    """
    if len(logs) < 3 or len({m["id"] for m, _ in logs}) != len(logs):
        raise ValueError("独立した 3 本以上の走行が必要です")
    first = logs[0][0]
    for m, data in logs:
        if (m.get("mode") != 3 or m.get("target_deg") != 0 or not m.get("target_mm")
                or any(m.get(k) != first.get(k) for k in
                       ("firmware", "profile", "params", "target_mm", "duration_s", "conditions"))
                or m["camera"]["calibration"] != first["camera"]["calibration"]):
            raise ValueError("同一の直進条件で測定してください")
        y = measure(m, data)
        p = m["params"]
        dist = sum((data[k][-1]-data[k][0])*p["mm"+s] for k, s in
                   (("left", "L"), ("right", "R"))) / 2
        if (not y["ok"] or abs(y["distance_mm"]-dist) > max(.02*abs(dist), 3*y["uncertainty_mm"])
                or abs(y["angle_error_deg"]) > 2 or abs(y["lateral_mm"]) > 10):
            raise ValueError("飽和、滑りまたは蛇行の疑いがあるため ILC を停止します")
    out = {}
    for side in ("left", "right"):
        s = side[0].upper()
        kv = number(p["kv"+s], "kv"+s)
        if kv <= 0:
            raise ValueError("ILC には検証済みの kV が必要です")
        series = [trace(rows, side, p["mm"+s]) for _, rows in logs]
        n = min(len(v) for v, *_ in series)
        if max(len(v) for v, *_ in series) > n+3:
            raise ValueError("ILC の走行時間が揃っていません")
        targets = np.stack([ref[:n] for _, _, ref, _ in series])
        err = targets - np.stack([v[:n] for v, *_ in series])
        if np.max(np.ptp(targets, axis=0)) > max(.20*np.max(abs(targets)), 10.):
            raise ValueError("ILC の目標速度波形が一致しません")
        delta = np.median(err, axis=0)
        mad = np.median(abs(err-delta), axis=0)
        delta[abs(delta) < 2*mad] = 0
        old = np.zeros(n) if previous is None else np.array(previous[side], dtype=float)
        if old.shape != (n,) or not np.isfinite(old).all() or np.max(abs(old)) > .01:
            raise ValueError("既存の補正波形を確認してください")
        correction = savgol_filter(.95*old + .10*kv*delta, 31, 2)
        headroom = np.min([p["cap"] - abs(u[:n]-old) for _, _, _, u in series], axis=0)
        bound = np.clip(headroom, 0, .01)
        correction[np.min(abs(targets), axis=0) < 10] = 0
        out[side] = np.clip(correction, -bound, bound).tolist()
    return out
