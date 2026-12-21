"""Track analysis and predeclared gates. Position is wheel odometry, never ground truth."""
from __future__ import annotations

import numpy as np
from scipy.signal import savgol_filter
from scipy.stats import beta

from .logs import SafetyViolation, canonical, digest, number, run_key

SAT_LIMIT = .10
_REQUIRED = ("distance_error_mm", "angle_error_deg", "stop_speed", "stop_rate")


def _span(rows):
    """Use the recorded activity, excluding both the start guard and fixed logging tail."""
    if "phase_flags" in rows.dtype.names:
        active = (rows["phase_flags"].astype(int) & 15) != 0
    else:
        active = np.logical_or.reduce([rows[key] != 0 for key in
                                      ("target_l", "target_r", "duty_l_1000", "duty_r_1000")])
    ids = np.flatnonzero(active)
    if not ids.size:
        raise ValueError("動作中のサンプルがありません")
    return int(ids[0]), int(ids[-1])


def segment_yaw(rows):
    """Summarize fresh IMU observations within one recorded segment only."""
    fresh = rows[rows["stale_ticks"] == 0]
    rate = fresh["rate_dps"].astype(float)
    result = dict(fresh_samples=len(rate), stale_samples=len(rows)-len(rate),
                  peak_abs_dps=float(np.max(abs(rate))) if len(rate) else None,
                  delta_deg=None, reversals=None, acceleration_rms_dps2=None)
    if len(rate) < 2:
        return result
    dt = np.diff(fresh["us"].astype(float)) * 1e-6
    if np.any(dt <= 0):
        raise ValueError("区間内の IMU 記録時刻が逆転または重複しています")
    signs = np.sign(rate[abs(rate) > 1.])
    result.update(delta_deg=float(fresh["yaw_deg"][-1]-fresh["yaw_deg"][0]),
                  reversals=int(np.count_nonzero(np.diff(signs))),
                  acceleration_rms_dps2=float(np.sqrt(np.average((np.diff(rate)/dt)**2, weights=dt))))
    return result


def stop_windows(rows, params):
    """Use only observations within each uninterrupted control phase."""
    phase = rows["phase_flags"].astype(int) & 15
    edges = np.flatnonzero(np.diff(phase)) + 1
    names = {2: "braking", 3: "settling", 4: "holding"}
    windows = []
    for start, end in zip(np.r_[0, edges], np.r_[edges, len(rows)]):
        if phase[start] not in names:
            continue
        part = rows[start:end]
        window = dict(phase=names[phase[start]], samples=len(part),
                      start_us=int(part["us"][0]), last_us=int(part["us"][-1]))
        for side, suffix in (("left", "l"), ("right", "r")):
            speed = part["measured_" + suffix]
            scale = (params or {}).get("mm" + suffix.upper())
            wheel = dict(entry_mm_s=float(speed[0]), last_mm_s=float(speed[-1]),
                         peak_abs_mm_s=float(np.max(np.abs(speed.astype(float)))),
                         peak_excursion_mm=None, delta_mm=None)
            if (len(part) >= 2 and type(scale) in (int, float)
                    and float(np.float32(.0001)) <= abs(scale) <= 10):
                position = part[side].astype(float)
                delta = (position-position[0])*scale
                wheel.update(peak_excursion_mm=float(np.max(abs(delta))), delta_mm=float(delta[-1]))
            window[side] = wheel
        windows.append(window)
    return windows


def breakdown(rows, slow=50., *, params=None):
    """Account each interval once. Concurrent servo activity is reported separately."""
    if "phase_flags" not in rows.dtype.names:
        return None
    flags = rows["phase_flags"].astype(int)
    phase = flags & 15
    first, last = _span(rows)
    if first == len(rows)-1:
        raise ValueError("動作開始後の記録がなく、所要時間を測定できません")
    dt = np.diff(rows["us"], append=rows["us"][-1]) * 1e-6
    dt[:first] = dt[last+1:] = 0
    labels = np.array(["between", "tracking", "braking", "settling", "holding",
                       "arm_wait", "stopping"])[phase]
    peak = np.maximum(abs(rows["measured_l"]), abs(rows["measured_r"]))
    labels[(phase == 1) & (peak < slow)] = "slow"
    times = {name: float(dt[labels == name].sum()) for name in np.unique(labels)}
    # Split by observed activity in time order. A repeated ID after an idle
    # interval is a new span. Idle time belongs to the join, never both spans.
    active = np.flatnonzero(phase)
    ids, motions = rows["segment_id"][active], rows["motion_type"][active]
    cuts = np.flatnonzero((np.diff(active) != 1) | (np.diff(ids) != 0)
                          | (np.diff(motions) != 0)) + 1
    concurrent = ((flags >> 5) != 0) & (phase != 5)
    segments, joins = [], []
    previous = None
    for idx in np.split(active, cuts):
        a, b = idx[0], idx[-1]
        seg = int(rows["segment_id"][a])
        if previous is not None:
            joins.append(dict(from_id=segments[-1]["id"], to_id=seg,
                              start_us=int(rows["us"][previous+1]), end_us=int(rows["us"][a]),
                              between_s=float(dt[previous+1:a].sum())))
        block = labels[idx]
        segments.append(dict(id=seg, motion_type=int(rows["motion_type"][a]),
                             yaw=segment_yaw(rows[a:b+1]),
                             stop_windows=stop_windows(rows[a:b+1], params),
                             seconds=float(dt[idx].sum()), start_us=int(rows["us"][a]),
                             last_us=int(rows["us"][b]),
                             phase_s={k: float(dt[idx[block == k]].sum()) for k in np.unique(block)},
                             concurrent_servo_s=float(dt[idx[concurrent[idx]]].sum()),
                             saturated_s=float(dt[idx[(flags[idx] & 16) != 0]].sum())))
        previous = b
    transition = rows["transition_flags"].astype(int)
    events = []
    for k in np.flatnonzero(transition):
        line = int(transition[k] >> 4)
        lag = int(rows["reserved"][k]) if line and "reserved" in rows.dtype.names else 0
        # The event-to-sample delay is a number of 1 ms ticks, not a direct
        # timestamp. Sub-tick jitter remains unobserved in downsampled logs.
        sampled = int(rows["us"][k])
        events.append(dict(segment=int(rows["segment_id"][k]), sample_us=int(rows["us"][k]),
                           transition=int(transition[k] & 15), line_event=line,
                           line_lag_ticks=lag,
                           line_detected_us_estimate=sampled-lag*1000 if line else None))
    return dict(seconds=times, total_s=float(dt.sum()), slow_mm_s=slow,
                concurrent_servo_s=float(dt[concurrent].sum()),
                max_sample_gap_us=int(np.diff(rows["us"]).max()) if len(rows) > 1 else None,
                end_observed=last < len(rows)-1,
                segments=segments, joins=joins, events=events)


def saturation(meta, rows):
    cap = number(meta["params"].get("cap"), "cap")
    duty = np.maximum(abs(rows["duty_l_1000"]), abs(rows["duty_r_1000"]))
    if not 0 < cap <= float(np.float32(.30)) or duty.max() > cap*1000+.51:
        raise SafetyViolation("出力上限違反です")
    active = duty > 0
    if not active.any():
        raise ValueError("駆動出力がありません")
    saturated = duty >= int(np.float32(cap)*np.float32(1000))
    if "phase_flags" in rows.dtype.names:
        saturated |= (rows["phase_flags"].astype(int) & 16) != 0
    return float(np.mean(saturated[active]))


def _overshoot(x, goal):
    if goal == 0:
        return float(np.max(abs(x)))
    return max(0., float(np.max(np.sign(goal)*(x - goal))))


def internal(meta, rows, *, times=None):
    p = meta["params"]
    mm, deg = (number(meta.get("target_"+u), u) for u in ("mm", "deg"))
    sat = saturation(meta, rows)
    i, j = _span(rows)
    t = rows["us"] * 1e-6
    if j <= i:
        raise ValueError("走行時間が不足しています")
    active = slice(i, j+1)
    left, right = [(rows[key]-rows[key][0])*p[scale] for key, scale in
                   (("left", "mmL"), ("right", "mmR"))]
    x = (left+right)/2
    a = rows["yaw_deg"]-rows["yaw_deg"][0]
    if not (mm or deg) or not (np.any(left) or np.any(right)):
        raise ValueError("走行目標または車輪変位がありません")
    v2 = "measured_l" in rows.dtype.names
    if v2:
        velocity = np.stack([rows["measured_l"], rows["measured_r"]])
    else:
        # V1 has encoder counts only. Smooth on the measured time grid for analysis.
        if len(rows) < 31:
            raise ValueError("速度推定用のサンプルが不足しています")
        velocity = savgol_filter(np.gradient([left, right], t, axis=1), 31, 2)
    refs = np.stack([rows["target_l"], rows["target_r"]])
    errors = (velocity-refs)[:, active]
    stop = slice(j, max(j+1, int(np.searchsorted(t, t[j]+.020, side="right"))))
    rate = rows["rate_dps"]
    if times is None and v2:
        times = breakdown(rows, params=p)
    condition = {k: meta.get(k) for k in ("board", "firmware", "profile", "conditions",
                                         "target_mm", "target_deg", "duration_s", "trajectory_id",
                                         "calibration_id", "schema")}
    condition["fixed"] = {k: p.get(k) for k in ("mmL", "mmR", "track", "cap", "mmTol",
                                                 "degTol", "speedTol", "rateTol")}
    reversals = np.sign(rate[active][abs(rate[active]) > p.get("rateTol", 1.)])
    return dict(run_id=run_key(meta), condition=digest(canonical(condition)),
                config=digest(canonical(p)), duration_s=float(t[j]-t[i]),
                method="phase" if v2 else "estimated_active_v1",
                distance_mm=float(x[-1]), angle_deg=float(a[-1]),
                distance_error_mm=float(x[-1]-mm), angle_error_deg=float(a[-1]-deg),
                lateral_mm=None, absolute_position_mm=None, slip_mm=None,
                speed_rmse=float(np.sqrt(np.mean(errors**2))),
                speed_mae=float(np.mean(abs(errors))),
                overshoot_mm=_overshoot(x, mm), overshoot_deg=_overshoot(a, deg),
                stop_speed=float(np.max(abs(velocity[:, stop]))),
                stop_rate=float(np.max(abs(rate[stop]))),
                settle_s=times["seconds"].get("settling", 0.) if times else None,
                rate_step_rms=float(np.sqrt(np.mean(np.diff(rate[active])**2))),
                yaw_reversals=int(np.count_nonzero(np.diff(reversals))),
                deadline_misses=int(meta["miss"]), saturation=sat, ok=sat <= SAT_LIMIT)


def tolerances(limits):
    caps = {k: number(limits.get(k), k) for k in _REQUIRED}
    for k in ("speed_rmse", "overshoot_mm", "overshoot_deg", "saturation"):
        if k in limits:
            caps[k] = number(limits[k], k)
    if min(caps.values()) < 0 or caps.get("saturation", 0) > SAT_LIMIT:
        raise ValueError("精度・飽和許容値が不正です")
    caps.setdefault("saturation", SAT_LIMIT)
    return caps


def passes(y, caps):
    return (y["ok"] is True and y["deadline_misses"] == 0
            and all(abs(number(y[k], k)) <= ceiling for k, ceiling in caps.items()))


def success_lower95(passed, trials):
    """Exact one-sided lower bound for a fixed set of independent trials."""
    if not 0 <= passed <= trials or trials < 1:
        raise ValueError("成功数・試行数が不正です")
    return float(beta.ppf(.05, passed, trials-passed+1)) if passed else 0.


def _report(group, caps):
    passed = sum(passes(y, caps) for y in group)
    n = len(group)
    out = dict(trials=n, failures=n-passed, failure_rate=(n-passed)/n,
               success_lower95=success_lower95(passed, n))
    for k in {"duration_s", "speed_rmse", *caps}:
        v = np.array([number(y[k], k) for y in group])
        out[k] = dict(median=float(np.median(abs(v))), p95=float(np.percentile(abs(v), 95)),
                      maximum=float(np.max(abs(v))), std=float(v.std()))
    return out


def compare(pairs, limits, *, final=False):
    """Evaluate independent, alternating baseline/candidate pairs, without re-fitting.

    The caller must keep the search, selection and final groups disjoint. This
    function only evaluates one such group. It never writes a setting.
    """
    caps = tolerances(limits)
    threshold = number(limits.get("improvement", .05), "improvement")
    if not 0 < threshold < 1 or any(len(p) != 2 for p in pairs):
        raise ValueError("改善幅または交互試験の組が不正です")
    out = dict(pass_gate=False, reason="", final=final, limits=limits)
    if not pairs:
        return dict(out, reason="試験なし")
    runs = [y for pair in pairs for y in pair]
    if (len({r["run_id"] for r in runs}) != len(runs)
            or len({r["condition"] for r in runs}) != 1
            or min(number(r["duration_s"], "duration_s") for r in runs) <= 0):
        return dict(out, reason="試験条件・時間・重複を確認してください")
    baseline, candidate = zip(*pairs)
    if (len({x["config"] for x in baseline}) != 1 or len({x["config"] for x in candidate}) != 1
            or baseline[0]["config"] == candidate[0]["config"]):
        return dict(out, reason="比較中に設定が変化したか同一設定です")
    a, b = _report(baseline, caps), _report(candidate, caps)
    out.update(baseline=a, candidate=b)
    if len(pairs) < 5 or a["failures"] or b["failures"]:
        return dict(out, reason="5 対未満または許容値超過・失敗あり")
    # Resample pairs (not individual 1 ms samples). Never claim 99% from 5 runs.
    gain = np.array([1-y["duration_s"]/x["duration_s"] for x, y in pairs])
    boot = np.random.default_rng(42).choice(gain, (2000, len(gain)), replace=True)
    interval = np.percentile(np.median(boot, axis=1), [2.5, 97.5])
    gain_median = 1-b["duration_s"]["median"]/a["duration_s"]["median"]
    out.update(improvement=gain_median, paired_median_ci95=interval.tolist())
    if (gain_median < threshold or interval[0] <= 0
            or b["duration_s"]["p95"] > a["duration_s"]["p95"]):
        return dict(out, reason="時間短縮または再現性が不十分です")
    if final and any(b[k]["p95"] > a[k]["p95"] for k in
                     ("distance_error_mm", "angle_error_deg", "saturation", "speed_rmse")):
        return dict(out, reason="独立検証で精度・飽和率・速度追従の悪化あり")
    return dict(out, pass_gate=True, reason="独立検証を通過" if final else "独立検証へ")
