"""Host monotonic timestamps tie a bounded, image-free ring buffer to each run."""
from __future__ import annotations

from collections import deque
import csv
from dataclasses import asdict, astuple
import json
from pathlib import Path
from threading import Lock

import numpy as np

from .calibration import Calibration, Pose


def _metrics(frames, end, distance_mm, turn_deg, sync_ms):
    from scipy.signal import savgol_filter

    if not np.isfinite([distance_mm, turn_deg, sync_ms]).all() or not 0 <= sync_ms <= 100:
        raise ValueError("時刻同期の誤差または指令値を確認してください")
    valid = [(t, *astuple(p)) for t, p, _ in frames if p and p.confidence >= .20]
    if len(valid) < 10 or len(valid) < .9 * len(frames):
        raise ValueError("有効なタグ観測が不足しています")
    t, x, y, raw, confidence, um, ua = np.array(valid).T
    steps = np.diff(t)
    if (not np.isfinite(valid).all() or t[0] > .08 or t[-1] < end-.08 or
            steps.min() <= 0 or steps.max() > .125):
        raise ValueError("計測区間に欠測または時刻の異常があります")
    # An angle delta near pi is not safe to unwrap at webcam frame rates.
    deg = np.rad2deg(np.unwrap(np.deg2rad(raw)))
    if np.max(abs(np.diff(deg))) >= 120:
        raise ValueError("フレーム間の角度変化が大きすぎます")
    head, tail = t <= .15, t >= end-.20
    if end < .45 or min(np.sum(head), np.sum(tail)) < 3:
        raise ValueError("走行前後の静止記録が短すぎます")
    pos = np.column_stack((x, y))
    origin, stop = [np.median(pos[w], axis=0) for w in (head, tail)]
    a0, a1 = [np.median(deg[w]) for w in (head, tail)]
    jitter_mm = np.linalg.norm(pos[head] - origin, axis=1).max()
    jitter_deg = abs(deg[head] - a0).max()
    if jitter_mm > 2 or jitter_deg > 1.5:
        raise ValueError("開始前の静止不良")
    moving = (np.linalg.norm(pos-stop, axis=1) > max(.8, 2*jitter_mm)) | (
        abs(deg-a1) > max(.4, 2*jitter_deg))
    if np.any(moving[tail]):
        raise ValueError("最終 200 ms で静止を確認できません")
    if not np.any(moving):
        raise ValueError("静止ばらつきを超える動作を検出できません")
    settle = t[np.flatnonzero(moving)[-1] + 1]
    theta = np.deg2rad((deg[1:] + deg[:-1]) / 2)
    direction = np.column_stack((np.cos(theta), np.sin(theta)))
    # Integrate signed displacement along the instantaneous heading, including reverse.
    arc = np.r_[0, np.cumsum(np.sum(np.diff(pos, axis=0)*direction, axis=1))]
    arc -= np.median(arc[head])
    actual = np.median(arc[tail])
    lateral = (pos-origin) @ [-np.sin(np.deg2rad(a0)), np.cos(np.deg2rad(a0))]
    angle = a1-a0

    def excursion(values, goal, final):
        sign = np.sign(goal) or np.sign(final) or 1
        peak = np.max(sign*values)
        return max(0., peak-abs(goal)), max(0., peak-sign*final)

    over, back = excursion(arc, distance_mm, actual)
    turn_over, turn_back = excursion(deg-a0, turn_deg, angle)
    # Only bridge short gaps after the coverage checks above.
    grid = np.linspace(t[0], t[-1], len(t))
    dt = grid[1] - grid[0]
    smooth = np.stack([np.interp(grid, t, z) for z in (x, y)])
    window = min(15, max(5, int(.16 / dt) | 1), (len(t)-1) | 1)
    integrated = savgol_filter(smooth, window, 2)
    speed, acc = [np.linalg.norm(savgol_filter(smooth, window, 2, deriv=d, delta=dt), axis=0)
                  for d in (1, 2)]
    result = dict(
        distance_mm=actual, angle_deg=angle, distance_error_mm=actual-distance_mm,
        angle_error_deg=angle-turn_deg, lateral_mm=np.median(lateral[tail]),
        max_lateral_mm=np.max(abs(lateral)), path_mm=np.linalg.norm(np.diff(integrated), axis=0).sum(),
        stop_x_mm=stop[0], stop_y_mm=stop[1], stop_heading_deg=a1,
        overshoot_mm=over, overshoot_deg=turn_over, rebound_mm=back, rebound_deg=turn_back,
        max_speed_mm_s=speed.max(), max_acceleration_mm_s2=acc.max(),
        settle_s=settle, duration_s=settle, confidence=confidence.mean()*len(valid)/len(frames),
        uncertainty_mm=2*max(um.max(), jitter_mm), uncertainty_deg=2*max(ua.max(), jitter_deg),
        sync_ms=sync_ms, median_frame_ms=1000*np.median(steps), max_gap_ms=1000*steps.max(),
        usable_fraction=len(valid)/len(frames), still_jitter_mm=jitter_mm, still_jitter_deg=jitter_deg,
    )
    return {k: float(v) for k, v in result.items()}, (t, arc, deg-a0)


def _compare(rows, params, series, metrics):
    t, arc, angle = series
    robot_s = rows["us"] * 1e-6
    gyro = rows["yaw_deg"] - rows["yaw_deg"][0]
    metrics["gyro_delta_deg"] = float(gyro[-1] - metrics["angle_deg"])
    metrics["gyro_rmse_deg"] = float(np.mean((np.interp(t, robot_s, gyro) - angle)**2)**.5)
    left, right = params.get("mmL"), params.get("mmR")
    if not left or not right or not np.isfinite([left, right]).all():
        return
    l = (rows["left"] - rows["left"][0]) * left
    r = (rows["right"] - rows["right"][0]) * right
    enc = (l+r) / 2
    diff = enc[-1] - metrics["distance_mm"]
    metrics["encoder_delta_mm"] = float(diff)
    metrics["encoder_rmse_mm"] = float(np.mean((np.interp(t, robot_s, enc) - arc)**2)**.5)
    if abs(enc[-1]) > max(10., 5*metrics["uncertainty_mm"]):
        metrics["apparent_slip"] = float(diff / enc[-1])
    track = params.get("track")
    if track and np.isfinite(track) and track > 0:
        metrics["encoder_delta_deg"] = float(np.rad2deg((l[-1]-r[-1])/track) - metrics["angle_deg"])


def _atomic(path, write):
    temp = path.with_suffix(path.suffix + ".tmp")
    with temp.open("w", newline="", encoding="utf-8") as f:
        write(f)
    temp.replace(path)


def _trace(f, frames):
    writer = csv.writer(f)
    writer.writerow(["us", "x_mm", "y_mm", "angle_deg", "confidence",
                     "uncertainty_mm", "uncertainty_deg", "reason"])
    for t, p, reason in frames:
        writer.writerow([round(t*1e6), *(astuple(p) if p else [""]*6), reason])


class Recorder:
    def __init__(self):
        self.lock = Lock()
        self.calibration = None
        self.frames = deque(maxlen=24000)
        self.latest = {}

    def configure(self, calibration: Calibration | None):
        with self.lock:
            self.frames.clear()
            self.calibration = calibration

    def append(self, host_s: float, pose: Pose | None, reason=""):
        with self.lock:
            self.frames.append((host_s, pose, reason))

    def finish(self, base: Path, start_s: float, sync_ms: float,
               distance_mm: float = 0, turn_deg: float = 0) -> dict:
        """Run after durable robot log storage, before learning, on any worker thread."""
        base = Path(base)
        path = base.with_suffix(".vision.json")
        if path.exists():
            return json.loads(path.read_text("utf-8"))
        with self.lock:
            calibration = self.calibration
            cache = tuple(self.frames)
        if not calibration or not cache:
            return {"valid": False, "reason": "カメラ未接続または未校正"}
        result = dict(valid=False, reason="", calibration=calibration.token,
                      geometry=asdict(calibration), host_start_s=start_s)
        try:
            meta = json.loads(base.with_suffix(".json").read_text("utf-8-sig"))
            result["id"] = meta["id"]
            if not np.isfinite(start_s):
                raise ValueError("同期時刻がありません")
            rows = np.genfromtxt(base.with_suffix(".csv"), names=True, delimiter=",", ndmin=1,
                                 encoding="utf-8-sig", usecols=("us", "left", "right", "yaw_deg"))
            if (len(rows) < 2 or len(rows) != meta["count"] or
                    not all(np.isfinite(rows[k]).all() for k in rows.dtype.names) or
                    np.min(np.diff(rows["us"])) <= 0):
                raise ValueError("走行ログの欠損")
            end = float(rows["us"][-1]) * 1e-6
            frames = [(t-start_s, p, r) for t, p, r in cache if start_s <= t <= start_s+end]
            result["frames"] = len(frames)
            if frames:
                _atomic(base.with_suffix(".vision.csv"), lambda f: _trace(f, frames))
            metrics, series = _metrics(frames, end, distance_mm, turn_deg, sync_ms)
            _compare(rows, meta.get("params", {}), series, metrics)
            result.update(metrics)
            if not calibration.verified:
                raise ValueError("既知の 2 点で位置と角度を検証してください")
            if meta["fault"] or meta["miss"]:
                raise ValueError("機体異常または期限超過")
            result["valid"] = True
        except (ValueError, TypeError, KeyError, IndexError, OSError) as error:
            result["reason"] = str(error)
        # Return the same JSON types on first capture and on replay, including
        # tuple-valued calibration fields such as the camera resolution.
        payload = json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False)
        _atomic(path, lambda f: f.write(payload))
        self.latest = json.loads(payload)
        return self.latest

