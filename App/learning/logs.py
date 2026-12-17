"""Read one MotionPIO run. Keep the raw files immutable and fail closed."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np


def number(value, label: str) -> float:
    if type(value) not in (int, float) or not np.isfinite(float(value)):
        raise ValueError(f"{label} の値が不正です")
    return float(value)


def digest(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def canonical(data) -> bytes:
    return json.dumps(data, sort_keys=True, ensure_ascii=False, allow_nan=False,
                      separators=(",", ":")).encode()


def read_meta(base: Path) -> dict:
    meta = json.loads(base.with_suffix(".json").read_text("utf-8-sig"))
    if not isinstance(meta, dict):
        raise ValueError("走行メタデータは辞書形式で指定してください")
    vision = base.with_suffix(".vision.json")
    if "camera" not in meta and vision.exists():
        meta["camera"] = json.loads(vision.read_text("utf-8-sig"))
    return meta


def check_run(meta: dict) -> None:
    keys = ("id", "mode", "count", "miss", "fault", "stride")
    if not all(type(meta.get(k)) is int and meta[k] >= 0 for k in keys):
        raise ValueError("走行ヘッダーに欠損・不正値があります")
    if not 0 < meta["id"] < 2**32:
        raise ValueError("走行 ID が範囲外です")
    if meta["fault"] or meta["miss"]:
        raise ValueError(f"異常停止 {meta['fault']} / 期限超過 {meta['miss']} 回")
    if not 2 <= meta["count"] <= 8000 or not 1 <= meta["stride"] <= 120000:
        raise ValueError("行数または間引き幅が範囲外です")
    if meta["mode"] and meta["stride"] != 1:
        raise ValueError("間引きログを学習には使えません")
    if meta["mode"] in (1, 2, 3):
        for name in ("firmware", "profile"):
            if not isinstance(meta.get(name), str) or not meta[name].strip():
                raise ValueError(f"{name} 未設定です")
        params = meta.get("params")
        if not isinstance(params, dict):
            raise ValueError("走行時パラメーターがありません")
        for key, value in params.items():
            number(value, key)
        if not params.get("mmL") or not params.get("mmR"):
            raise ValueError("左右の符号付き mm/count が未校正です")


def read_rows(base: Path, meta: dict) -> np.ndarray:
    check_run(meta)
    data = np.genfromtxt(base.with_suffix(".csv"), delimiter=",", names=True,
                         encoding="utf-8-sig", ndmin=1, loose=False)
    required = {"us", "left", "right", "yaw_deg", "rate_dps", "target_l",
                "target_r", "duty_l_1000", "duty_r_1000", "exec_us",
                "late_us", "stale_ticks", "imu_read_us",
                "line0", "line1", "line2", "line3"}
    if not required.issubset(data.dtype.names or ()) or len(data) != meta["count"]:
        raise ValueError("CSV の列または行数が一致しません")
    if any(not np.isfinite(data[k]).all() for k in data.dtype.names):
        raise ValueError("CSV に欠損・非有限値があります")
    for name in required - {"yaw_deg", "rate_dps", "target_l", "target_r"}:
        if np.any(data[name] != np.trunc(data[name])):
            raise ValueError(f"{name} は整数である必要があります")
    gap = np.diff(data["us"])
    if data["us"][0] < 0 or np.min(gap) <= 0 or np.max(gap) > meta["stride"] * 1600:
        raise ValueError("ログの時刻逆転または時間欠損を検出しました")
    for name, low, high in (
        ("left", -(2**31), 2**31 - 1), ("right", -(2**31), 2**31 - 1),
        ("stale_ticks", 0, 2), ("rate_dps", -1050, 1050),
        ("duty_l_1000", -1000, 1000), ("duty_r_1000", -1000, 1000),
        ("exec_us", 0, 65535), ("late_us", 0, 65535), ("imu_read_us", 0, 65535),
        *((f"line{i}", 0, 4095) for i in range(4)),
    ):
        if data[name].min() < low or data[name].max() > high:
            raise ValueError(f"{name} が範囲外です")
    return data


def timing(data: np.ndarray) -> dict:
    result = {}
    for key, x in (("exec_us", data["exec_us"]), ("late_us", data["late_us"]),
                   ("period_us", np.diff(data["us"]))):
        result[key] = dict(mean=float(x.mean()), std=float(x.std()),
                           p95=float(np.percentile(x, 95)),
                           p99=float(np.percentile(x, 99)), max=float(x.max()))
    result["stale_fraction"] = float(np.mean(data["stale_ticks"] != 0))
    return result


def stats(errors) -> dict:
    x = np.asarray(errors, dtype=float)
    if not x.size or not np.isfinite(x).all():
        raise ValueError("誤差データを確認してください")
    return dict(mae=float(np.mean(abs(x))), bias=float(x.mean()),
                rmse=float(np.sqrt(np.mean(x**2))), std=float(x.std()),
                p95_abs=float(np.percentile(abs(x), 95)), max_abs=float(max(abs(x))))


def trace(data: np.ndarray, side: str, scale: float, window=31):
    """Differentiate signed position on a 1 ms lattice. Never extrapolate."""
    from scipy.signal import savgol_filter

    if window % 2 != 1 or window < 5 or len(data) < window * 3:
        raise ValueError("微分窓またはログ長を確認してください")
    t = (data["us"] - data["us"][0]) * 1e-6
    grid = np.arange(0, t[-1], .001)
    if not .75 * len(t) < len(grid) < 1.25 * len(t):
        raise ValueError("制御周期が 1 ms から外れています")
    x = np.interp(grid, t, data[side]) * scale
    v, a = [savgol_filter(x, window, 3, deriv=i, delta=.001) for i in (1, 2)]
    target = np.interp(grid, t, data["target_" + side[0]])
    u = data["duty_" + side[0] + "_1000"][np.searchsorted(t, grid, "right") - 1] / 1000
    return v, a, target, u
