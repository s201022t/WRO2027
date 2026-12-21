"""Read one MotionPIO run. Keep the raw files immutable and fail closed."""
from __future__ import annotations

import hashlib
import io
import json
from pathlib import Path

import numpy as np


class SafetyViolation(ValueError):
    """A fresh upload cannot clear a physical fault or deadline violation."""


def run_key(meta):
    return canonical([meta.get("board"), meta.get("boot_id"), meta.get("session"),
                      meta["id"]]).decode()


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
        try:
            meta["camera"] = json.loads(vision.read_text("utf-8-sig"))
        except (OSError, ValueError):
            meta["camera"] = dict(valid=False, reason="外部評価ファイルが読み込めません")
    if meta.get("camera") is not None and not isinstance(meta["camera"], dict):
        meta["camera"] = dict(valid=False, reason="外部評価が辞書形式ではありません")
    return meta


def check_run(meta: dict) -> None:
    keys = ("id", "mode", "count", "miss", "fault", "stride")
    if not all(type(meta.get(k)) is int and meta[k] >= 0 for k in keys):
        raise ValueError("走行ヘッダーに欠損・不正値があります")
    if not 0 < meta["id"] < 2**32:
        raise ValueError("走行 ID が範囲外です")
    if meta["fault"] or meta["miss"]:
        raise SafetyViolation(f"異常停止 {meta['fault']} / 期限超過 {meta['miss']} 回")
    if meta.get("schema", 1) not in (1, 2) or meta["mode"] not in (0, 1, 2, 3, 5):
        raise ValueError("未対応のログ版・動作モードです")
    if meta.get("anomalies") or meta.get("diagnostics", {}).get("log_drops"):
        raise ValueError("受信時に異常が検出されました")
    if not 2 <= meta["count"] <= 8000 or not 1 <= meta["stride"] <= 120000:
        raise ValueError("行数または間引き幅が範囲外です")
    if meta["mode"] in (1, 2, 3) and meta["stride"] != 1:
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
        if not all(float(np.float32(.0001)) <= abs(params.get(key, 0)) <= 10
                   for key in ("mmL", "mmR")):
            raise ValueError("左右の符号付き mm/count が未校正です")


def read_rows(base: Path, meta: dict) -> np.ndarray:
    check_run(meta)
    contents = base.with_suffix(".csv").read_bytes()
    if "csv_sha256" in meta and digest(contents) != meta["csv_sha256"]:
        raise ValueError("CSV ハッシュ不一致")
    if "config_sha256" in meta:
        from ..communication.wire import pack_settings
        if digest(pack_settings(meta["params"])) != meta["config_sha256"]:
            raise ValueError("設定ハッシュが一致しません")
    if "sha256" in meta:
        from ..communication.records import fields, verify_payload
        rows = verify_payload(meta, base.with_suffix(".bin").read_bytes(), contents)
        # Use the already decoded binary. Never reopen the CSV after verification.
        names = fields(meta.get("schema", 1), meta["mode"])
        data = np.asarray(rows, dtype=[(name, np.float64) for name in names])
    elif "device_crc32" in meta or "run_uuid" in meta:
        raise ValueError("取得済みログの原本ハッシュがありません")
    else:
        data = np.genfromtxt(io.StringIO(contents.decode("utf-8-sig")), delimiter=",",
                             names=True, ndmin=1, loose=False)
    required = {"us", "left", "right", "yaw_deg", "rate_dps", "target_l",
                "target_r", "duty_l_1000", "duty_r_1000", "exec_us",
                "late_us", "stale_ticks", "imu_read_us",
                "line0", "line1", "line2", "line3"}
    v2 = meta.get("schema") == 2
    if v2:
        required.update(("measured_l", "measured_r", "segment_id", "motion_type",
                         "phase_flags", "transition_flags"))
        if meta["mode"] == 5:
            if np.any(data["reserved"] >= meta["stride"]):
                raise ValueError("ライン検出遅延が記録間隔以上です")
            required.update(("norm0", "norm1", "norm2", "norm3", "error_100",
                             "derivative", "mark", "pending", "confident", "reserved"))
    if not required.issubset(data.dtype.names or ()) or len(data) != meta["count"]:
        raise ValueError("CSV の列または行数が一致しません")
    if any(not np.isfinite(data[k]).all() for k in data.dtype.names):
        raise ValueError("CSV に欠損・非有限値があります")
    if "seq" in data.dtype.names and np.any(np.diff(data["seq"]) != 1):
        raise ValueError("連番の欠落・重複です")
    for name in required - {"yaw_deg", "rate_dps", "target_l", "target_r"}:
        if np.any(data[name] != np.trunc(data[name])):
            raise ValueError(f"{name} は整数である必要があります")
    gap = np.diff(data["us"])
    period = 1000*meta["stride"]
    if (data["us"][0] < 0 or np.min(gap) < period-600 or np.max(gap) > period+600
            or np.max(abs(data["us"]-data["us"][0]-np.arange(len(data))*period)) >= 1000):
        raise ValueError("ログの時刻逆転または時間欠損を検出しました")
    if np.any(data["exec_us"]+data["late_us"] >= 1000) and meta["mode"]:
        raise SafetyViolation("制御期限超過を検出しました")
    if v2:
        for name in ("segment_id", "motion_type", "phase_flags", "transition_flags"):
            if data[name].min() < 0 or data[name].max() > 255:
                raise ValueError(f"{name} が範囲外です")
        if np.any((data["phase_flags"].astype(int) & 15) > 6):
            raise ValueError("動作状態が不正です")
        if (np.any(data["segment_id"] > 32) or np.any(data["motion_type"] > 9)
                or np.any((data["transition_flags"].astype(int) & 15) > 4)):
            raise ValueError("区間 ID・動作種別・遷移が不正です")
        if meta["mode"] == 5:
            for name in ("norm0", "norm1", "norm2", "norm3", "mark", "pending",
                         "confident", "reserved", "error_100", "derivative"):
                lo, hi = (-32768, 32767) if name in ("error_100", "derivative") else (0, 255)
                if data[name].min() < lo or data[name].max() > hi:
                    raise ValueError(f"{name} が範囲外です")
        if max(abs(data["measured_l"]).max(), abs(data["measured_r"]).max()) > 2500:
            raise SafetyViolation("車輪速度が異常です")
    for name, low, high in (
        ("left", -(2**31), 2**31 - 1), ("right", -(2**31), 2**31 - 1),
        ("stale_ticks", 0, 2), ("rate_dps", -1050, 1050),
        ("target_l", -1200.01, 1200.01), ("target_r", -1200.01, 1200.01),
        ("duty_l_1000", -1000, 1000), ("duty_r_1000", -1000, 1000),
        ("exec_us", 0, 65535), ("late_us", 0, 65535), ("imu_read_us", 0, 65535),
        *((f"line{i}", 0, 4095) for i in range(4)),
    ):
        if data[name].min() < low or data[name].max() > high:
            raise ValueError(f"{name} が範囲外です")
    if meta["mode"] in (1, 2):
        for channel in ("duty_l_1000", "duty_r_1000"):
            duty = data[channel]
            if np.max(abs(duty)) > 200:
                raise SafetyViolation("励振出力が20%を超えています")
            if "index" in meta:
                index = meta["index"]
                if type(index) is not int or not 0 <= index < 8:
                    raise ValueError("AutoFF 試行番号の範囲外です")
                if np.any(duty * (1 - 2*(index % 2)) < 0):
                    raise SafetyViolation("AutoFF の励振方向が逆です")
    return data


def timing(data: np.ndarray) -> dict:
    result = {}
    for key, x in (("exec_us", data["exec_us"]), ("late_us", data["late_us"]),
                   ("period_us", np.diff(data["us"]))):
        result[key] = dict(mean=float(x.mean()), std=float(x.std()),
                           p95=float(np.percentile(x, 95)),
                           p99=float(np.percentile(x, 99)), p999=float(np.percentile(x, 99.9)),
                           max=float(x.max()))
    result["stale_fraction"] = float(np.mean(data["stale_ticks"] != 0))
    return result


def stats(errors) -> dict:
    x = np.asarray(errors, dtype=float)
    if not x.size or not np.isfinite(x).all():
        raise ValueError("誤差データを確認してください")
    return dict(mae=float(np.mean(abs(x))), bias=float(x.mean()), median=float(np.median(x)),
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
