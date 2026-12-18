"""Preserve the original bytes and verify a complete, durable run before ACK."""
import csv
import hashlib
import io
import json
import math
import os
from pathlib import Path
import struct
from tempfile import NamedTemporaryFile
import time
import uuid
import zlib

from .wire import Op

ROW = struct.Struct("<Iii4f2h8H")
ROW_V2 = struct.Struct(ROW.format + "2h4B")
PROGRAM_V2 = struct.Struct(ROW_V2.format + "4B2h4B")
FIELDS = ("us left right yaw_deg rate_dps target_l target_r duty_l_1000 duty_r_1000 "
          "line0 line1 line2 line3 exec_us late_us stale_ticks imu_read_us").split()
FIELDS_V2 = FIELDS + "measured_l measured_r segment_id motion_type phase_flags transition_flags".split()
PROGRAM_FIELDS = FIELDS_V2 + "norm0 norm1 norm2 norm3 error_100 derivative mark pending confident reserved".split()
HEADER = "id count fault miss max_exec_us max_late_us mode stride".split()
UNITS = dict(us="us", left="count", right="count", yaw_deg="deg CW", rate_dps="deg/s CW",
             target_l="mm/s", target_r="mm/s", duty_l_1000="0.001", duty_r_1000="0.001",
             measured_l="mm/s", measured_r="mm/s", line="ADC12", norm="1/255")


def sha(data):
    return hashlib.sha256(data).hexdigest()


def atomic(path, raw, *, immutable=False):
    """Publish a flushed file by rename. Callers serialize writers per board."""
    path = Path(path)
    if immutable and path.exists():
        if path.read_bytes() != raw:
            raise ValueError(f"既存の原本が異なります {path.name}")
        return
    with NamedTemporaryFile(dir=path.parent, delete=False) as f:
        tmp = Path(f.name)
        try:
            f.write(raw)
            f.flush()
            os.fsync(f.fileno())
        except BaseException:
            f.close()
            tmp.unlink(missing_ok=True)
            raise
    try:
        for attempt in range(6):
            try:
                tmp.replace(path)
                break
            except PermissionError:
                # Windows can briefly deny a rename while an indexer holds a handle.
                if os.name != "nt" or attempt == 5:
                    raise
                time.sleep(.02 * 2**attempt)
        if os.name == "posix":
            directory = os.open(path.parent, os.O_RDONLY)
            try:
                os.fsync(directory)
            finally:
                os.close(directory)
    finally:
        tmp.unlink(missing_ok=True)


def encode(value):
    return (json.dumps(value, indent=2, ensure_ascii=False, sort_keys=True, allow_nan=False)
            + "\n").encode()


def write_json(path, value, *, immutable=False):
    atomic(path, encode(value), immutable=immutable)


def unpack(blob, uid, protocol=None):
    if len(blob) < 32:
        raise ValueError("ヘッダー不足")
    meta = dict(zip(HEADER, struct.unpack_from("<8I", blob)))
    code = meta["mode"]
    if code & 0x80000000:
        meta.update(session=(code >> 8) & 0x7fffff, index=(code >> 4) & 7, mode=code & 15)
    if protocol is None:
        protocol = 1 if len(blob) == 32 + ROW.size*meta["count"] else 2
    layout = ROW if protocol == 1 else PROGRAM_V2 if meta["mode"] == 5 else ROW_V2
    if (not uid or meta["id"] != uid or not 1 <= meta["stride"] <= 120
            or meta["count"] > 8000 or len(blob) != 32 + layout.size*meta["count"]
            or protocol not in (1, 2) or meta["mode"] not in (0, 1, 2, 3, 5)):
        raise ValueError("ID・版・行数・間引きの不一致")
    rows = list(layout.iter_unpack(blob[32:]))
    anomalies = []
    if len(rows) < 2:
        anomalies.append("サンプル不足")
    if any(not all(map(math.isfinite, row)) or row[15] > 2 or
           max(abs(row[7]), abs(row[8])) > 1000 for row in rows):
        anomalies.append("異常サンプル")
    if any(not 400*meta["stride"] <= b[0]-a[0] <= 1600*meta["stride"]
           for a, b in zip(rows, rows[1:])):
        anomalies.append("時刻・欠測異常")
    if meta["miss"] or meta["fault"]:
        anomalies.append("周期超過または機体異常")
    meta.update(schema=protocol, anomalies=anomalies, sha256=sha(blob))
    return meta, rows


def run_base(folder, s):
    return folder / f"run_{s.board.hex()}_{s.boot.hex() or 'legacy'}_{s.uid:08x}"


async def download(link, s, partial, progress):
    header = s.build + s.board + s.boot + struct.pack("<III", s.uid, s.total, s.log_crc)
    blob = bytearray()
    with partial.open("a+b") as file:
        file.seek(0)
        if file.read(len(header)) == header:
            while len(blob) < s.total:
                n = min(512, s.total-len(blob))
                b = file.read(n)
                if len(b) != n or file.read(4) != struct.pack("<I", zlib.crc32(b)):
                    break
                blob.extend(b)
        if not blob:
            file.truncate(0)
            file.write(header)
        else:
            file.truncate(len(header) + len(blob) + 4*((len(blob)+511)//512))
        while len(blob) < s.total:
            b = await link.call(Op.BLOCK, len(blob), struct.pack("<I", s.uid))
            if len(b) != min(512, s.total-len(blob)):
                raise ValueError("ブロック長不一致")
            file.write(b + struct.pack("<I", zlib.crc32(b)))
            file.flush()
            blob.extend(b)
            progress(len(blob)/s.total)
        if s.protocol == 2 and zlib.crc32(blob) != s.log_crc:
            file.truncate(0)
            raise ConnectionError("機体の全体 CRC32 と不一致。再受信します")
    return blob


def verify(base, metadata_hash):
    raw = base.with_suffix(".json").read_bytes()
    meta = json.loads(raw)
    if (sha(raw) != metadata_hash or sha(base.with_suffix(".bin").read_bytes()) != meta["sha256"]
            or sha(base.with_suffix(".csv").read_bytes()) != meta["csv_sha256"]):
        raise ValueError("保存ログの破損または変更を検出しました")
    return meta


async def receive(link, s, folder, progress=lambda x: None, *, context=None):
    if not s.uid or not 32 <= s.total <= (448032 if s.protocol == 2 else 384032):
        raise ValueError("受信サイズ異常")
    folder.mkdir(exist_ok=True, parents=True)
    base = run_base(folder, s)
    partial = base.with_suffix(".part")
    binary = base.with_suffix(".bin")
    if binary.exists() and s.protocol == 2:
        blob = binary.read_bytes()
        if len(blob) != s.total or zlib.crc32(blob) != s.log_crc:
            raise ValueError("同一 ID の異なるログ。上書きを中止")
    else:
        blob = await download(link, s, partial, progress)
    meta, rows = unpack(blob, s.uid, s.protocol)
    if meta["mode"] not in ((1, 2) if s.selected == 4 else (s.selected,)):
        raise ValueError("走行モード不一致")
    output = io.StringIO(newline="")
    writer = csv.writer(output)
    writer.writerow(FIELDS if s.protocol == 1 else PROGRAM_FIELDS if s.selected == 5 else FIELDS_V2)
    writer.writerows(rows)
    contents = output.getvalue().encode("ascii")
    meta = dict(context or {}) | meta
    if meta.get("diagnostics", {}).get("log_drops"):
        meta["anomalies"].append("機体ログ欠落")
    meta.update(protocol=s.protocol, firmware=s.firmware, board=s.board.hex(),
                boot_id=s.boot.hex() or None, run_uuid=str(uuid.uuid5(uuid.NAMESPACE_URL, base.name)),
                device_crc32=s.log_crc if s.protocol == 2 else None, units=UNITS,
                target_mm=s.distance, target_deg=s.angle, duration_s=s.duration,
                csv_sha256=sha(contents))
    atomic(binary, blob, immutable=True)
    atomic(base.with_suffix(".csv"), contents, immutable=True)
    write_json(base.with_suffix(".json"), meta, immutable=True)
    verify(base, sha(encode(meta)))
    partial.unlink(missing_ok=True)
    return base, meta
