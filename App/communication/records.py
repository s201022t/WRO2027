"""Persist the original binary, compatible CSV and metadata before acknowledging."""
import csv
import hashlib
import json
import math
from pathlib import Path
import struct
from .wire import Op

ROW = struct.Struct("<Iii4f2h8H")
FIELDS = ("us left right yaw_deg rate_dps target_l target_r duty_l_1000 duty_r_1000 "
          "line0 line1 line2 line3 exec_us late_us stale_ticks imu_read_us").split()
HEADER = "id count fault miss max_exec_us max_late_us mode stride".split()


def write_json(path, value):
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8")
    tmp.replace(path)


def unpack(blob, uid):
    if len(blob) < 32:
        raise ValueError("ヘッダー不足")
    meta = dict(zip(HEADER, struct.unpack_from("<8I", blob)))
    if (not uid or meta["id"] != uid or len(blob) != 32 + ROW.size*meta["count"]
            or not 1 <= meta["stride"] <= 120):
        raise ValueError("ID・行数・間引きの不一致")
    code = meta["mode"]
    if code & 0x80000000:
        meta.update(session=(code >> 8) & 0x7fffff, index=(code >> 4) & 7, mode=code & 15)
    rows = list(ROW.iter_unpack(blob[32:]))
    anomalies = []
    if len(rows) < 2:
        anomalies.append("サンプル不足")
    if any(not all(map(math.isfinite, row)) or row[15] > 2 or
           max(abs(row[7]), abs(row[8])) > 1000 for row in rows):
        anomalies.append("異常サンプル")
    if any(not 0 < b[0]-a[0] <= 1600*meta["stride"] for a, b in zip(rows, rows[1:])):
        anomalies.append("時刻・欠測異常")
    if meta["miss"] or meta["fault"]:
        anomalies.append("周期超過または機体異常")
    meta.update(anomalies=anomalies, sha256=hashlib.sha256(blob).hexdigest())
    return meta, rows


async def receive(link, s, folder, progress=lambda x: None):
    if not s.uid or not 32 <= s.total <= 384032:
        raise ValueError("受信サイズ異常")
    folder.mkdir(exist_ok=True, parents=True)
    base = folder / f"run_{s.board.hex()}_{s.uid:08x}"
    partial = base.with_suffix(".part")
    header = s.build + struct.pack("<IQ", s.uid, s.total)
    # A restart may resume only with the same board, firmware, run ID and size.
    import zlib
    with partial.open("a+b") as file:
        file.seek(0)
        same = file.read(len(header)) == header
        blob = bytearray()
        if same:
            while len(blob) < s.total:
                n = min(512, s.total-len(blob))
                b = file.read(n)
                if len(b) != n or file.read(4) != struct.pack("<I", zlib.crc32(b)):
                    break
                blob.extend(b)
        file.truncate(len(header) + len(blob) + 4*((len(blob)+511)//512) if same else 0)
        if not same:
            file.write(header)
        while len(blob) < s.total:
            b = await link.call(Op.BLOCK, len(blob), struct.pack("<I", s.uid))
            if len(b) != min(512, s.total-len(blob)):
                raise ValueError("ブロック長不一致")
            file.write(b + struct.pack("<I", zlib.crc32(b)))
            file.flush()
            blob.extend(b)
            progress(len(blob)/s.total)
    meta, rows = unpack(blob, s.uid)
    binary = base.with_suffix(".bin")
    if binary.exists() and binary.read_bytes() != blob:
        raise ValueError("同一 ID の異なるログ。上書きを中止")
    if not binary.exists():
        tmp = base.with_suffix(".bin.tmp")
        tmp.write_bytes(blob)
        tmp.replace(binary)
    tmp = base.with_suffix(".csv.tmp")
    with tmp.open("w", newline="", encoding="ascii") as file:
        writer = csv.writer(file)
        writer.writerow(FIELDS)
        writer.writerows(rows)
    tmp.replace(base.with_suffix(".csv"))
    # Clear only this transfer's scratch data. Retain the file for restart diagnostics.
    with partial.open("wb") as file:
        file.write(header)
    return base, meta
