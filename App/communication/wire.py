"""MOTION protocol v1. All fields, including CRC32, are little endian."""
import asyncio
from dataclasses import dataclass
from enum import IntEnum
import math
from pathlib import Path
import secrets
import struct
import zlib

ROOT = Path(__file__).resolve().parents[2]
KEY = ROOT / ".keys" / "operator.key"
RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
MAGIC = b"\xac\x5a\x01"
HEADER = struct.Struct("<3sBIIH")
INFO = struct.Struct("<8I3fQ16s16s8s")
PARAMS = ("mmL mmR track ksL kvL kaL kpL kiL ksR kvR kaR kpR kiR "
          "posGain yawGain rateGain cap mmTol degTol speedTol rateTol").split()
PARAM_FORMAT = struct.Struct("<21f")
MODES = ["Passive", "Ramp", "Step", "Track", "AutoFF", "Program"]


class Op(IntEnum):
    INFO, BLOCK, ACK, READ, SET, SAVE, UNDO, DEFAULTS, PLAN, START, DATA, END, ABORT, SNAPSHOT = range(1, 15)


@dataclass(frozen=True)
class Status:
    protocol: int
    mode: int
    flags: int
    uid: int
    total: int
    baud: int
    selected: int
    offset: int
    distance: float
    angle: float
    duration: float
    age: int
    build: bytes
    challenge: bytes
    board: bytes

    @property
    def firmware(self):
        return self.build.decode("ascii")

    @property
    def keyed(self):
        return bool(self.flags & 4)


class Rejected(ValueError):
    pass


def packet(op, seq, arg=0, body=b""):
    if len(body) > 512:
        raise ValueError("packet too long")
    data = HEADER.pack(MAGIC, op, seq, arg, len(body)) + body
    return data + struct.pack("<I", zlib.crc32(data))


class Parser:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        buf = self.buffer
        buf.extend(data)
        while len(buf) >= HEADER.size:
            start = buf.find(MAGIC)
            if start == -1:
                del buf[:-2]
                return
            del buf[:start]
            if len(buf) < HEADER.size:
                return
            _, op, seq, arg, n = HEADER.unpack_from(buf)
            end = HEADER.size + n
            if n > 512:
                del buf[0]
                continue
            if len(buf) < end + 4:
                return
            if zlib.crc32(buf[:end]) != struct.unpack_from("<I", buf, end)[0]:
                del buf[0]
                raise ValueError("CRC32")
            body = bytes(buf[HEADER.size:end])
            del buf[:end+4]
            yield op, seq, arg, body


def pack_settings(values):
    numbers = [float(values[k]) for k in PARAMS]
    if not all(math.isfinite(x) for x in numbers):
        raise ValueError("係数が有限値ではありません")
    return PARAM_FORMAT.pack(*numbers)


def private_key():
    from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
    if not KEY.is_file():
        raise Rejected("署名鍵がありません。Tools/keygen.py と初回 USB 登録が必要です")
    return Ed25519PrivateKey.from_private_bytes(KEY.read_bytes())


def seal(key, status, op, arg, body):
    msg = status.board + status.challenge + struct.pack("<BI", op, arg) + body
    return body + key.sign(msg)


class Link:
    def __init__(self, client):
        self.client = client
        self.seq = secrets.randbits(32)
        self.queue = asyncio.Queue(1024)
        self.chunk = 20
        self.retries = 0

    async def connect(self):
        def notify(_, data):
            if not self.queue.full():
                self.queue.put_nowait(bytes(data))
        await self.client.start_notify(TX, notify)
        ch = self.client.services.get_characteristic(RX)
        self.chunk = max(20, min(244, ch.max_write_without_response_size))

    async def call(self, op, arg=0, body=b"", *, timeout=2.5):
        self.seq = (self.seq + 1) & 0xffffffff
        frame = packet(op, self.seq, arg, body)
        for attempt in range(4):
            parser = Parser()
            while not self.queue.empty():
                self.queue.get_nowait()
            for i in range(0, len(frame), self.chunk):
                await self.client.write_gatt_char(RX, frame[i:i+self.chunk], response=False)
            try:
                async with asyncio.timeout(timeout):
                    while True:
                        for code, seq, err, answer in parser.feed(await self.queue.get()):
                            if code != (op | 128) or seq != self.seq:
                                continue
                            if err:
                                message = {1:"範囲外", 2:"更新禁止状態", 3:"転送位置不一致",
                                           4:"保存領域エラー", 5:"署名不一致", 6:"破損"}.get(err, str(err))
                                raise Rejected(f"{op.name}  {message}")
                            return answer
            except Rejected:
                raise
            except (ValueError, TimeoutError):
                self.retries += 1
                await asyncio.sleep(0.55)
        raise TimeoutError(f"{op.name} 応答なし")

    async def info(self):
        s = Status(*INFO.unpack(await self.call(Op.INFO, timeout=9)))
        if s.protocol != 1 or s.total > 384032 or s.mode >= len(MODES) or s.selected >= len(MODES):
            raise ValueError("非対応の版またはサイズ")
        return s

    async def settings(self):
        return dict(zip(PARAMS, PARAM_FORMAT.unpack(await self.call(Op.READ))))

    async def signed(self, op, arg=0, body=b"", *, status=None):
        s = status or await self.info()
        if not s.keyed:
            if op != Op.ACK:
                raise Rejected("公開鍵未登録。USB から登録してください")
        else:
            body = seal(private_key(), s, op, arg, body)
        return await self.call(op, arg, body, timeout=12 if op == Op.END else 4)


async def discover(address=""):
    from bleak import BleakScanner
    found = await BleakScanner.discover(timeout=3, return_adv=True)
    candidates = [dev for dev, adv in found.values()
                  if (adv.local_name or dev.name) == "MotionLab"
                  and (not address or dev.address.lower() == address.lower())]
    if not candidates:
        raise ConnectionError("MotionLab を探索中")
    if len(candidates) != 1:
        raise ConnectionError("複数台を検出。設定で BLE アドレスを指定してください")
    return candidates[0]
