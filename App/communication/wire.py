"""MOTION v1 framing, v1/v2 status. All fields including CRC32 are little endian."""
import asyncio
from contextlib import asynccontextmanager
from dataclasses import dataclass
from enum import IntEnum, IntFlag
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
INFO_V2 = struct.Struct(INFO.format + "8s4I")
DIAGNOSTICS = struct.Struct("<6I3f2I")
DIAGNOSTIC_FIELDS = ("stage fault ready_ms calibration_ms calibration_retries calibration_version "
                     "bias_dps variance_dps2 drift_dps log_drops p999_us").split()
PARAMS = ("mmL mmR track ksL kvL kaL kpL kiL ksR kvR kaR kpR kiR "
          "posGain yawGain rateGain cap mmTol degTol speedTol rateTol").split()
PARAM_FORMAT = struct.Struct("<21f")
MODES = ["Passive", "Ramp", "Step", "Track", "AutoFF", "Program"]


class Op(IntEnum):
    # START, DATA, END, ABORT are firmware staging operations only.
    INFO, BLOCK, ACK, READ, SET, SAVE, UNDO, DEFAULTS, PLAN, START, DATA, END, ABORT, SNAPSHOT = range(1, 15)
    DIAGNOSTICS = 15


class Flag(IntFlag):
    READY = 1
    MOUNTED = 2
    KEYED = 4
    UPDATING = 8
    PROVED = 16
    FAILED = 32
    ENABLED = 64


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
    boot: bytes = b""
    generation: int = 0
    stored_crc: int = 0
    log_crc: int = 0
    acknowledged: int = 0

    @property
    def firmware(self):
        return self.build.decode("ascii")

    @property
    def keyed(self):
        return bool(self.flags & Flag.KEYED)

    @property
    def ready(self):
        return bool(self.flags & Flag.READY) and not self.flags & (Flag.UPDATING | Flag.FAILED)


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
    if set(values) != set(PARAMS):
        raise ValueError("全21係数が必要です")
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
        self.overflows = 0
        self.lock = asyncio.Lock()
        self.response = False

    async def connect(self):
        def notify(_, data):
            try:
                self.queue.put_nowait(bytes(data))
            except asyncio.QueueFull:
                self.overflows += 1
        await self.client.start_notify(TX, notify)
        ch = self.client.services.get_characteristic(RX)
        if ch is None:
            raise ConnectionError("UART RX がありません")
        self.response = "write" in ch.properties
        if not self.response:
            self.chunk = max(20, min(244, ch.max_write_without_response_size))

    def _check(self):
        if self.overflows:
            raise ConnectionError(f"通知欠落 {self.overflows} 件。再接続が必要です")
        if not self.client.is_connected:
            raise ConnectionError("BLE 切断")

    async def call(self, op, arg=0, body=b"", *, timeout=2.5):
        async with self.lock:
            return await self._call(op, arg, body, timeout=timeout)

    async def _call(self, op, arg=0, body=b"", *, timeout):
        # Retries must be byte-identical, including seq and signature. The
        # device caches the last response before returning it to the bridge.
        self.seq = (self.seq + 1) & 0xffffffff
        frame = packet(op, self.seq, arg, body)
        for attempt in range(4):
            self._check()
            parser = Parser()
            while not self.queue.empty():
                self.queue.get_nowait()
            try:
                async with asyncio.timeout(timeout):
                    for i in range(0, len(frame), self.chunk):
                        part = frame[i:i+self.chunk]
                        await self.client.write_gatt_char(RX, part, response=self.response)
                        if not self.response:
                            await asyncio.sleep(len(part)*10/115200)
                        self._check()
                    while True:
                        data = await self.queue.get()
                        self._check()
                        for code, seq, err, answer in parser.feed(data):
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
                # END can commit the image and reboot before its reply arrives.
                # The uploader must reconnect and inspect INFO, never replay END.
                if op == Op.END:
                    raise TimeoutError("END の結果不明。再起動後の版を照合してください") from None
                if attempt < 3:
                    self.retries += 1
                    await asyncio.sleep(0.55)  # MCU discards partial frames after 500 ms.
        raise TimeoutError(f"{op.name} 応答なし")

    async def info(self):
        async with self.lock:
            return await self._info()

    async def _info(self):
        payload = await self._call(Op.INFO, timeout=9)
        fmt = {INFO.size: INFO, INFO_V2.size: INFO_V2}.get(len(payload))
        if fmt is None:
            raise ValueError("INFO 長不一致")
        s = Status(*fmt.unpack(payload))
        if (s.protocol != (2 if fmt is INFO_V2 else 1)
                or s.total > (448032 if s.protocol == 2 else 384032)
                or bool(s.uid) != bool(s.total) or (s.uid and s.total < 32)
                or s.mode >= len(MODES) or s.selected >= len(MODES)
                or not all(map(math.isfinite, (s.angle, s.distance, s.duration)))):
            raise ValueError("非対応の版またはサイズ")
        return s

    async def settings(self):
        raw = await self.call(Op.READ)
        if len(raw) != PARAM_FORMAT.size:
            raise ValueError("READ 長不一致")
        values = dict(zip(PARAMS, PARAM_FORMAT.unpack(raw)))
        pack_settings(values)
        return values

    async def diagnostics(self):
        raw = await self.call(Op.DIAGNOSTICS)
        if len(raw) != DIAGNOSTICS.size:
            raise ValueError("DIAGNOSTICS 長不一致")
        return dict(zip(DIAGNOSTIC_FIELDS, DIAGNOSTICS.unpack(raw)))

    async def signed(self, op, arg=0, body=b"", *, status=None):
        async with self.lock:
            s = status or await self._info()
            if not s.keyed:
                if op != Op.ACK:
                    raise Rejected("公開鍵未登録。USB から登録してください")
            else:
                body = seal(private_key(), s, op, arg, body)
            return await self._call(op, arg, body, timeout=12 if op == Op.END else 4)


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


@asynccontextmanager
async def connect(address=""):
    from bleak import BleakClient
    from bleak.exc import BleakError
    try:
        async with BleakClient(await discover(address), timeout=12) as client:
            link = Link(client)
            await link.connect()
            yield link
    except BleakError as exc:
        raise ConnectionError(str(exc)) from exc
