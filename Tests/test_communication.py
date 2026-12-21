"""Framing, signed messages, immutable log transfer and interrupted OTA. No radio."""
import asyncio
from dataclasses import astuple, replace
from hashlib import sha256
import struct
from types import SimpleNamespace
import zlib

import pytest
from cryptography.exceptions import InvalidSignature
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey

from App.communication import records, wire
from App.communication.wire import Op
from Tools.keygen import generate
from Tools.upload import inspect_image, transfer


def status():
    return wire.Status(2, 3, 71, 0, 0, 115200, 3, 0, 2., 0., .2, 0,
                       b"0123456789abcdef", b"x"*16, b"12345678", b"abcdefgh")


def test_frames():
    expected = bytes.fromhex("ac5a01014433221188776655030061626364d3219a")
    frame = wire.packet(Op.INFO, 0x11223344, 0x55667788, b"abc")
    assert frame == expected
    parser = wire.Parser()
    assert not list(parser.feed(b"noise" + frame[:2]))
    assert list(parser.feed(frame[2:] + frame)) == [(1, 0x11223344, 0x55667788, b"abc")]*2
    with pytest.raises(ValueError, match="CRC32"):
        list(parser.feed(frame[:-1] + b"\x00"))
    assert list(parser.feed(frame))[0][-1] == b"abc"
    with pytest.raises(ValueError):
        wire.packet(Op.DATA, 1, 0, b"x"*513)


class Client:
    is_connected = True
    services = SimpleNamespace(get_characteristic=lambda _: SimpleNamespace(properties=["write"]))

    def __init__(self):
        self.parser = wire.Parser()
        self.packets = []

    async def start_notify(self, _, callback):
        self.notify = callback

    async def write_gatt_char(self, _, part, response):
        assert response and len(part) <= 20
        await asyncio.sleep(0)
        for op, seq, arg, body in self.parser.feed(part):
            self.packets.append((op, seq, arg, body))
            if len(self.packets) == 1:
                continue  # Lost first response.
            packet = wire.packet(op | 128, seq, body=body)
            self.notify(None, packet[:1])
            self.notify(None, packet[1:])


def test_retry_reuses_signed_request_and_serializes(tmp_path, monkeypatch):
    (tmp_path / "Robot/include").mkdir(parents=True)
    fingerprint = generate(tmp_path)
    assert generate(tmp_path) == fingerprint
    monkeypatch.setattr(wire, "KEY", tmp_path / ".keys/operator.key")
    public = wire.private_key().public_key()
    assert sha256(public.public_bytes_raw()).hexdigest() == fingerprint
    assert wire.KEY.read_bytes() not in (tmp_path / "Robot/include/device_key.h").read_bytes()

    async def check():
        client = Client()
        link = wire.Link(client)
        await link.connect()
        body = wire.seal(wire.private_key(), status(), Op.SET, 0, b"x"*84)
        a, b = await asyncio.gather(link.call(Op.SET, body=body, timeout=.03),
                                    link.signed(Op.ACK, 42, status=status()))
        assert link.retries == 1 and client.packets[0] == client.packets[1]
        assert a == body and len(b) == 64
        public.verify(b, status().board + status().challenge + struct.pack("<BI", Op.ACK, 42))
        for _ in range(1025):
            client.notify(None, b"x")
        with pytest.raises(ConnectionError, match="通知欠落"):
            await link.info()
        assert link.overflows == 1

    asyncio.run(check())


def test_log_versions_and_partial_recovery(tmp_path):
    def blob(layout, mode=3):
        n = 30
        row = layout.pack(*([0]*len(layout.unpack(bytes(layout.size)))))
        return struct.pack("<8I", 100, n, 0, 0, 0, 0, mode, 1) + row*n

    assert records.unpack(blob(records.ROW), 100)[0]["schema"] == 1
    assert records.unpack(blob(records.PROGRAM_V2, 5), 100)[0]["schema"] == 2
    with pytest.raises(ValueError):
        records.unpack(blob(records.ROW), 100, 2)
    data = blob(records.ROW_V2)
    s = replace(status(), total=len(data), log_crc=zlib.crc32(data), uid=100)

    class Reader:
        offsets = []

        async def call(self, op, arg, body):
            assert op == Op.BLOCK and body == struct.pack("<I", 100)
            self.offsets.append(arg)
            if len(self.offsets) == 3:
                raise ConnectionError("disconnect")
            return data[arg:arg+512]

    link = Reader()
    with pytest.raises(ConnectionError):
        asyncio.run(records.receive(link, s, tmp_path))
    partial = records.run_base(tmp_path, s).with_suffix(".part")
    broken = bytearray(partial.read_bytes())
    broken[-1] ^= 1
    partial.write_bytes(broken)
    base, meta = asyncio.run(records.receive(link, s, tmp_path))
    assert link.offsets == [0, 512, 1024, 512, 1024, 1536]
    assert records.verify(base, records.sha(records.encode(meta))) == meta
    base.with_suffix(".csv").write_text("altered")
    with pytest.raises(ValueError):
        asyncio.run(records.receive(link, s, tmp_path))
    assert base.with_suffix(".csv").read_text() == "altered"
    with pytest.raises(ConnectionError, match="CRC32"):
        asyncio.run(records.receive(link, replace(s, log_crc=0), tmp_path / "broken"))
    assert not list((tmp_path / "broken").glob("*.json"))


@pytest.mark.parametrize("case", ["resume", "power", "offset", "timeout", "changed",
                                  "lost_end", "wrong_build", "same_boot", "occupied"])
def test_ota_staged_digest_offset_resume_and_reboot(case):
    public = b"P"*32
    data = b"WRO2350:fedcba9876543210\x00"+public+bytes(4096)
    state = {"build": inspect_image(data, public)}
    with pytest.raises(ValueError):
        inspect_image(data, b"x"*32)

    class Upload:
        s = status()
        offsets = []
        writes = []

        async def info(self):
            return self.s

        async def signed(self, op, arg=0, body=b"", *, status):
            assert status == self.s
            self.writes.append(op)
            if op == Op.START:
                assert body == sha256(data).digest() and arg == len(data)
                self.s = replace(self.s, flags=self.s.flags | 8)
            elif op == Op.DATA:
                assert len(body) <= 448 and arg == self.s.offset and body == data[arg:arg+448]
                self.offsets.append(arg)
                self.s = replace(self.s, offset=arg+len(body))
                if not arg:
                    raise ConnectionError("lost response")
            else:
                assert op == Op.END and self.s.offset == len(data)
                self.s = replace(self.s, flags=71, build=state["build"].encode(), boot=b"new boot")
                if case == "lost_end":
                    raise ConnectionError("lost END")
            return struct.pack("<I", self.s.offset)

    link = Upload()
    board = status().board.hex()
    if case == "occupied":
        link.s = replace(link.s, flags=79)
        with pytest.raises(ValueError, match="進行中"):
            asyncio.run(transfer(link, board, data, state))
        assert not link.writes
        return
    with pytest.raises(ConnectionError):
        asyncio.run(transfer(link, board, data, state))
    if case in ("power", "offset", "timeout", "changed"):
        if case == "power":
            link.s = replace(status(), boot=b"new boot")
        elif case == "offset":
            link.s = replace(link.s, offset=896)
        elif case == "timeout":
            link.s = status()
        else:
            data += b"changed"
        with pytest.raises(ValueError):
            asyncio.run(transfer(link, board, data, state))
        assert link.writes == [Op.START, Op.DATA]
        return
    if case == "lost_end":
        with pytest.raises(ConnectionError, match="lost END"):
            asyncio.run(transfer(link, board, data, state))
    else:
        assert not asyncio.run(transfer(link, board, data, state))
    assert link.offsets == list(range(0, len(data), 448))
    if case in ("wrong_build", "same_boot"):
        link.s = (replace(link.s, build=status().build) if case == "wrong_build"
                  else replace(link.s, boot=status().boot))
        with pytest.raises(ValueError, match="再起動"):
            asyncio.run(transfer(link, board, data, state))
    else:
        assert asyncio.run(transfer(link, board, data, state))
    assert link.writes.count(Op.END) == 1 and link.writes[-1] == Op.END


@pytest.mark.parametrize("corrupt", [False, True])
def test_ota_end_never_replayed_by_transport(corrupt):
    class LostReply(Client):
        async def write_gatt_char(self, _, part, response):
            for op, seq, arg, body in self.parser.feed(part):
                self.packets.append(op)
                if corrupt:
                    frame = bytearray(wire.packet(op | 128, seq))
                    frame[-1] ^= 1
                    self.notify(None, frame)

    async def check():
        client = LostReply()
        link = wire.Link(client)
        await link.connect()
        with pytest.raises(TimeoutError, match="結果不明"):
            await link.call(Op.END, body=bytes(64), timeout=.05)
        assert client.packets == [Op.END] and link.retries == 0

    asyncio.run(check())


@pytest.mark.parametrize("storage_error", [None, Op.START, Op.DATA, Op.END])
def test_ota_rotates_nonce_per_signed_data_block(monkeypatch, storage_error):
    key = Ed25519PrivateKey.generate()
    monkeypatch.setattr(wire, "private_key", lambda: key)
    public = key.public_key()
    image = b"WRO2350:fedcba9876543210\x00"+public.public_bytes_raw()+bytes(4096)
    state = {"build": inspect_image(image, public.public_bytes_raw())}

    class SignedClient(Client):
        s = status()

        async def write_gatt_char(self, _, part, response):
            for op, seq, arg, body in self.parser.feed(part):
                if op == Op.INFO:
                    reply = wire.INFO_V2.pack(*astuple(self.s))
                else:
                    msg = self.s.board + self.s.challenge + struct.pack("<BI", op, arg) + body[:-64]
                    try:
                        public.verify(body[-64:], msg)
                    except InvalidSignature:
                        self.notify(None, wire.packet(op | 128, seq, arg=5))
                        return
                    self.packets.append((op, self.s.challenge))
                    self.s = replace(self.s, challenge=len(self.packets).to_bytes(16, "little"))
                    if op == storage_error and (op != Op.DATA or arg == 448):
                        self.notify(None, wire.packet(op | 128, seq, arg=4))
                        return
                    if op == Op.START:
                        assert body[:-64] == sha256(image).digest()
                        self.s = replace(self.s, flags=self.s.flags | 8)
                    elif op == Op.DATA:
                        assert arg == self.s.offset and body[:-64] == image[arg:arg+448]
                        self.s = replace(self.s, offset=arg+len(body)-64)
                    else:
                        assert op == Op.END and self.s.offset == len(image)
                    reply = struct.pack("<I", self.s.offset)
                self.notify(None, wire.packet(op | 128, seq, body=reply))

    async def check():
        client = SignedClient()
        link = wire.Link(client)
        await link.connect()
        if storage_error is not None:
            with pytest.raises(wire.Rejected, match="保存領域エラー"):
                await transfer(link, status().board.hex(), image, state)
            ops = [op for op, _ in client.packets]
            assert ops[-1] == storage_error and link.retries == 0
            assert ops.count(Op.START) == 1
            assert ops.count(Op.END) == int(storage_error == Op.END)
            if storage_error == Op.DATA:
                assert ops == [Op.START, Op.DATA, Op.DATA] and client.s.offset == 448
            return
        assert not await transfer(link, status().board.hex(), image, state)
        assert len({nonce for _, nonce in client.packets}) == len(client.packets)
        with pytest.raises(wire.Rejected, match="署名"):
            await link.signed(Op.DATA, body=b"stale", status=status())

    asyncio.run(check())
