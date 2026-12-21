"""Upload a keyed Robot binary via the BLE bridge, then check the rebooted build."""
import argparse
import asyncio
import hashlib
import os
from pathlib import Path
import re
import struct
import sys

if __package__ in ("", None):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from App.communication import wire
from App.communication.wire import Flag, Op
from App.session import owner, require


def inspect_image(data, public):
    identities = set(re.findall(rb"WRO2350:([0-9a-f]{16})\x00", data))
    require(4096 <= len(data) <= 900*1024 and len(identities) == 1 and public in data,
            "Robot バイナリの長さ・ビルド ID・登録公開鍵を確認してください")
    return identities.pop().decode("ascii")


async def identify(link, board):
    status = await link.info()
    require(status.protocol == 2 and status.board.hex() == board and status.keyed,
            "機体 ID・版または公開鍵の登録が一致しません")
    require(not status.uid and not status.flags & Flag.FAILED and status.flags & Flag.MOUNTED,
            "保留ログ・異常状態・Flash を確認してください")
    return status


async def transfer(link, board, image, state):
    """Re-sign START with the same digest on reconnect. The MCU owns the offset."""
    s = await identify(link, board)
    if s.firmware == state["build"]:
        if "boot" in state:
            require(state.get("finishing") and s.boot != state["boot"],
                    "更新終了と再起動を確認できません")
        require(s.ready, "更新後に READY を確認できません")
        return True
    if state.get("finishing"):
        require(s.boot == state["boot"], "再起動後のビルドが異なります。USB 復旧を確認してください")
        # END may have committed immediately before disconnect. Never replay
        # END or reflash the old boot while it could still be rebooting.
        raise ConnectionError("再起動後のビルド確認待ち")
    require(s.flags & Flag.READY, "停止・初期化後に更新してください")
    digest = hashlib.sha256(image).digest()
    if "boot" not in state:
        require(not s.flags & Flag.UPDATING and not s.offset,
                "別の更新が進行中です。停止を確認してください")
        state.update(boot=s.boot, source=s.firmware, digest=digest, positions=(0,))
    require((s.boot, s.firmware, digest) == (state["boot"], state["source"], state["digest"]),
            "転送中に起動・ファームウェア・画像が変わりました")
    # A lost DATA reply leaves just two possible offsets, before or after that block.
    require(s.offset in state["positions"] and
            (s.flags & Flag.UPDATING or not s.offset and state["positions"] == (0,)),
            "転送位置または更新状態が変わりました")
    ready = await link.signed(Op.START, len(image), digest, status=s)
    require(len(ready) == 4, "START 応答長不一致")
    offset, = struct.unpack("<I", ready)
    require(offset == s.offset, "転送位置不一致")
    state["positions"] = (offset,)
    while True:
        status = await identify(link, board)
        require(status.boot == s.boot and status.firmware == s.firmware and
                status.offset == offset and status.flags & Flag.UPDATING and status.flags & Flag.READY,
                "OTA セッションが変わりました")
        if offset == len(image):
            state["finishing"] = True
            await link.signed(Op.END, status=status)
            return False
        part = image[offset:offset+448]  # 64-byte Ed25519 signature inside the 512-byte body.
        state["positions"] = (offset, offset+len(part))
        reply = await link.signed(Op.DATA, offset, part, status=status)
        offset += len(part)
        require(reply == struct.pack("<I", offset), "DATA 読戻し位置不一致")
        state["positions"] = (offset,)


async def upload(args):
    require(re.fullmatch("[0-9a-f]{16}", args.board), "--board または MOTION_BOARD を指定してください")
    image = args.binary.read_bytes()
    public = wire.private_key().public_key().public_bytes_raw()
    state = {"build": inspect_image(image, public)}
    with owner(wire.ROOT / "Logs" / args.board):
        for retry in range(6):
            try:
                async with wire.connect(args.address) as link:
                    if await transfer(link, args.board, image, state):
                        print("READY", args.board, state["build"])
                        return
            except (ConnectionError, TimeoutError) as exc:
                print(f"OTA 再照合 {retry+1}/6 {exc}")
            await asyncio.sleep(2)
    raise ValueError("更新後の起動を確認できません。機体を点検し必要なら USB で復旧してください")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--board", default=os.getenv("MOTION_BOARD", ""), type=str.lower)
    parser.add_argument("--address", default=os.getenv("MOTION_ADDRESS", ""))
    try:
        asyncio.run(upload(parser.parse_args()))
    except (ValueError, OSError) as error:
        parser.exit(2, f"OTA 中断 {error}\n")
