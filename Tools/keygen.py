"""Create one local signing key, or recover its ignored public USB build header."""
from hashlib import sha256
import os
from pathlib import Path

from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey

ROOT = Path(__file__).resolve().parents[1]


def generate(root):
    secret = root / ".keys" / "operator.key"
    header = root / "Robot" / "include" / "device_key.h"
    secret.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    if not secret.exists():
        key = Ed25519PrivateKey.generate()
        # Do not truncate or silently rotate an existing key, even with two writers.
        fd = os.open(secret, os.O_CREAT | os.O_EXCL | os.O_WRONLY | getattr(os, "O_BINARY", 0), 0o600)
        with os.fdopen(fd, "wb") as out:
            out.write(key.private_bytes_raw())
            out.flush()
            os.fsync(out.fileno())
    key = Ed25519PrivateKey.from_private_bytes(secret.read_bytes())
    public = key.public_key().public_bytes_raw()
    values = ", ".join(f"0x{b:02x}" for b in public)
    tmp = header.with_suffix(".tmp")
    tmp.write_text("#pragma once\nconstexpr uint8_t deviceKey[32] = {" + values + "};\n",
                   encoding="ascii")
    tmp.replace(header)
    return sha256(public).hexdigest()


if __name__ == "__main__":
    print("Public key SHA256", generate(ROOT))
    print("Register with a USB firmware build. Keep .keys/operator.key private.")
