"""PlatformIO build fingerprint, also scanned by the BLE uploader."""
Import("env")
from hashlib import sha256
from pathlib import Path
root = Path(env["PROJECT_DIR"])
digest = sha256()
for folder in ("include", "src", "lib", "config"):
    for path in sorted((root / folder).rglob("*")):
        if path.is_file():
            digest.update(path.relative_to(root).as_posix().encode())
            digest.update(path.read_bytes())
digest.update((root / "platformio.ini").read_bytes())
env.Append(CPPDEFINES=[("MOTION_BUILD", digest.hexdigest()[:16])])
