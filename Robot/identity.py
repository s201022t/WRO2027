"""PlatformIO build fingerprint, also scanned by the BLE uploader."""
Import("env")
from hashlib import sha256
from pathlib import Path
root = Path(env["PROJECT_DIR"])
digest = sha256()
def source(path):
    """Ignore checkout line endings, keep binary data and relative names intact."""
    data = path.read_bytes()
    if path.suffix in (".cpp", ".h", ".hpp", ".c", ".ino", ".ini", ".py"):
        data = data.replace(b"\r\n", b"\n")
    digest.update(path.relative_to(root).as_posix().encode() + b"\0")
    digest.update(len(data).to_bytes(8, "little"))
    digest.update(data)

for folder in ("include", "src", "lib", "config"):
    for path in sorted((root / folder).rglob("*")):
        if path.is_file():
            source(path)
source(root / "platformio.ini")
source(root / "identity.py")
source_id = digest.hexdigest()[:16]
digest.update(str(env.GetProjectOption("build_flags")).encode())
env.Append(CPPDEFINES=[("MOTION_BUILD", digest.hexdigest()[:16]), ("MOTION_SOURCE", source_id)])
