"""Offline synthetic archives. No timing or hardware performance claims."""
import asyncio
import json
import shutil
import struct
import zlib

import pytest

from App import benchmark
from App.communication import records, wire
from App.session import Session, config_hash

BOARD = "0123456789abcdef"
PARAMS = dict.fromkeys(wire.PARAMS, 0.)
CONDITIONS = {"calibration": "fixture-a", "load": "none", "battery": "usb"}


def archive(root, name, uid, p999):
    firmware = str(uid)*16
    image = root / f"{name}.bin"
    image.write_bytes(bytes(4096) + f"WRO2350:{firmware}\0{name}:abcdef0123456789\0".encode())
    # The 20 ms row interval and 100 us pre-enqueue cost must NOT be
    # presented as the 1 ms control period or the all-tick aggregate.
    blob = struct.pack("<8I", uid, 6000, 0, 0, 920, 15, 0, 20) + b"".join(
        records.ROW_V2.pack(20000*i+3, *([0]*12), 100, 3, 0, 90, *([0]*6)) for i in range(6000))
    status = wire.Status(2, 0, 1, uid, len(blob), 115200, 0, 0, 0., 0., 1., 0,
                         firmware.encode(), b"a"*16, bytes.fromhex(BOARD),
                         bytes([uid])*8, log_crc=zlib.crc32(blob))
    session = Session(root, BOARD, name, conditions=CONDITIONS)
    session.start(status, PARAMS, 1)
    diag = dict(stage=3, fault=0, calibration_version=1, p999_us=p999, log_drops=0)
    session.checkpoint("RECEIVE", diagnostics=diag, received_at="2026-12-18T00:00:00Z")
    records.run_base(session.folder, status).with_suffix(".bin").write_bytes(blob)
    base, meta = asyncio.run(records.receive(None, status, session.folder, context=session.context()))
    trial = dict(run=meta["run_uuid"], stage="collect", sha256=meta["sha256"],
                 meta_sha256=records.sha(records.encode(meta)), config_sha256=meta["config_sha256"])
    session.checkpoint("COLLECTED", trials=[trial])
    return base.with_suffix(".json"), image


@pytest.fixture(scope="module")
def reference(tmp_path_factory):
    root = tmp_path_factory.mktemp("passive")
    a, sa = archive(root, "single", 1, 500)
    b, db = archive(root, "dual", 2, 399)
    return a, b, sa, db


@pytest.fixture
def pair(reference, tmp_path):
    a, b, sa, db = reference
    dest = tmp_path / b.parent.name
    shutil.copytree(b.parent, dest)
    return a, dest / b.name, sa, db


def rewrite(path, mutate):
    """Re-hash local metadata and checkpoint to test semantic checks too."""
    checkpoint = path.parent / "checkpoint.json"
    meta = json.loads(path.read_bytes())
    state = json.loads(checkpoint.read_bytes())["state"]
    mutate(meta, state)
    records.write_json(path, meta)
    state["trials"][0]["meta_sha256"] = records.sha(path.read_bytes())
    records.write_json(checkpoint, dict(state=state, sha256=records.sha(records.encode(state))))


def test_compare_offline(pair, capsys):
    a, b, sa, db = pair
    assert benchmark.main(["--single", a.as_posix(), "--dual", b.as_posix(),
                           "--single-image", str(sa), "--dual-image", str(db)]) == 0
    report = json.loads(capsys.readouterr().out)
    assert report["dual_minus_single"]["p999_us"] == -101
    assert report["source_id"] == "abcdef0123456789"
    assert report["single"]["all_ticks"]["max_exec_us"] == 920
    assert report["single"]["sampled"]["span_us"] == 119980000
    assert report["nominal_period_us"] == 1000 and report["nominal_ticks"] == 120000
    assert report["dual"]["image_sha256"] == records.sha(db.read_bytes())
    assert "all_tick_period_jitter_us" in report["unavailable"]


def test_missing_diagnostics_do_not_use_sampled_rows(pair):
    rewrite(pair[1], lambda m, s: m["diagnostics"].pop("p999_us"))
    report = benchmark.compare(*pair)
    assert report["dual"]["meets_targets"] is None
    assert report["dual"]["missing"] == ["p999_us"]
    assert report["dual_minus_single"]["p999_us"] is None


def test_fails_target_not_integrity(pair):
    rewrite(pair[1], lambda m, s: m["diagnostics"].update(p999_us=501))
    assert benchmark.compare(*pair)["dual"]["meets_targets"] is False


@pytest.mark.parametrize("ext", [".json", ".csv", ".bin"])
def test_damaged_source(pair, ext):
    with pair[1].with_suffix(ext).open("ab") as f:
        f.write(b" ")
    with pytest.raises(ValueError):
        benchmark.compare(*pair)


def test_wrong_binary(pair):
    a, b, sa, db = pair
    with pytest.raises(ValueError, match="ビルド"):
        benchmark.compare(a, b, db, sa)
    with pytest.raises(ValueError, match="同一"):
        benchmark.compare(a, b, sa, sa)


def test_swapped_archives_with_matching_images(pair):
    a, b, sa, db = pair
    with pytest.raises(ValueError, match="コア構成"):
        benchmark.compare(b, a, db, sa)


@pytest.mark.parametrize("suffix", [
    b"", b"dual:abcdef0123456789", b"single:abcdef0123456789\0",
    b"dual:abcdef0123456780\0", b"dual:abcdef0123456789\0WRO2350:2222222222222222\0",
])
def test_incompatible_build_metadata(pair, tmp_path, suffix):
    a, b, sa, db = pair
    image = tmp_path / "other.bin"
    image.write_bytes(db.read_bytes().split(b"dual:")[0] + suffix)
    with pytest.raises(ValueError, match="ソース ID|コア構成"):
        benchmark.compare(a, b, sa, image)


def test_incompatible_settings(pair):
    def change(m, s):
        params = PARAMS | {"track": 180.}
        m["params"] = s["baseline"] = params
        m["config_sha256"] = s["trials"][0]["config_sha256"] = config_hash(params)
    rewrite(pair[1], change)
    with pytest.raises(ValueError, match="機体・設定"):
        benchmark.compare(*pair)


@pytest.mark.parametrize("change", [
    lambda m, s: m.update(max_exec_us=500),
    lambda m, s: m.update(stride=1),
    lambda m, s: m.update(device_crc32=0),
    lambda m, s: m.update(board="0011223344556677"),
    lambda m, s: m["diagnostics"].update(p999_us=930),
    lambda m, s: m["diagnostics"].update(log_drops=1),
    lambda m, s: (m.update(conditions={"load": "b"}), s["contract"].update(conditions={"load": "b"})),
    lambda m, s: (m.update(conditions={}), s["contract"].update(conditions={})),
])
def test_invalid_or_mismatched_pair(pair, change):
    rewrite(pair[1], change)
    with pytest.raises(ValueError):
        benchmark.compare(*pair)
