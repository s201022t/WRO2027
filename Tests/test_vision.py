"""Synthetic measurement inputs. No motor dynamics or webcam required."""
import json
import os
from xml.etree import ElementTree as ET

import cv2 as cv
import numpy as np
import pytest

from App.vision.calibration import (ANCHORS, Calibration, Checkerboard, Detector, Lens,
                                    Mount, Pose, dictionary, templates)
from App.vision.measure import Recorder, _metrics


def scene():
    lens = Lens((1920, 1080), [[1650, 0, 960], [0, 1670, 540], [0, 0, 1]],
                [.045, -.1, .001, -.002, .04], .18)
    mount = Mount(1400, 800, 125, 56, 12, 17, 90)
    k, dist = np.array(lens.k, float), np.array(lens.dist)
    rv, tv = np.array([.12, -.08, .04]), np.array([-690., -400., 1750.])

    def corners(center, z):
        square = np.array([[-28, -28], [28, -28], [28, 28], [-28, 28]], float)
        xyz = np.column_stack((square+center, np.full(4, z)))
        return cv.projectPoints(xyz, rv, tv, k, dist)[0][:, 0]

    tags = {i: corners(p, 0) for i, p in zip(ANCHORS, mount.rectangle())}
    # Tag points up, robot points left, so offset is (-12, -17).
    tags[0] = corners([1150, 550], -mount.elevation)
    return lens, mount, tags


def checked():
    lens, mount, tags = scene()
    cal = Calibration.fit(lens, mount, tags)
    cal = cal.check(cal.locate(tags), 1162, 567, 180)
    return cal.check(Pose(400, 100, 0, 1, .5, .6), 400, 100, 0)


def test_checkers_and_markers(tmp_path):
    templates(tmp_path)
    assert ET.parse(tmp_path / "tags.svg").getroot().get("width") == "210mm"
    marker = cv.aruco.generateImageMarker(dictionary(), 0, 128)
    marker = np.pad(marker, 32, constant_values=255)
    detector = Detector()
    assert set(detector.detect(marker)) == {0}
    assert not detector.detect(np.hstack([marker, marker]))
    assert not detector.detect(np.zeros_like(marker))
    board = Checkerboard()
    with pytest.raises(ValueError):
        board.fit()
    with pytest.raises(ValueError):
        board.add(np.zeros_like(marker))
    squares = np.indices((7, 10)).sum(0) % 2
    grid = np.pad(np.kron(squares, np.ones((44, 44), np.uint8)) * 255,
                  60, constant_values=255).astype("uint8")
    board.add(grid)
    with pytest.raises(ValueError):
        board.add(grid)


def test_lens_fit():
    lens, _, _ = scene()
    board = Checkerboard()
    board.size = lens.size
    obj = np.zeros((54, 3), np.float32)
    obj[:, :2] = np.mgrid[:9, :6].T.reshape(-1, 2)
    for i in range(12):
        p, _ = cv.projectPoints(obj, np.array([.1*i-.5, .4*np.sin(i), .05*i]),
                                np.array([-5.+np.cos(i), -2.-np.sin(i), 17.+i]),
                                np.array(lens.k, float), np.array(lens.dist))
        board.views.append(p)
    result = board.fit()
    np.testing.assert_allclose(result.k, lens.k, atol=.1)


def test_elevation_offset_distortion_and_validation(tmp_path):
    lens, mount, tags = scene()
    cal = Calibration.fit(lens, mount, tags)
    p = cal.locate(tags)
    np.testing.assert_allclose([p.x, p.y, abs(p.deg)], [1162, 567, 180], atol=1e-4)
    assert not cal.verified
    c = checked()
    assert c.verified
    assert not c.check(p, 1100, 567, 180).verified
    path = tmp_path / "camera.json"
    path.write_text(c.encode(), "utf-8")
    restored = Calibration.load(path)
    assert restored.token == c.token and restored.verified
    with pytest.raises(ValueError):
        cal.locate({})
    with pytest.raises(ValueError):
        cal.locate({0: tags[0], 11: tags[11]})
    with pytest.raises(ValueError):
        cal.locate({**tags, 13: tags[13]+5})
    with pytest.raises(ValueError):
        Calibration.fit(lens, mount, {**tags, 11: tags[12]})
    with pytest.raises(ValueError):
        Lens(lens.size, lens.k, lens.dist, 2.)
    with pytest.raises(ValueError):
        Mount(1000, 1000, -10, 56)


def frames(sign=1):
    # Prescribed samples, constant start/end, one overshoot and 2 mm lateral drift.
    for i in range(61):
        t = i/30
        d = np.interp(t, [0, .25, 1.25, 1.4, 2], [0, 0, 104, 100, 100])
        yield t, Pose(200+sign*d, 100+d*.02, 0., .9, .5, .4), ""


@pytest.mark.parametrize("sign", [1, -1])
def test_record_and_compare(sign, tmp_path):
    rec = Recorder()
    assert not rec.finish(tmp_path / "none", 123, 10)["valid"]
    rec.configure(checked())
    for t, p, _ in frames(sign):
        rec.append(123+t, p if t != .5 else None)
    base = tmp_path / "test"
    meta = dict(id=73, count=2001, params=dict(mmL=.1, mmR=-.1, track=170), fault=0, miss=0)
    base.with_suffix(".json").write_text(json.dumps(meta))
    u = np.arange(2001)
    enc = np.interp(u, [0, 250, 1250, 2000], [0, 0, 1020, 1020])*sign
    np.savetxt(base.with_suffix(".csv"), np.c_[u*1000, enc, -enc, u*.001], delimiter=",",
               header="us,left,right,yaw_deg", comments="")
    data = rec.finish(base, 123, 12, sign*98, 0.)
    assert data["valid"], data
    assert data["distance_error_mm"] == pytest.approx(sign*2)
    assert data["lateral_mm"] == pytest.approx(2.)
    assert data["rebound_mm"] > 2 and data["overshoot_mm"] > 4
    assert data["apparent_slip"] == pytest.approx(2/102)
    assert data["gyro_delta_deg"] == pytest.approx(2.)
    assert 1.25 <= data["settle_s"] <= 1.5
    assert len(base.with_suffix(".vision.csv").read_text().splitlines()) == 62
    assert json.loads(base.with_suffix(".vision.json").read_text("utf8"))["valid"]
    assert rec.finish(base, 123, 12, sign*98, 0.) == data


def test_wrap_and_loss():
    trace = []
    for t, p, reason in frames():
        angle = (170 + p.x-200 + 180) % 360 - 180
        trace.append((t, Pose(10, 10, angle, .9, .5, .4), reason))
    result, _ = _metrics(trace, 2., 0., 90., 10.)
    assert result["angle_deg"] == pytest.approx(100.)
    assert result["angle_error_deg"] == pytest.approx(10.)
    assert result["distance_mm"] == pytest.approx(0.)
    for bad in ([], trace[:30], trace[1:]+trace[:1], trace[:15]+trace[19:],
                [(t, trace[0][1], "") for t, _, _ in trace],
                trace[:-1]+[(2., trace[0][1], "")]):
        with pytest.raises(ValueError):
            _metrics(bad, 2., 0., 90., 10.)
    with pytest.raises(ValueError):
        _metrics(trace, 2., 0., 90., 101.)


def test_no_camera(monkeypatch, tmp_path):
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication
    from App.vision.panel import CameraPanel
    app = QApplication.instance() or QApplication([])

    class Missing:
        released = False

        def isOpened(self):
            return False

        def release(self):
            self.released = True

    missing = Missing()
    monkeypatch.setattr(cv, "VideoCapture", lambda index: missing)
    panel = CameraPanel(folder=tmp_path)
    panel.toggle()
    panel.capture.worker.join(2)
    panel.update_view()
    app.processEvents()
    assert missing.released
    assert "開けません" in panel.status.text() and panel.index.isEnabled()
    panel.shutdown()
    panel.close()

