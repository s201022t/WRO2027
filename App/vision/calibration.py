"""AprilTag 36h11. Field +X right, +Y down, +Z into the floor, mm."""
from __future__ import annotations

from dataclasses import asdict, dataclass, replace
from hashlib import sha256
import json
import math
from pathlib import Path

import cv2 as cv
import numpy as np


ANCHORS = (10, 11, 12, 13)  # clockwise from top left
PATTERN = (9, 6)  # interior checkerboard intersections


def dictionary():
    return cv.aruco.getPredefinedDictionary(cv.aruco.DICT_APRILTAG_36h11)


class Detector:
    def __init__(self):
        options = cv.aruco.DetectorParameters()
        options.cornerRefinementMethod = cv.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv.aruco.ArucoDetector(dictionary(), options)

    def detect(self, image):
        corners, ids, _ = self.detector.detectMarkers(image)
        if ids is None:
            return {}
        # Two copies of an ID make attribution ambiguous.
        return {int(i): pts[0].astype(float) for i, pts in zip(ids.ravel(), corners)
                if np.count_nonzero(ids == i) == 1}


def templates(folder: Path):
    """A4 print masters. No image files or network connection needed."""
    folder.mkdir(parents=True, exist_ok=True)
    page = '<svg xmlns="http://www.w3.org/2000/svg" width="210mm" height="297mm" viewBox="0 0 210 297">'
    page += '<rect width="210" height="297" fill="white"/>'
    markers = board = page
    for i, tag in enumerate((0, *ANCHORS)):
        x, y = 25 + 100 * (i % 2), 15 + 95 * (i // 2)
        grid = cv.aruco.generateImageMarker(dictionary(), tag, 8)
        for v, u in np.argwhere(grid == 0):
            markers += f'<rect x="{x+u*7}" y="{y+v*7}" width="7" height="7"/>'
        markers += f'<text x="{x}" y="{y+71}" font-size="5">ID {tag} / 56 mm</text>'
    for j in range(7):
        for i in range(10):
            if (i+j) % 2 == 0:
                board += f'<rect x="{15+i*18}" y="{70+j*18}" width="18" height="18"/>'
    board += '<text x="15" y="214" font-size="5">9 x 6 / 18 mm</text>'
    for name, data in (("tags.svg", markers), ("grid.svg", board)):
        (folder / name).write_text(data + "</svg>", encoding="utf-8")


@dataclass(frozen=True)
class Mount:
    width: float        # anchor center spacing in mm
    height: float
    elevation: float    # robot tag plane above anchor plane
    marker: float       # black border to black border
    forward: float = 0  # robot center to tag center
    right: float = 0
    rotation: float = 0  # clockwise tag heading relative to robot

    def __post_init__(self):
        if (not np.isfinite(list(asdict(self).values())).all() or
                min(self.width, self.height, self.marker) <= 0 or self.elevation < 0):
            raise ValueError("基準間隔・高さ・タグ寸法を確認してください")

    def rectangle(self):
        return np.array([[0, 0], [self.width, 0], [self.width, self.height], [0, self.height]], float)


@dataclass(frozen=True)
class Lens:
    size: tuple[int, int]
    k: list
    dist: list
    rms_px: float

    def __post_init__(self):
        if (np.shape(self.k) != (3, 3) or len(self.size) != 2 or min(self.size) <= 0 or
                self.k[0][0] <= 0 or self.k[1][1] <= 0 or len(self.dist) != 5 or
                not np.isfinite([*np.ravel(self.k), *self.dist]).all() or not 0 <= self.rms_px <= 1):
            raise ValueError("レンズ校正不良。異なる姿勢・画面位置で撮り直してください")

    def correct(self, pts):
        k = np.array(self.k, float)
        return cv.undistortPoints(np.array(pts, float).reshape(-1, 1, 2), k,
                                  np.array(self.dist, float), P=k).reshape(-1, 2)


class Checkerboard:
    def __init__(self):
        self.views = []
        self.size = None

    def add(self, gray):
        if self.size and self.size != gray.shape[::-1]:
            raise ValueError("校正中に解像度が変わりました")
        found, points = cv.findChessboardCornersSB(gray, PATTERN)
        if not found:
            raise ValueError("9 × 6 内角を検出できません")
        if any(np.linalg.norm(p - points, axis=2).mean() < 12 for p in self.views):
            raise ValueError("校正板の位置と傾きを変えてください")
        self.size = gray.shape[::-1]
        self.views.append(points)

    def fit(self):
        if len(self.views) < 10:
            raise ValueError("異なる姿勢で 10 枚以上必要です")
        obj = np.zeros((np.prod(PATTERN), 3), np.float32)
        obj[:, :2] = np.mgrid[:PATTERN[0], :PATTERN[1]].T.reshape(-1, 2)
        rms, k, dist, _, _ = cv.calibrateCamera([obj] * len(self.views), self.views, self.size,
                                                None, None)
        return Lens(self.size, k.tolist(), dist.ravel().tolist(), rms)


def anchor_center(lens: Lens, corners):
    # Perspective preserves the diagonal intersection, not the corner mean.
    a, b, c, d = np.column_stack((lens.correct(corners), np.ones(4)))
    p = np.cross(np.cross(a, c), np.cross(b, d))
    if abs(p[2]) < 1e-8:
        raise ValueError("基準タグの退化")
    return p[:2] / p[2]


def wrap(a):
    return (a + 180) % 360 - 180


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    deg: float
    confidence: float
    uncertainty_mm: float
    uncertainty_deg: float


@dataclass(frozen=True)
class Calibration:
    lens: Lens
    mount: Mount
    inverse: list       # undistorted pixel -> elevated tag plane
    anchors: list       # undistorted reference centers in pixels
    rms_px: float
    checks: tuple = ()  # surveyed x/y, center residual mm, angle residual deg

    @classmethod
    def fit(cls, lens: Lens, mount: Mount, tags: dict):
        if not all(i in tags for i in ANCHORS):
            raise ValueError("基準タグ 10・11・12・13 をすべて写してください")
        px = np.array([anchor_center(lens, tags[i]) for i in ANCHORS])
        contour = px.astype("float32")
        if not cv.isContourConvex(contour) or cv.contourArea(contour, oriented=True) < 1000:
            raise ValueError("基準タグの配置順・間隔を確認してください")
        world = np.column_stack((mount.rectangle(), np.zeros(4)))
        k = np.array(lens.k, float)
        ok, rv, tv = cv.solvePnP(world, px, k, None)
        if not ok:
            raise ValueError("フィールド姿勢を推定できません")
        r = cv.Rodrigues(rv)[0]
        error = cv.projectPoints(world, rv, tv, k, None)[0].reshape(4, 2) - px
        rms = float(np.sqrt(np.mean(np.sum(error**2, axis=1))))
        # The camera center must be above the marker, all raised corners in view.
        shift = tv.ravel() - mount.elevation * r[:, 2]
        if (not 0 <= rms <= 2 or (r.T @ tv)[2, 0] <= mount.elevation or
                np.min(world @ r[2] + shift[2]) <= 0):
            raise ValueError("高さ・基準間隔またはレンズ校正を確認してください")
        h = k @ np.column_stack((r[:, :2], shift))
        return cls(lens, mount, np.linalg.inv(h).tolist(), px.tolist(), rms)

    def locate(self, tags: dict) -> Pose:
        m = self.mount
        if 0 not in tags:
            raise ValueError("機体タグ未検出")
        drift = [np.linalg.norm(anchor_center(self.lens, tags[i]) - p)
                 for i, p in zip(ANCHORS, self.anchors) if i in tags]
        if len(drift) < 2 or max(drift) > 2:
            raise ValueError("基準タグ不足またはカメラ位置ずれ")
        px = self.lens.correct(tags[0])
        edge_px = np.min(np.linalg.norm(np.roll(px, -1, axis=0) - px, axis=1))
        pts = cv.perspectiveTransform(px[None], np.array(self.inverse, float))[0]
        center = pts.mean(axis=0)
        if not (0 <= center[0] <= m.width and 0 <= center[1] <= m.height):
            raise ValueError("計測範囲外")
        # Heading is from bottom edge midpoint toward top edge midpoint.
        u = pts[0] + pts[1] - pts[2] - pts[3]
        a = math.atan2(u[1], u[0])
        f = np.array([math.cos(a), math.sin(a)])
        right = np.array([-f[1], f[0]])
        edges = np.roll(pts, -1, axis=0) - pts
        ideal = np.array([right, -f, -right, f])
        residual = np.max(np.linalg.norm(edges / m.marker - ideal, axis=1))
        if edge_px < 20 or not residual < .12:
            raise ValueError("機体タグの解像度・寸法・傾きを確認してください")
        heading = wrap(math.degrees(a) - m.rotation)
        theta = math.radians(heading)
        x, y = center - np.array([math.cos(theta), math.sin(theta)]) * m.forward
        x, y = (x + math.sin(theta)*m.right, y - math.cos(theta)*m.right)
        # Engineering indicators, not a statistical confidence interval.
        err = max(.5, self.rms_px, self.lens.rms_px, max(drift)) * m.marker / edge_px
        ang = math.degrees(math.atan2(2 * err, m.marker))
        err += math.radians(ang) * math.hypot(m.forward, m.right)
        score = min(1, edge_px / 60) * (1 - residual / .12) * (1 - max(drift) / 4)
        return Pose(float(x), float(y), heading, float(score),
                    float(max([err] + [c[2] for c in self.checks])),
                    float(max([ang] + [c[3] for c in self.checks])))

    def check(self, p: Pose, x, y, deg):
        if not (0 <= x <= self.mount.width and 0 <= y <= self.mount.height and math.isfinite(deg)):
            raise ValueError("検証点の座標を確認してください")
        record = (x, y, math.hypot(x-p.x, y-p.y), abs(wrap(deg-p.deg)))
        return replace(self, checks=(*self.checks, record))

    @property
    def verified(self):
        return (any(math.hypot(a[0]-b[0], a[1]-b[1]) >= .25 * max(self.mount.width, self.mount.height)
                    for a in self.checks for b in self.checks) and
                all(0 <= c[2] <= 5 and 0 <= c[3] <= 3 for c in self.checks))

    def encode(self):
        return json.dumps(asdict(self), sort_keys=True, allow_nan=False)

    @property
    def token(self):
        return sha256(self.encode().encode()).hexdigest()[:20]

    @classmethod
    def load(cls, path: Path):
        data = json.loads(path.read_text(encoding="utf-8"))
        h, pts = np.array(data["inverse"]), np.array(data["anchors"])
        if (h.shape != (3, 3) or pts.shape != (4, 2) or not np.isfinite(h).all() or
                not np.isfinite(pts).all() or abs(np.linalg.det(h)) < 1e-18 or
                not 0 <= data["rms_px"] <= 2 or
                any(len(c) != 4 or not np.isfinite(c).all() for c in data["checks"])):
            raise ValueError("校正ファイルが不正です")
        data["lens"] = Lens(**data["lens"])
        data["mount"] = Mount(**data["mount"])
        return cls(**data)

