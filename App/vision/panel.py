"""Camera controls. Only the GUI timer reads snapshots from the capture worker."""
from __future__ import annotations

from dataclasses import astuple
from pathlib import Path
from queue import Empty, SimpleQueue
from threading import Event, Thread
import time

import cv2 as cv
from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import (QApplication, QDoubleSpinBox, QFormLayout, QHBoxLayout,
                               QLabel, QPushButton, QSizePolicy, QSpinBox, QTabWidget,
                               QVBoxLayout, QWidget)

from .calibration import Calibration, Checkerboard, Detector, Mount, templates
from .measure import Recorder


class Capture:
    def __init__(self, index, folder, recorder):
        self.index = index
        self.folder = Path(folder)
        self.path = self.folder / f"camera-{index}.json"
        self.recorder = recorder
        self.recorder.configure(None)
        self.board = Checkerboard()
        self.lens = self.calibration = None
        self.note = ""
        self.state = "カメラを接続中…"
        self.preview = None
        self.commands = SimpleQueue()
        self.stop = Event()
        self.worker = Thread(target=self.run, daemon=True, name="camera")

    def load(self, size):
        if self.path.exists():
            try:
                calibration = Calibration.load(self.path)
                if tuple(calibration.lens.size) != size:
                    raise ValueError("解像度が変わりました")
                self.lens = calibration.lens
                self.calibration = calibration
                self.recorder.configure(calibration)
                self.note = "保存済みの校正を読み込みました"
            except (OSError, ValueError, TypeError, KeyError, IndexError):
                self.note = "校正を読み込めません。レンズから再設定してください"

    def save(self, calibration):
        self.folder.mkdir(parents=True, exist_ok=True)
        temp = self.path.with_suffix(".json.tmp")
        temp.write_text(calibration.encode(), encoding="utf-8")
        temp.replace(self.path)
        self.calibration = calibration
        self.recorder.configure(calibration)

    def command(self, gray, tags):
        try:
            action, args = self.commands.get_nowait()
        except Empty:
            return
        if action == "grid":
            self.board.add(gray)
            self.note = f"校正板　{len(self.board.views)} 枚を取得"
        elif action == "reset":
            self.board = Checkerboard()
            self.note = "校正板の撮影をやり直します"
        elif action == "lens":
            self.lens = self.board.fit()
            self.calibration = None
            self.recorder.configure(None)
            self.note = f"レンズ RMS　{self.lens.rms_px:.2f} px　次にフィールドを校正"
        elif action == "field":
            if not self.lens:
                raise ValueError("先にレンズを校正してください")
            self.save(Calibration.fit(self.lens, Mount(*args), tags))
            self.note = f"基準 RMS　{self.calibration.rms_px:.2f} px　次に検証点を測定"
        elif action == "check":
            c = self.calibration
            if not c:
                raise ValueError("先にフィールドを校正してください")
            self.save(c.check(c.locate(tags), *args))
            _, _, err, angle = self.calibration.checks[-1]
            self.note = f"検証誤差　{err:.2f} mm  /  {angle:.2f}°"
            if err > 5 or angle > 3:
                self.note += "　基準超過。再校正してください"

    def run(self):
        video = None
        try:
            video = cv.VideoCapture(self.index)
            if not video.isOpened():
                raise ValueError("カメラを開けません。番号・権限・他アプリの使用状況を確認してください")
            video.set(cv.CAP_PROP_FRAME_WIDTH, 1920)
            video.set(cv.CAP_PROP_FRAME_HEIGHT, 1080)
            video.set(cv.CAP_PROP_BUFFERSIZE, 1)
            detector = Detector()
            size = None
            while not self.stop.is_set():
                ok, frame = video.read()
                stamp = time.monotonic()
                if not ok or frame is None:
                    raise ValueError("映像が途切れました。再接続してください")
                if size is None:
                    size = frame.shape[1::-1]
                    self.load(size)
                if frame.shape[1::-1] != size:
                    raise ValueError("カメラ解像度が変更されました")
                gray = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)
                tags = detector.detect(gray)
                try:
                    self.command(gray, tags)
                except (ValueError, OSError, cv.error) as error:
                    self.note = str(error)
                pose, message = None, "未校正"
                if self.calibration:
                    try:
                        pose = self.calibration.locate(tags)
                        message = ""
                    except ValueError as error:
                        message = str(error)
                    self.recorder.append(stamp, pose, message)
                if pose:
                    message = (f"X  {pose.x:.1f}    Y  {pose.y:.1f} mm     {pose.deg:+.1f}°"
                               f"     信頼度 {pose.confidence:.0%}")
                self.state = f"{size[0]} × {size[1]}　{message}"
                for code, points in tags.items():
                    contour = points.astype("int32")
                    color = (189, 217, 84) if code == 0 else (103, 187, 255)
                    cv.polylines(frame, [contour], True, color, 3)
                    cv.putText(frame, str(code), tuple(contour[0]), cv.FONT_HERSHEY_SIMPLEX,
                               .9, color, 2)
                    if code == 0:
                        cv.arrowedLine(frame, tuple(contour.mean(0).astype(int)),
                                       tuple(contour[:2].mean(0).astype(int)), color, 3)
                self.preview = frame
        except (ValueError, OSError, cv.error) as error:
            self.state = str(error)
        finally:
            if video is not None:
                video.release()
            self.preview = None


class CameraPanel(QWidget):
    def __init__(self, parent=None, *, folder=Path(__file__).resolve().parents[2] / "Logs"):
        super().__init__(parent)
        self.folder = Path(folder)
        self.recorder = Recorder()
        self.capture = None
        self.shown = None
        layout = QVBoxLayout(self)
        bar = QHBoxLayout()
        self.index = QSpinBox()
        self.index.setRange(0, 32)
        self.index.setPrefix("カメラ  ")
        self.connect_button = QPushButton("接続")
        self.connect_button.clicked.connect(self.toggle)
        export = QPushButton("校正板・タグを書き出す")
        export.clicked.connect(self.export)
        self.status = QLabel("未接続")
        bar.addWidget(self.index)
        bar.addWidget(self.connect_button)
        bar.addWidget(self.status, 1)
        bar.addWidget(export)
        layout.addLayout(bar)
        body = QHBoxLayout()
        self.preview = QLabel("映像なし")
        self.preview.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.preview.setMinimumSize(200, 160)
        self.preview.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Ignored)
        self.preview.setStyleSheet("background: #0a0f15; color: #aabbcc; border-radius: 6px")
        body.addWidget(self.preview, 1)
        tabs = QTabWidget()
        tabs.setMinimumWidth(288)
        tabs.setMaximumWidth(360)
        body.addWidget(tabs)
        layout.addLayout(body, 1)
        self.note = QLabel("校正用タグは ID 10 ～ 13、機体は ID 0")
        self.note.setWordWrap(True)
        self.result = QLabel("走行ログの保存後、計測結果を表示します")
        self.result.setWordWrap(True)
        layout.addWidget(self.note)
        layout.addWidget(self.result)
        self.buttons = []

        def page(name, hint):
            widget = QWidget()
            form = QFormLayout(widget)
            form.setRowWrapPolicy(QFormLayout.RowWrapPolicy.DontWrapRows)
            text = QLabel(hint)
            text.setWordWrap(True)
            form.addRow(text)
            tabs.addTab(widget, name)
            return form

        def action(form, text, key, fields=()):
            button = QPushButton(text)
            button.clicked.connect(lambda: self.send(key, fields))
            form.addRow(button)
            button.setEnabled(False)
            self.buttons.append(button)

        def number(form, name, value=0., low=0., angle=False):
            field = QDoubleSpinBox()
            field.setRange(-180 if angle else low, 180 if angle else 10000)
            field.setDecimals(2)
            field.setSuffix("°" if angle else " mm")
            field.setValue(value)
            form.addRow(name, field)
            return field

        lens = page("レンズ", "内角 9 × 6 の校正板を、位置や傾きを変えて 10 枚以上撮影してください。")
        self.count = QLabel("撮影  0 枚")
        lens.addRow(self.count)
        action(lens, "校正板を撮影", "grid")
        action(lens, "レンズを校正", "lens")
        action(lens, "撮影をやり直す", "reset")
        field = page("基準面", "基準タグを左上から時計回りに配置し、中心間隔を入力してください。")
        self.geometry = (
            number(field, "幅  10 → 11"),
            number(field, "奥行  10 → 13"),
            number(field, "機体タグ高さ"),
            number(field, "タグ辺長", 56),
            number(field, "前方ずれ", low=-1000),
            number(field, "右方ずれ", low=-1000),
            number(field, "取付角", angle=True),
        )
        action(field, "基準面を校正・保存", "field", self.geometry)
        check = page("検証", "長辺の 1/4 以上離れた既知の 2 点に車軸中心を置き、各点で記録してください。"
                           "右向き 0°、時計回りが正。")
        ref = (number(check, "基準 X"), number(check, "基準 Y"),
               number(check, "方位角", angle=True))
        action(check, "検証点を記録", "check", ref)
        self.checks = QLabel("未検証")
        self.checks.setWordWrap(True)
        check.addRow(self.checks)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_view)
        self.timer.start(100)
        QApplication.instance().aboutToQuit.connect(self.shutdown)

    def send(self, key, fields):
        if self.capture and self.capture.worker.is_alive():
            self.capture.commands.put((key, tuple(f.value() for f in fields)))

    def export(self):
        try:
            templates(self.folder / "print")
            self.note.setText("出力先　" + str(self.folder / "print"))
            if self.capture:
                self.capture.note = self.note.text()
        except OSError as error:
            self.note.setText(str(error))

    def toggle(self):
        if self.capture and self.capture.worker.is_alive():
            self.capture.stop.set()
            self.connect_button.setEnabled(False)
            return
        self.capture = Capture(self.index.value(), self.folder, self.recorder)
        self.capture.worker.start()
        self.shown = None
        self.index.setEnabled(False)
        self.connect_button.setText("切断")

    def update_view(self):
        c = self.capture
        if not c:
            return
        active = c.worker.is_alive()
        self.status.setText(c.state)
        if c.note:
            self.note.setText(c.note)
        if not active:
            self.connect_button.setText("接続")
            self.connect_button.setEnabled(True)
            self.index.setEnabled(True)
            self.preview.setText("映像なし")
        for b in self.buttons:
            b.setEnabled(active and c.preview is not None)
        self.count.setText(f"撮影  {len(c.board.views)} 枚")
        cal = c.calibration
        if cal is not self.shown:
            if cal:
                for field, value in zip(self.geometry, astuple(cal.mount)):
                    field.setValue(value)
            self.shown = cal
        if cal:
            state = "計測可" if cal.verified else "検証未完了"
            self.checks.setText(f"{state}　{len(cal.checks)} 点　RMS {cal.rms_px:.2f} px")
        else:
            self.checks.setText("未校正")
        frame = c.preview
        if frame is not None and self.isVisible():
            h, w = frame.shape[:2]
            image = QImage(frame.data, w, h, frame.strides[0], QImage.Format.Format_BGR888)
            self.preview.setPixmap(QPixmap.fromImage(image.scaled(
                self.preview.size(), Qt.AspectRatioMode.KeepAspectRatio,
                Qt.TransformationMode.SmoothTransformation)))
        data = self.recorder.latest
        if data.get("valid"):
            self.result.setText(
                f"ID {data['id']}　移動 {data['distance_mm']:.2f} mm　旋回 {data['angle_deg']:.2f}°"
                f"　横ずれ {data['lateral_mm']:+.2f} mm　不確かさの目安 "
                f"{data['uncertainty_mm']:.2f} mm / {data['uncertainty_deg']:.2f}°")
        elif data:
            self.result.setText("計測対象外　" + data["reason"])

    def shutdown(self):
        self.timer.stop()
        if self.capture:
            self.capture.stop.set()
            self.capture.worker.join(1.5)

