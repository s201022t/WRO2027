"""Offline run analysis. This module never sends a command to the robot."""
from __future__ import annotations

from datetime import datetime, timezone
import json
from pathlib import Path
import re
from threading import Lock

import numpy as np

from .logs import canonical, digest, number, read_meta, read_rows, timing
from .optimize import learn_ilc, measure, suggest, summarize
from .sysid import identify, predict_residual

__all__ = ["process", "load_model", "select_model", "rollback", "learn_ilc",
           "predict_residual", "suggest", "summarize"]
_SCHEMA = 1
_LOCK = Lock()


def _write(path: Path, data: dict):
    buf = canonical(data)
    tmp = path.with_suffix(".pending")
    tmp.write_bytes(buf)
    tmp.replace(path)


def _read(path: Path) -> dict:
    if not path.exists():
        return dict(schema=_SCHEMA, runs=[], selected={})
    obj = json.loads(path.read_text("utf-8"))
    if obj.get("schema") != _SCHEMA or not isinstance(obj.get("runs"), list):
        raise ValueError("学習履歴が未対応の形式です")
    return obj


def load_model(models: Path, version: str) -> dict:
    """Check integrity of a versioned JSON file. Integrity is not authentication."""
    if not re.fullmatch(r"[0-9a-f]{20}", version):
        raise ValueError("モデル ID が不正です")
    raw = (Path(models) / f"model-{version}.json").read_bytes()
    payload = json.loads(raw)
    if digest(canonical(payload))[:20] != version or payload.get("schema") != _SCHEMA:
        raise ValueError("モデルの内容または版が一致しません")
    return payload


def select_model(models: Path, version: str) -> dict:
    """Mark a reviewed candidate as preferred on this PC. No robot writes."""
    path = Path(models) / "history.json"
    with _LOCK:
        payload = load_model(models, version)
        if not payload["proposal"]:
            raise ValueError("送信可能な係数候補がありません")
        state = _read(path)
        stack = state["selected"].setdefault(payload["group"], [])
        if not stack or stack[-1] != version:
            stack.append(version)
            _write(path, state)
        return payload["proposal"]


def rollback(models: Path, group: str) -> dict:
    path = Path(models) / "history.json"
    with _LOCK:
        state = _read(path)
        stack = state["selected"].get(group, [])
        if len(stack) < 2:
            raise ValueError("この試験条件に復帰可能な前版がありません")
        previous = load_model(models, stack[-2])
        if previous["group"] != group:
            raise ValueError("復帰先の試験条件が異なります")
        stack.pop()
        _write(path, state)
        return previous["proposal"]


def _context(meta):
    fixed = dict(meta.get("params") or {})
    context = {k: meta.get(k) for k in ("firmware", "profile", "conditions", "duration_s")}
    if meta["mode"] in (1, 2) and "session" in meta:
        context["kind"] = "AutoFF"
    elif meta["mode"] == 3:
        context.update(kind="Track", target_mm=meta.get("target_mm"),
                       target_deg=meta.get("target_deg"))
        if meta.get("tune"):
            name = meta["tune"]["key"]
            context["tune"] = meta["tune"]
            fixed.pop(name, None)
    else:
        context["kind"] = f"mode-{meta['mode']}"
    context["fixed"] = fixed
    return context


def _reload(folder, records):
    """Re-read only siblings of the incoming log and check against first ingest."""
    logs = []
    for r in records:
        if Path(r["base"]).name != r["base"]:
            raise ValueError("ログ名が不正です")
        base = folder / r["base"]
        meta = read_meta(base)
        if (digest(canonical(meta)) != r["meta_sha256"]
                or digest(base.with_suffix(".csv").read_bytes()) != r["csv_sha256"]):
            raise ValueError("保存済みログに変更があります")
        logs.append((meta, read_rows(base, meta)))
    return logs


def _autoff(folder, records, result):
    selected = sorted(records, key=lambda r: r["index"])
    indices = [r["index"] for r in selected]
    if (any(type(i) is not int or not 0 <= i < 8 for i in indices)
            or len(set(indices)) != len(indices)):
        raise ValueError("AutoFF の試行番号が重複または範囲外です")
    if any(not r["ok"] for r in selected):
        raise ValueError("失敗した AutoFF 試行があります。原因を確認し新セッションで再測定してください")
    if len(selected) < 8:
        result.update(status="collecting", message=f"AutoFF　{len(selected)} / 8 本")
        return None
    info, proposal, reason = identify(_reload(folder, selected))
    result["metrics"]["identification"] = {
        side: {k: v for k, v in info[side].items() if k != "residual"}
        for side in ("left", "right")
    }
    result.update(proposal=proposal, status="candidate" if proposal else "rejected",
                  message=reason or "左右の FF 候補を保存しました。検証誤差を確認してください")
    return dict(fit=info, units="duty, mm, s", train=[r["id"] for r in selected[:4]],
                holdout=[r["id"] for r in selected[4:]])


def _track(folder, records, meta, result):
    if any(not r["ok"] for r in records):
        raise ValueError("失敗・飽和超過があるため最適化を停止。原因を確認し別の試験名で再開してください")
    if meta.get("tune"):
        proposal, info, message = suggest(records, meta["tune"], meta["target_deg"])
        result["metrics"]["search"] = info
        result.update(status="candidate" if proposal else "measured",
                      message=message, proposal=proposal)
        return dict(search=info) if proposal else None
    result.update(status="measured", message="カメラの停止誤差を集計しました")
    if len(records) >= 3 and meta["target_deg"] == 0 and meta["target_mm"]:
        try:
            wave = learn_ilc(_reload(folder, records[-3:]))
        except ValueError as error:
            result["message"] += " / " + str(error)
        else:
            result["message"] += " / ILC 補正波形を保存しました（解析用）"
            return dict(ilc=wave, units="duty", period_us=1000,
                        ilc_sources=[r["id"] for r in records[-3:]])
    return None


def process(base: Path, models: Path) -> dict:
    """Consume one completed CSV/JSON pair, then persist status and proposals."""
    base, models = Path(base), Path(models)
    models.mkdir(parents=True, exist_ok=True)
    path = models / "history.json"
    result = dict(status="diagnostic", message="走行ログを集計しました", metrics={},
                  proposal={}, progress=0, history=str(path), version="")
    with _LOCK:
        state = _read(path)
        runs = state["runs"]
        record = dict(base=base.name, at=datetime.now(timezone.utc).isoformat(), ok=False)
        related = []
        try:
            meta = read_meta(base)
            record.update(id=meta["id"], meta_sha256=digest(canonical(meta)),
                          session=meta.get("session"), index=meta.get("index"))
            context = _context(meta)
            group = digest(canonical(context))[:20]
            kind = context["kind"]
            record.update(group=group, context=context)
            related = [r for r in runs if r.get("group") == group]
            if kind == "AutoFF":
                related = [r for r in related if r.get("session") == record["session"]]
                if type(record["session"]) is not int or record["session"] < 0:
                    raise ValueError("AutoFF のセッション番号が不正です")
                result["progress"] = len(related) + 1
            elif kind == "Track":
                camera = meta.get("camera") or {}
                record["calibration"] = camera.get("calibration")
                related = [r for r in related if not r.get("calibration")
                           or r["calibration"] == record["calibration"]]
                if meta.get("tune"):
                    record["gain"] = number(meta["params"].get(meta["tune"]["key"]), "調整係数")
            record["csv_sha256"] = digest(base.with_suffix(".csv").read_bytes())
            for r in runs:
                if r.get("id") == meta["id"]:
                    if (r.get("csv_sha256") == record["csv_sha256"]
                            and r.get("meta_sha256") == record["meta_sha256"]):
                        result.update(status="duplicate", message="登録済みの走行です",
                                      progress=r.get("progress", 0))
                        return result
                    raise ValueError("同じ走行 ID で異なるログが見つかりました")
                if kind in ("AutoFF", "Track") and r.get("csv_sha256") == record["csv_sha256"]:
                    raise ValueError("他の走行と同一の CSV は学習できません")
            data = read_rows(base, meta)
            metrics = result["metrics"]
            metrics.update(timing(data))
            record["ok"] = True
            related.append(record)
            model = None
            if kind == "AutoFF":
                model = _autoff(base.parent, related, result)
            elif kind == "Track" and (meta.get("camera") or meta.get("tune")):
                record["measurement"] = measure(meta, data)
                record["ok"] = record["measurement"]["ok"]
                metrics.update(record["measurement"])
                model = _track(base.parent, related, meta, result)
            if model is not None:
                model.update(schema=_SCHEMA, group=group, context=context,
                             calibration=record.get("calibration"), proposal=result["proposal"],
                             sources=[r["id"] for r in related])
                version = digest(canonical(model))[:20]
                _write(models / f"model-{version}.json", model)
                result["version"] = version
        except (OSError, KeyError, ValueError, TypeError, IndexError, ArithmeticError,
                AttributeError, np.linalg.LinAlgError) as error:
            record["ok"] = False
            result.update(status="rejected", message=str(error), proposal={}, version="")
        if not related or related[-1] is not record:
            related.append(record)
        result["metrics"]["summary"] = summarize(related)
        record.update(status=result["status"], message=result["message"],
                      version=result["version"], progress=result["progress"])
        runs.append(record)
        _write(path, state)
        return result
