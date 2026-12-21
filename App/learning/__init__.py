"""Offline run analysis. This module never sends a command to the robot."""
from __future__ import annotations

from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re

import numpy as np

from ..communication.records import atomic
from . import history
from .logs import SafetyViolation, canonical, digest, number, read_meta, read_rows, run_key, timing
from .optimize import learn_ilc, measure, propose, suggest, summarize
from .quality import breakdown, compare, internal, passes, tolerances
from .sysid import identify, predict_residual

__all__ = ["process", "load_model", "select_model", "rollback", "learn_ilc",
           "predict_residual", "suggest", "summarize", "compare", "propose"]
_SCHEMA = 1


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
    with history.transaction(models) as db:
        payload = load_model(models, version)
        if not payload["proposal"]:
            raise ValueError("送信可能な係数候補がありません")
        group = payload["group"]
        current = db.execute("SELECT version FROM selected WHERE group_id=? "
                             "ORDER BY rowid DESC LIMIT 1", (group,)).fetchone()
        if current != (version,):
            db.execute("INSERT INTO selected VALUES (?,?)", (group, version))
        return payload["proposal"]


def rollback(models: Path, group: str) -> dict:
    with history.transaction(models) as db:
        stack = db.execute("SELECT rowid,version FROM selected WHERE group_id=? "
                           "ORDER BY rowid DESC LIMIT 2", (group,)).fetchall()
        if len(stack) < 2:
            raise ValueError("この試験条件に復帰可能な前版がありません")
        previous = load_model(models, stack[1][1])
        if previous["group"] != group:
            raise ValueError("復帰先の試験条件が異なります")
        db.execute("DELETE FROM selected WHERE rowid=?", (stack[0][0],))
        return previous["proposal"]


def _context(meta):
    fixed = dict(meta.get("params") or {})
    context = {k: meta.get(k) for k in ("board", "firmware", "profile", "conditions",
                                        "duration_s", "trajectory_id", "calibration_id", "schema")}
    if meta["mode"] in (1, 2) and "session" in meta:
        context.update(kind="AutoFF", boot_id=meta.get("boot_id"), session=meta["session"])
    elif meta["mode"] == 3:
        context.update(kind="Track", target_mm=meta.get("target_mm"),
                       target_deg=meta.get("target_deg"))
        tune, camera = meta.get("tune") or {}, meta.get("camera") or {}
        # Preserve the old externally measured, single-gain workflow. The
        # automatic bounds-based workflow always uses internal signals alone.
        external = (camera.get("valid") is True and "bounds" not in tune
                    and meta.get("stage") not in ("search", "validation", "final"))
        context["scope"] = "external" if external else "internal"
        if external:
            context["camera_calibration"] = camera.get("calibration")
        if tune:
            context["tune"] = tune
            for name in tune.get("bounds", (tune.get("key"),)):
                fixed.pop(name, None)
    else:
        context["kind"] = f"mode-{meta['mode']}"
    context["fixed"] = fixed
    return context


def _reload(folder, records):
    """Resolve portable paths relative to the index and check against first ingest."""
    logs = []
    for r in records:
        if Path(r["base"]).name != r["base"]:
            raise ValueError("ログ名が不正です")
        base = folder / r["folder"] / r["base"]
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
    if any(r.get("failure") == "safety" for r in records):
        raise SafetyViolation("安全停止あり。点検後に別の試験名で再開してください")
    if meta.get("tune"):
        if "bounds" in meta["tune"]:
            proposal, info, message = propose(records, meta["tune"])
        else:
            proposal, info, message = suggest([r for r in records if r.get("failure") != "data"],
                                              meta["tune"], meta["target_deg"])
        result["metrics"]["search"] = info
        result.update(status="candidate" if proposal else "measured",
                      message=message, proposal=proposal)
        return dict(search=info) if proposal else None
    result.update(status="measured", message="走行指標を集計しました")
    if (meta.get("stage") not in ("validation", "final")
            and len(records) >= 3 and all(r["ok"] for r in records[-3:])
            and meta["target_deg"] == 0 and meta["target_mm"]):
        try:
            wave = learn_ilc(_reload(folder, records[-3:]))
        except (ValueError, OSError) as error:
            result["message"] += " / " + str(error)
        else:
            result["message"] += " / ILC 補正波形を保存しました（解析用）"
            return dict(ilc=wave, units="duty", period_us=1000,
                        ilc_sources=[r["id"] for r in records[-3:]])
    return None


def _track_metrics(meta, data, record, metrics):
    tune = meta.get("tune") or {}
    if "bounds" in tune:
        record["gains"] = {k: number(meta["params"].get(k), k) for k in tune["bounds"]}
    elif tune:
        record["gain"] = number(meta["params"].get(tune["key"]), "調整係数")
    metrics["internal"] = internal(meta, data, times=metrics["phases"])
    metrics["external"] = None
    camera = meta.get("camera") or {}
    if camera.get("valid") is True:
        try:
            metrics["external"] = measure(meta, data)
        except ValueError as error:
            if record["context"]["scope"] == "external":
                raise
            metrics["camera_error"] = str(error)
    record["measurement"] = metrics[record["context"]["scope"]]
    record["ok"] = record["measurement"]["ok"]
    if "limits" in tune or "assessment_limits" in meta:
        limits = tune["limits"] if "limits" in tune else meta["assessment_limits"]
        record["ok"] &= passes(metrics["internal"], tolerances(limits))
    if not record["ok"]:
        record["failure"] = "performance"


def _save(models, model, result, record, related, meta):
    import scipy
    import sklearn
    model.update(schema=_SCHEMA, group=record["group"], context=record["context"],
                 calibration=record["context"].get("camera_calibration"),
                 proposal=result["proposal"], sources=[r.get("id") for r in related],
                 status="candidate" if result["proposal"] else "analysis_only",
                 parent=next((r["version"] for r in reversed(related) if r.get("version")), None),
                 data=[{k: r.get(k) for k in ("run_key", "meta_sha256", "csv_sha256",
                                               "sha256", "failure")} for r in related],
                 params=meta["params"], seed=42,
                 environment=dict(numpy=np.__version__, scipy=scipy.__version__,
                                  sklearn=sklearn.__version__))
    raw = canonical(model)
    version = digest(raw)[:20]
    atomic(models / f"model-{version}.json", raw, immutable=True)
    result["version"] = version


def process(base: Path, models: Path) -> dict:
    """Analyze once. Reopening the same recording returns its original metrics."""
    base, models = Path(base), Path(models)
    models.mkdir(parents=True, exist_ok=True)
    result = dict(status="diagnostic", message="走行ログを集計しました", metrics={},
                  proposal={}, progress=0, history=str(models / "history.sqlite3"),
                  version="", failure=None)
    with history.transaction(models) as db:
        record = dict(base=base.name, at=datetime.now(timezone.utc).isoformat(),
                      folder=os.path.relpath(base.parent, models), ok=False, failure=None)
        related = []
        try:
            meta = read_meta(base)
            key = run_key(meta)
            context = _context(meta)
            group = digest(canonical(context))[:20]
            kind = context["kind"]
            record.update(id=meta["id"], board=meta.get("board"), group=group, context=context,
                          session=meta.get("session"), index=meta.get("index"),
                          meta_sha256=digest(canonical(meta)), sha256=meta.get("sha256"))
            related = history.related(db, group)
            if kind == "AutoFF":
                if type(record["session"]) is not int or record["session"] < 0:
                    raise ValueError("AutoFF のセッション番号が不正です")
                result["progress"] = len(related) + 1
            record["csv_sha256"] = digest(base.with_suffix(".csv").read_bytes())
            if record["sha256"] and digest(base.with_suffix(".bin").read_bytes()) != record["sha256"]:
                raise ValueError("原本ハッシュ不一致")
            prior, cached = history.lookup(db, key)
            if prior:
                if any(prior.get(k) != record[k] for k in ("csv_sha256", "meta_sha256")):
                    raise ValueError("同じ走行 ID で異なるログが見つかりました")
                if cached.get("version"):
                    load_model(models, cached["version"])
                result.update(cached)
                result.update(status="duplicate", original_status=prior["status"],
                              message="登録済みの走行です")
                return result
            if kind in ("AutoFF", "Track") and db.execute(
                    "SELECT 1 FROM runs WHERE board IS ? AND csv_hash=? LIMIT 1",
                    (record["board"], record["csv_sha256"])).fetchone():
                raise ValueError("他の走行と同一の CSV は学習できません")
            record["run_key"] = key
            data = read_rows(base, meta)
            metrics = result["metrics"]
            metrics.update(timing(data))
            if meta["mode"] in (3, 5):
                metrics["phases"] = breakdown(data, params=meta.get("params"))
            record["ok"] = True
            related.append(record)
            model = None
            if kind == "AutoFF":
                model = _autoff(models, related, result)
                if result["status"] == "rejected":
                    record.update(ok=False, failure="performance")
            elif kind == "Track":
                _track_metrics(meta, data, record, metrics)
                model = _track(models, related, meta, result)
                if not record["ok"]:
                    result.update(status="rejected", message="性能制約を超えたため除外しました",
                                  proposal={})
            if model is not None:
                _save(models, model, result, record, related, meta)
        except (OSError, KeyError, ValueError, TypeError, IndexError, ArithmeticError,
                AttributeError, np.linalg.LinAlgError) as error:
            record["ok"] = False
            record["failure"] = "safety" if isinstance(error, SafetyViolation) else "data"
            result.update(status="rejected", message=str(error), proposal={}, version="")
        if not related or related[-1] is not record:
            related.append(record)
        result["failure"] = record["failure"]
        result["metrics"]["summary"] = summarize(related)
        record.update(status=result["status"], message=result["message"],
                      version=result["version"], progress=result["progress"])
        history.append(db, record, result)
        if not record.get("board"):
            history.export_legacy(db, models)
        return result
