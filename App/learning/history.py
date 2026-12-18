"""Transactional local index. Raw logs and portable model snapshots stay as files."""
from contextlib import contextmanager
import json
from pathlib import Path
import sqlite3

from ..communication.records import atomic
from .logs import canonical, run_key


def append(db, row, result):
    db.execute("INSERT INTO runs VALUES (?, ?, ?, ?, ?, ?)",
               (row.get("run_key"), row.get("group"), row.get("board"), row.get("csv_sha256"),
                canonical(row), canonical(result)))


def _initialize(db, path):
    db.execute("""CREATE TABLE runs (
        run_key TEXT UNIQUE, group_id TEXT, board TEXT, csv_hash TEXT, row BLOB, result BLOB)""")
    db.execute("CREATE INDEX by_group ON runs(group_id)")
    db.execute("CREATE INDEX by_content ON runs(board,csv_hash)")
    db.execute("CREATE TABLE selected (group_id TEXT, version TEXT)")
    db.execute("PRAGMA user_version=1")
    if not path.exists():
        return
    state = json.loads(path.read_bytes())
    if state.get("schema") != 1 or not isinstance(state.get("runs"), list):
        raise ValueError("学習履歴が未対応の形式です")
    for r in state["runs"]:
        # Retain conflicting legacy records for audit without authorizing replay.
        if "id" in r:
            key = run_key(r)
            if db.execute("SELECT 1 FROM runs WHERE run_key=?", (key,)).fetchone() is None:
                r["run_key"] = key
        append(db, r, {})
    for group, stack in state.get("selected", {}).items():
        db.executemany("INSERT INTO selected VALUES (?,?)", [(group, v) for v in stack])


@contextmanager
def transaction(folder):
    with_db = sqlite3.connect(Path(folder) / "history.sqlite3", timeout=30)
    try:
        with with_db as db:
            db.execute("BEGIN IMMEDIATE")
            version, = db.execute("PRAGMA user_version").fetchone()
            if not version:
                _initialize(db, Path(folder) / "history.json")
            elif version != 1:
                raise ValueError("未対応の履歴 DB です")
            yield db
    finally:
        with_db.close()


def export_legacy(db, folder):
    """Maintain the original API for board-less, offline datasets only."""
    selected = {}
    for group, version in db.execute("SELECT * FROM selected ORDER BY rowid"):
        selected.setdefault(group, []).append(version)
    rows = [json.loads(x) for x, in db.execute("SELECT row FROM runs ORDER BY rowid")]
    atomic(Path(folder) / "history.json", canonical(dict(schema=1, runs=rows, selected=selected)))


def lookup(db, key):
    pair = db.execute("SELECT row,result FROM runs WHERE run_key=?", (key,)).fetchone()
    return (json.loads(pair[0]), json.loads(pair[1])) if pair else (None, None)


def related(db, group):
    query = "SELECT row FROM runs WHERE group_id=? ORDER BY rowid"
    return [json.loads(x) for x, in db.execute(query, (group,))]
