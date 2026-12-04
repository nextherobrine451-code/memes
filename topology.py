
import json
import os
import threading
from pathlib import Path

BASE = Path(__file__).resolve().parent
ALL = "AB"
MODES = ("one", "two")


def normalise(d):
    d = d if isinstance(d, dict) else {}
    mode = d.get("mode") if d.get("mode") in MODES else "two"
    single = str(d.get("single", "A")).upper()
    return {"mode": mode, "single": single if single in ALL else "A"}


def path_for(demo=False):
    return BASE / ("network_demo.json" if demo else "network.json")


class Topology:
    def __init__(self, path):
        self.path = Path(path)
        self._lock = threading.Lock()
        self._mtime, self._data = None, None

    def _read(self):
        try:
            mt = self.path.stat().st_mtime_ns
        except OSError:
            mt = None
        with self._lock:
            if self._data is None or mt != self._mtime:
                try:
                    raw = json.loads(self.path.read_text())
                except (OSError, ValueError):
                    raw = {}
                self._data, self._mtime = normalise(raw), mt
            return dict(self._data)

    @property
    def mode(self):
        return self._read()["mode"]

    @property
    def single(self):
        return self._read()["single"]

    @property
    def active(self):
        d = self._read()
        return ALL if d["mode"] == "two" else d["single"]

    def describe(self):
        d = self._read()
        return {"mode": d["mode"], "single": d["single"], "active": list(self.active)}

    def set(self, mode, single=None):
        if mode not in MODES:
            raise ValueError("mode must be 'one' or 'two'")
        cur = self._read()
        single = cur["single"] if single is None else str(single).upper()
        if single not in ALL:
            raise ValueError("intersection must be A or B")
        new = {"mode": mode, "single": single}
        tmp = self.path.with_name(self.path.name + ".tmp")
        tmp.write_text(json.dumps(new, indent=2))
        os.replace(tmp, self.path)
        with self._lock:
            self._data, self._mtime = new, self.path.stat().st_mtime_ns
        return self.describe()


def load_active(demo=False):
    return Topology(path_for(demo)).active
