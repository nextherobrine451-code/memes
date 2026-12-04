# Author: Adam Oubtrou
import json, queue, threading, time


class EventLog:
    def __init__(self):
        self.q = queue.Queue()
        self.f = None
        self.active = False
        self.thread = None

    def open(self, path):
        self.close()
        self.f = open(path, "a", buffering=1)
        self.active = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def emit(self, kind, **kw):
        if self.active:
            kw["k"] = kind
            kw.setdefault("t", round(time.time(), 3))
            self.q.put(kw)

    def _run(self):
        last_flush = time.time()
        while True:
            item = self.q.get()
            if item is None:
                break
            try:
                self.f.write(json.dumps(item, default=str, separators=(",", ":")) + "\n")
                if time.time() - last_flush > 1.0:
                    self.f.flush()
                    last_flush = time.time()
            except Exception:
                pass

    def close(self):
        if self.thread:
            self.active = False
            self.q.put(None)
            self.thread.join(timeout=5)
            self.thread = None
        if self.f:
            try:
                self.f.flush(); self.f.close()
            except Exception:
                pass
            self.f = None


EVENTS = EventLog()
