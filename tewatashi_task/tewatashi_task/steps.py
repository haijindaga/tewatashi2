"""One-shot checkpoints for observation and planning, independent of motion approval."""
import threading
from uuid import uuid4


class StepGate:
    def __init__(self):
        self._lock = threading.Lock()
        self._pending = None

    def status(self):
        with self._lock:
            if self._pending is None:
                return None
            token, label, _ = self._pending
            return {"id": token, "label": label}

    def advance(self, token):
        with self._lock:
            if self._pending is None or self._pending[0] != token:
                return False
            self._pending[2].set()
            self._pending = None
            return True

    def wait(self, label, notify, canceled):
        if canceled():
            return False
        event = threading.Event()
        with self._lock:
            if self._pending is not None:
                raise RuntimeError("overlapping checkpoints")
            self._pending = (uuid4().hex, label, event)
        try:
            notify()
            while not canceled():
                if event.wait(0.05):
                    return not canceled()
            return False
        finally:
            with self._lock:
                if self._pending and self._pending[2] is event:
                    self._pending = None
