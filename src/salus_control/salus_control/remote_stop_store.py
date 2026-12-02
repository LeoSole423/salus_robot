"""Persist the simulation stop latch across controller restarts."""

import os
from pathlib import Path
import tempfile


class RemoteStopStore:
    def __init__(self, path: str) -> None:
        self._path = Path(path) if path else None

    def load(self, *, fail_closed_if_missing: bool = False) -> bool:
        if self._path is None:
            return False
        try:
            return self._path.read_bytes() != b"released\n"
        except FileNotFoundError:
            return fail_closed_if_missing

    def save(self, active: bool) -> None:
        path = self._path
        if path is None:
            return
        path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as handle:
            temporary = Path(handle.name)
            try:
                handle.write(b"stopped\n" if active else b"released\n")
                handle.flush()
                os.fsync(handle.fileno())
                os.replace(temporary, path)
            finally:
                temporary.unlink(missing_ok=True)
        descriptor = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(descriptor)
        finally:
            os.close(descriptor)
