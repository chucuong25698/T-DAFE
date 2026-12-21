import csv
import os
import threading
from pathlib import Path


class CsvWriter:
    def __init__(self, path: str, fieldnames) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        exists = self.path.exists() and self.path.stat().st_size > 0
        self._handle = self.path.open('a', newline='', encoding='utf-8')
        self._writer = csv.DictWriter(self._handle, fieldnames=list(fieldnames))
        if not exists:
            self._writer.writeheader()
            self._handle.flush()

    def write(self, row: dict) -> None:
        with self._lock:
            self._writer.writerow(row)
            self._handle.flush()

    def close(self) -> None:
        with self._lock:
            if not self._handle.closed:
                self._handle.flush()
                os.fsync(self._handle.fileno())
                self._handle.close()
