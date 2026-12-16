"""Subprocess manager for launching and cleanly stopping Task 1 / Task 2 simulations."""

from __future__ import annotations

import atexit
import os
import signal
import subprocess
import threading
from typing import Optional


VALID_TASKS = {
    'task1': 'task1.launch.py',
    'task2': 'task2.launch.py',
}


class SimProcessManager:
    """Manages a single ros2 launch subprocess group (Gazebo + AMR stack)."""

    def __init__(self):
        self._lock = threading.Lock()
        self._proc: Optional[subprocess.Popen] = None
        self._task: Optional[str] = None
        atexit.register(self.stop)

    def start(self, task: str) -> None:
        """Stop any running simulation and launch task1 or task2."""
        if task not in VALID_TASKS:
            raise ValueError(f"Invalid task '{task}'. Expected one of: {list(VALID_TASKS)}")

        self.stop()

        cmd = ['ros2', 'launch', 'amr_bringup', VALID_TASKS[task], 'gui:=true']
        with self._lock:
            self._proc = subprocess.Popen(
                cmd,
                start_new_session=True,
            )
            self._task = task

    def stop(self) -> None:
        """Cleanly terminate the active simulation process group."""
        with self._lock:
            proc = self._proc
            self._proc = None
            self._task = None

        if proc is None or proc.poll() is not None:
            return

        try:
            pgid = os.getpgid(proc.pid)
            os.killpg(pgid, signal.SIGINT)
            try:
                proc.wait(timeout=4.0)
            except subprocess.TimeoutExpired:
                os.killpg(pgid, signal.SIGTERM)
                try:
                    proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    os.killpg(pgid, signal.SIGKILL)
                    proc.wait(timeout=1.0)
        except ProcessLookupError:
            pass

    def is_running(self) -> bool:
        with self._lock:
            return self._proc is not None and self._proc.poll() is None

    def active_task(self) -> Optional[str]:
        with self._lock:
            if self._proc is not None and self._proc.poll() is None:
                return self._task
            return None
