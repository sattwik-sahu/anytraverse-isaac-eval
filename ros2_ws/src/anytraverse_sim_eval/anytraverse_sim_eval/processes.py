"""Background processes of a session or an experiment, and the console log line."""

from __future__ import annotations

import os
import signal
import subprocess
from pathlib import Path

from .world import repo_root

COMPOSE = ["docker", "compose", "-f", "docker/compose.sim.yaml"]
SERVICES = ["anytraverse", "navigation", "foxglove"]


def log(msg: str) -> None:
    print(f"\033[1;36m[eval]\033[0m {msg}", flush=True)



class Processes:
    """Background processes of a run; stop() tears all of them down (reverse order), idempotent."""

    def __init__(self, log_dir: Path) -> None:
        self.log_dir = log_dir
        self.procs: list[tuple[str, subprocess.Popen]] = []
        self.compose_env: dict[str, str] | None = None

    def start(self, name: str, cmd: list[str], env: dict | None = None) -> subprocess.Popen:
        f = open(self.log_dir / f"{name}.log", "w")
        p = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, cwd=repo_root(), env=env,
                             start_new_session=True)
        self.procs.append((name, p))
        return p

    def compose_up(self, env: dict[str, str]) -> None:
        self.compose_env = env
        with open(self.log_dir / "compose.log", "a") as f:
            subprocess.run(COMPOSE + ["up", "-d", "--no-build", *SERVICES], env=env, cwd=repo_root(),
                           stdout=f, stderr=subprocess.STDOUT, check=True)
        self.start("containers", COMPOSE + ["logs", "-f", "--no-color"], env=env)

    def stop(self) -> None:
        for name, p in reversed(self.procs):
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGINT)
                    p.wait(timeout=20)
                except (subprocess.TimeoutExpired, ProcessLookupError):
                    try:
                        os.killpg(p.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
        self.procs.clear()
        if self.compose_env is not None:
            with open(self.log_dir / "compose.log", "a") as f:
                subprocess.run(COMPOSE + ["down", "--timeout", "10"], env=self.compose_env, cwd=repo_root(),
                               stdout=f, stderr=subprocess.STDOUT)
            self.compose_env = None
