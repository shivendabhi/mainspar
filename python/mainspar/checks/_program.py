"""Runs a program that mainspar does not contain."""

import os
import shlex
import subprocess
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Program:
    name: str
    command: str
    website: str
    variable: str
    """Environment variable with the command, if it is another one."""

    def run(self, folder: str | Path, argument: str) -> str:
        """What it prints in a folder with its input files."""
        command = shlex.split(os.environ.get(self.variable, self.command))
        # CalculiX gave wrong answers with many threads.
        one_thread = os.environ | {"OMP_NUM_THREADS": "1"}
        try:
            done = subprocess.run(
                [*command, argument],
                cwd=folder,
                env=one_thread,
                capture_output=True,
                text=True,
                errors="replace",
            )
        except FileNotFoundError:
            raise RuntimeError(
                f"there is no program `{command[0]}`. Install {self.name} from {self.website}, and "
                f"put the command that starts it in the environment variable {self.variable} if it "
                f"is not `{self.command}`"
            ) from None
        if done.returncode or "*ERROR" in done.stdout:
            raise RuntimeError(f"{self.name} stopped: {(done.stdout + done.stderr)[-2000:]}")
        return done.stdout
