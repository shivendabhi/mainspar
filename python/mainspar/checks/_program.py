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

    def words(self) -> list[str]:
        """The command, split into the program and its arguments."""
        command = os.environ.get(self.variable) or self.command
        return shlex.split(command.replace("\\", "/") if os.name == "nt" else command)

    def run(self, folder: str, argument: str, result: str) -> str:
        """The text of the file `result` that it writes into a folder with its input files."""
        command = self.words()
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
        file = Path(folder) / result
        if done.returncode or "*ERROR" in done.stdout or not file.exists():
            raise RuntimeError(f"{self.name} stopped: {(done.stdout + done.stderr)[-2000:]}")
        return file.read_text()
