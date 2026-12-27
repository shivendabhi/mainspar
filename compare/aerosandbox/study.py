"""Sizes every concept from the same starts as mainspar, and compares the answers."""

import argparse
import os
import time
import tomllib
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from sizing import CONCEPTS, size, starts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--starts", type=int, default=16)
    parser.add_argument("--workers", type=int, default=os.cpu_count())
    options = parser.parse_args()
    with open(Path(__file__).parent / "designs.toml", "rb") as file:
        designs = tomllib.load(file)

    with ProcessPoolExecutor(options.workers) as pool:
        # Start every process and load the libraries before the clock runs.
        list(pool.map(time.sleep, [0.5] * options.workers))
        print(f"{'concept':24} {'mainspar':>9} {'here':>9} {'change':>8} {'found':>8} {'time':>7}")
        for name, concept in CONCEPTS.items():
            points = starts(concept, options.starts)
            begin = time.perf_counter()
            found = [answer for answer in pool.map(size, [concept] * len(points), points) if answer]
            seconds = time.perf_counter() - begin
            mass = min(mass for mass, _ in found)
            agree = sum(other < mass * 1.001 for other, _ in found)
            theirs = designs[name]["results"]["takeoff mass"]
            print(
                f"{name:24} {theirs:9.4f} {mass:9.4f} {mass / theirs - 1:+8.3%} "
                f"{agree:3}/{len(points):<4} {seconds:6.1f}s"
            )


if __name__ == "__main__":
    main()
