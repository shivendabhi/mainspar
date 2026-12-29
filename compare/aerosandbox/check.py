"""Compares the parts of the aircraft in `designs.toml` with mainspar."""

import tomllib
from pathlib import Path

from sizing import CONCEPTS, evaluate

LIMIT = 0.005


def main():
    with open(Path(__file__).parent / "designs.toml", "rb") as file:
        designs = tomllib.load(file)
    worst = 0.0
    for name, design in designs.items():
        results, masses, excesses = evaluate(CONCEPTS[name], design["unknowns"])
        print(f"\n{name}")
        assert masses.keys() == design["masses"].keys(), "the mass lists have different parts"
        assert excesses.keys() == design["excesses"].keys(), "the requirements differ"
        for group, ours in ((design["results"], results), (design["masses"], masses)):
            for part, theirs in group.items():
                error = ours[part] / theirs - 1
                if group is design["results"] or abs(error) > 1e-3:
                    print(f"  {part:28} {theirs:11.4f} {ours[part]:11.4f} {error:+.3%}")
                worst = max(worst, abs(error))
        for part, theirs in design["excesses"].items():
            error = excesses[part] - theirs
            if abs(error) > 1e-3:
                print(f"  excess of {part:32} {theirs:+.4f} {excesses[part]:+.4f}")
            worst = max(worst, abs(error))
    print(f"\nlargest difference {worst:.3%}, limit {LIMIT:.1%}")
    raise SystemExit(worst > LIMIT)


if __name__ == "__main__":
    main()
