"""A straight-tapered lifting surface."""

from dataclasses import dataclass
from typing import Any


@dataclass
class Surface:
    span: Any
    root_chord: Any
    tip_chord: Any
    thickness_ratio: Any

    @property
    def mean_chord(self):
        return (self.root_chord + self.tip_chord) / 2

    @property
    def area(self):
        return self.span * self.mean_chord

    def chord_at(self, fraction):
        return self.root_chord + (self.tip_chord - self.root_chord) * fraction
