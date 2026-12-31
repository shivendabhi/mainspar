"""Better numbers for a sized aircraft, from a slower program or from the aircraft itself.

:func:`glide_drag` works out the drag of a real aircraft from glides. :func:`calculix` checks the
wing for :meth:`Study.refine <mainspar.Study.refine>`, and needs `CalculiX
<https://www.calculix.de>`_. If the command that starts CalculiX is not ``ccx``, put it in the
environment variable ``CALCULIX``.
"""

from collections.abc import Sequence
from concurrent.futures import ThreadPoolExecutor

from .. import Aircraft, Study
from ._calculix import buckling_factor, test_wing
from ._glide import Glide, glide_drag

__all__ = ["Glide", "buckling", "calculix", "glide_drag"]


def calculix(study: Study, aircraft: Sequence[Aircraft]) -> list[dict[str, float]]:
    """Stiffness and strength of each wing, divided by what the formulas say.

    It takes the material data and the loads of mainspar, so it checks the formulas and not
    the materials.
    """
    with ThreadPoolExecutor() as pool:
        found = list(pool.map(lambda own: test_wing(study, own), aircraft))
    return [
        {
            "wing bending stiffness": test.bending,
            "wing twist stiffness": test.twist,
            "wing strength": min(test.strength.values()) / test.formula,
        }
        for test in found
    ]


def buckling(study: Study, aircraft: Aircraft) -> float:
    """The lift at which the first part of the wing buckles, divided by the lift that the wing
    must carry without breaking.

    It takes longer than :func:`calculix`, and corrects nothing. It does not see how a skin
    wrinkles on its foam, because the elements are much longer than such a wave.
    """
    return buckling_factor(study, aircraft)
