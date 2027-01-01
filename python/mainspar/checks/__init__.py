"""Better numbers for a sized aircraft, from a slower program or from the aircraft itself.

:func:`glide_drag` works out the drag of a real aircraft from glides. The others run a program
that you install yourself:

- :func:`calculix` and :func:`buckling` need `CalculiX <https://www.calculix.de>`_. If the command
  that starts it is not ``ccx``, put it in the environment variable ``CALCULIX``.
- :func:`su2` needs `SU2 <https://su2code.github.io>`_. If the command that starts it is not
  ``SU2_CFD``, put it in the environment variable ``SU2``.

Pass ``calculix`` or ``su2`` to :meth:`Study.refine <mainspar.Study.refine>`.
"""

from collections.abc import Sequence
from concurrent.futures import ThreadPoolExecutor

from .. import Aircraft, Study
from ._calculix import buckling_factor, test_wing
from ._glide import Glide, glide_drag
from ._su2 import body_drag

__all__ = ["Glide", "buckling", "calculix", "glide_drag", "su2"]


def calculix(study: Study, aircraft: Sequence[Aircraft]) -> list[dict[str, float]]:
    """Stiffness and strength of each wing, divided by what the formulas say.

    The strength is at most 1, and the same for the whole list. One ratio stands for a whole wing,
    and parts of it could fail if a larger one made the spar thinner everywhere.

    It takes the material data and the loads of mainspar, so it checks the formulas and not
    the materials.
    """
    with ThreadPoolExecutor() as pool:
        found = list(pool.map(lambda own: test_wing(study, own), aircraft))
    strength = min(min(test.strength.values()) / test.formula for test in found)
    return [
        {
            "wing bending stiffness": test.bending,
            "wing twist stiffness": test.twist,
            "wing strength": min(1.0, strength),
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


def su2(study: Study, aircraft: Sequence[Aircraft]) -> list[dict[str, float]]:
    """Drag of each body in cruise, without its booms.

    A round body with the same section area stands for the body, and the edges behind the nose
    and in front of the cone are rounded. The wing, the propeller, and the fittings are not there.
    """
    with ThreadPoolExecutor() as pool:
        found = list(pool.map(lambda own: body_drag(study, own), aircraft))
    return [{"body drag": drag} for drag in found]
