"""Lift and drag of airfoil sections, from NeuralFoil."""

import aerosandbox as asb
import aerosandbox.numpy as np
import neuralfoil

MINIMUM_CONFIDENCE = 0.7
FLAP_HINGE = 0.75
FLAP_ANGLE = 20.0
CAMBER_PEAK = 0.4
# Of the camber line, from the theory of thin airfoils: the pitching moment, and the angle of attack
# without lift in radians.
MOMENT_PER_CAMBER = -2.656
ZERO_LIFT_PER_CAMBER = -1.8127
FLAP_BEND = 0.06


def lattice_slope(x, panels):
    """Slope for a unit camber of the parabola that gives a lattice the lift and the moment of the
    airfoil."""
    bend = -4 / np.pi * MOMENT_PER_CAMBER / (1 - 1 / panels**2)
    return ZERO_LIFT_PER_CAMBER + bend * (1.5 - 2 * x)


def _camber_line(x):
    front = x * (2 * CAMBER_PEAK - x) / CAMBER_PEAK**2
    rear = (1 - 2 * CAMBER_PEAK + x * (2 * CAMBER_PEAK - x)) / (1 - CAMBER_PEAK) ** 2
    return np.where(x < CAMBER_PEAK, front, rear)


def _outline(camber, thickness_ratio, flapped):
    """From the trailing edge over the top to the trailing edge."""
    steps = np.arange(-80, 81)
    x = 0.5 * (1 - np.cos(np.pi * steps / 80))
    shape = 0.2969 * np.sqrt(x) + x * (-0.1260 + x * (-0.3516 + x * (0.2843 - 0.1015 * x)))
    side = np.where(steps <= 0, 1.0, -1.0)
    y = camber * _camber_line(x) + side * 5 * thickness_ratio * shape
    hinge_height = camber * _camber_line(np.array([FLAP_HINGE]))[0]
    turn = np.clip((x - FLAP_HINGE) / FLAP_BEND + 0.5, 0, 1) * np.radians(FLAP_ANGLE) * flapped
    dx, dy = x - FLAP_HINGE, y - hinge_height
    return np.stack(
        [
            FLAP_HINGE + dx * np.cos(turn) + dy * np.sin(turn),
            hinge_height - dx * np.sin(turn) + dy * np.cos(turn),
        ],
        axis=1,
    )


def _fit(camber, thickness_ratio, flapped):
    """18 shape weights, the turn of the chord line, and one over its length."""
    airfoil = asb.Airfoil(name="", coordinates=_outline(camber, thickness_ratio, flapped))
    normal = airfoil.normalize(return_dict=True)
    kulfan = normal["airfoil"].to_kulfan_airfoil(normalize_coordinates=False)
    return np.concatenate(
        [
            kulfan.upper_weights,
            kulfan.lower_weights,
            [
                kulfan.leading_edge_weight,
                kulfan.TE_thickness,
                normal["rotation_angle"],
                normal["scale_factor"],
            ],
        ]
    )


class _Family:
    """The shape as a linear function of camber and thickness."""

    def __init__(self, flapped):
        thin, thick = _fit(0.0, 0.10, flapped), _fit(0.0, 0.14, flapped)
        self.per_thickness = (thick - thin) / 0.04
        self.per_camber = (_fit(0.03, 0.10, flapped) - thin) / 0.03
        self.base = thin - 0.10 * self.per_thickness

    def shape(self, camber, thickness_ratio):
        return [
            base + camber * per_camber + thickness_ratio * per_thickness
            for base, per_camber, per_thickness in zip(
                self.base, self.per_camber, self.per_thickness
            )
        ]


_FAMILIES = {flapped: _Family(flapped) for flapped in (False, True)}


def section(camber, thickness_ratio, reynolds, angle, flapped=False):
    """Lift, drag, and confidence at angles of attack in degrees."""
    *weights, edge, gap, turn, scale = _FAMILIES[flapped].shape(camber, thickness_ratio)
    result = neuralfoil.get_aero_from_kulfan_parameters(
        {
            "upper_weights": weights[:8],
            "lower_weights": weights[8:],
            "leading_edge_weight": edge,
            "TE_thickness": gap,
        },
        alpha=angle + turn,
        Re=reynolds,
        model_size="large",
    )
    return result["CL"] / scale, result["CD"] / scale, result["analysis_confidence"]


def measured_share(camber, thickness_ratio, reynolds):
    """Greatest lift in wind tunnel tests, divided by that of NeuralFoil."""
    thickness = thickness_ratio / 0.12 - 1
    scale = np.log10(reynolds / 1e6)
    return np.exp(
        -0.0723 * thickness
        - 0.2121 * thickness**2
        - 0.0803 * scale
        - 0.0506 * camber / 0.04
        + 0.2192 * thickness * scale
        - 0.0957
    )
