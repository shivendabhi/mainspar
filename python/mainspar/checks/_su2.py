"""Runs a round body in SU2, and reads its drag."""

import csv
import math
import tempfile
from itertools import pairwise
from pathlib import Path
from typing import Any

from ._body import Point, mesh, outline
from ._program import Program

SU2 = Program("SU2", "SU2_CFD", "https://su2code.github.io", "SU2")
MOST_STEPS = 5000
SETTINGS = """\
SOLVER= INC_RANS
KIND_TURB_MODEL= SST
SST_OPTIONS= V2003m
AXISYMMETRIC= YES
INC_DENSITY_MODEL= CONSTANT
INC_NONDIM= DIMENSIONAL
INC_DENSITY_INIT= 1.0
INC_VELOCITY_INIT= (1.0, 0.0, 0.0)
VISCOSITY_MODEL= CONSTANT_VISCOSITY
MU_CONSTANT= {viscosity}
FREESTREAM_TURBULENCEINTENSITY= 0.01
FREESTREAM_TURB2LAMVISCRATIO= 5.0
REF_AREA= {area}
REF_LENGTH= 1.0
MARKER_HEATFLUX= (body, 0.0)
MARKER_FAR= (far)
MARKER_SYM= (axis)
MARKER_PLOTTING= (body)
MARKER_MONITORING= (body)
NUM_METHOD_GRAD= GREEN_GAUSS
CONV_NUM_METHOD_FLOW= FDS
MUSCL_FLOW= YES
SLOPE_LIMITER_FLOW= VENKATAKRISHNAN
TIME_DISCRE_FLOW= EULER_IMPLICIT
CONV_NUM_METHOD_TURB= SCALAR_UPWIND
MUSCL_TURB= NO
TIME_DISCRE_TURB= EULER_IMPLICIT
CFL_REDUCTION_TURB= 1.0
CFL_NUMBER= 5.0
CFL_ADAPT= YES
CFL_ADAPT_PARAM= (0.5, 1.05, 5.0, 60.0, 0.001)
LINEAR_SOLVER= FGMRES
LINEAR_SOLVER_PREC= ILU
LINEAR_SOLVER_ERROR= 1E-2
LINEAR_SOLVER_ITER= 8
ITER= {steps}
CONV_FIELD= DRAG
CONV_STARTITER= 300
CONV_CAUCHY_ELEMS= 200
CONV_CAUCHY_EPS= 2E-5
MESH_FILENAME= mesh.su2
MESH_FORMAT= SU2
CONV_FILENAME= history
HISTORY_OUTPUT= (ITER, AERO_COEFF)
OUTPUT_FILES= (SURFACE_CSV)
SCREEN_WRT_FREQ_INNER= 500
"""


def drag_area(outside: list[Point], reynolds: float) -> float:
    """Drag of a round body, divided by dynamic pressure and by the square of its length."""
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as folder:
        (Path(folder) / "mesh.su2").write_text(mesh(outside, reynolds))
        # With the drag of a flat plate as the unit, the drag of every body is near one.
        unit = _plate_drag_area(outside, reynolds)
        settings = SETTINGS.format(viscosity=1 / reynolds, area=unit, steps=MOST_STEPS)
        (Path(folder) / "body.cfg").write_text(settings)
        SU2.run(folder, "body.cfg")
        with open(Path(folder) / "history.csv", newline="") as file:
            steps = [
                {name.strip(): value for name, value in row.items() if name}
                for row in csv.DictReader(file, skipinitialspace=True)
            ]
    drag = float(steps[-1]["CD"])
    if len(steps) >= MOST_STEPS or not math.isfinite(drag):
        raise RuntimeError(f"the flow in SU2 did not settle in {MOST_STEPS} steps")
    return drag * unit


def _plate_drag_area(outside: list[Point], reynolds: float) -> float:
    """Drag of a flat plate with the surface of the body, by the friction line of Prandtl and
    Schlichting."""
    surface = sum(math.pi * (a[1] + b[1]) * math.dist(a, b) for a, b in pairwise(outside))
    return 0.455 / math.log10(reynolds) ** 2.58 * surface


def body_drag(study: Any, aircraft: Any) -> float:
    """Drag of the body in cruise without its booms, in newtons.

    A round body with the same section area stands for it, and the drag grows with the
    perimeter."""
    body, cruise = aircraft.design.body, aircraft.cruise
    if study.style.body == "shell":
        area = math.pi / 4 * body.width * body.height
        axes = body.width / 2, body.height / 2
        perimeter = 2 * math.pi * math.sqrt((axes[0] ** 2 + axes[1] ** 2) / 2)
    else:
        area, perimeter = body.width * body.height, 2 * (body.width + body.height)
    radius = math.sqrt(area / math.pi)
    air = cruise.air
    reynolds = cruise.airspeed * body.length * air.density / air.viscosity
    pressure = air.density * cruise.airspeed**2 / 2
    found = drag_area(outline(body, radius / body.length), reynolds)
    return found * body.length**2 * pressure * perimeter / (2 * math.pi * radius)
