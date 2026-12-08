"""Parameter table with provenance (SI units throughout).

Every physical parameter carries one of the provenance tags the course spec
asks for: "literature" (with a reference), "measured", or "calibrated".
Two extra tags cover things that are not physical inputs: "constant"
(physical constants) and "numerical" (solver settings).

Nothing here is measured or calibrated yet. Values tagged "literature" for the
sheet are the "original robot" of Hu et al. 2018; the supplied sample is said
to follow that design, but its L, w, t still need to be measured.
"""
from dataclasses import dataclass

import numpy as np

SOURCES = ("literature", "measured", "calibrated", "constant", "numerical")

HU_SI = "Hu, Lum, Mastrangeli, Sitti, Nature 554, 81-85 (2018), SI"


@dataclass(frozen=True)
class Param:
    value: float
    unit: str
    source: str
    ref: str = ""
    note: str = ""


PARAMS = {
    # ---- sheet robot ("original robot" in Hu et al.)
    "L": Param(3.7e-3, "m", "literature", HU_SI + " S1A", "length; measure the supplied sample"),
    "w": Param(1.5e-3, "m", "literature", HU_SI + " S1A", "width; measure the supplied sample"),
    "t": Param(185e-6, "m", "literature", HU_SI + " S1A", "thickness (h in the paper)"),
    "E": Param(8.45e4, "Pa", "literature", HU_SI + " Table S2",
               "effective Young's modulus, +/- 2.5e3 Pa; calibration candidate"),
    "rho": Param(1860.0, "kg/m^3", "literature", HU_SI + " Table S2", "effective density"),
    "M": Param(62000.0, "A/m", "literature", HU_SI + " Table S2",
               "magnetization magnitude, +/- 10000 A/m; calibration candidate"),
    "beta_R": Param(np.deg2rad(45.0), "rad", "literature", HU_SI + " S1A",
                    "phase shift of the harmonic profile, Eq. (S3.1)"),
    "size_factor": Param(1.25, "-", "calibrated",
                         "fit to the robot's travel per magnet turn in the 3 December 2026 recording",
                         "effective size: multiplies L, w and t together when the model is compared with "
                         "the hardware; then checked on the two 8 December 2026 recordings; not a measured "
                         "dimension (the sample is 3.7 x 1.5 x 0.185 mm by design)"),
    # ---- actuation magnet
    "magnet_side": Param(19.05e-3, "m", "literature", "course project description v1.0",
                         "3/4 inch N52 cube"),
    "magnet_Br": Param(1.45, "T", "literature",
                       "nominal N52 grade remanence, 1.43 to 1.48 T",
                       "vendor datasheet not checked yet; calibrate against the Infineon sensor"),
    # ---- constants and solver settings
    "g": Param(9.81, "m/s^2", "constant"),
    "ground_K": Param(1.0e6, "N/m^2", "numerical", "",
                      "ground penalty stiffness per unit length; about 90 N/m "
                      "per node at N = 40, so a curled sheet standing on one "
                      "node under 10x its weight sinks about 1% of t"),
}


def value(name):
    return PARAMS[name].value
