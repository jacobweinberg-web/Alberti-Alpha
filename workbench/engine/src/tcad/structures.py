"""Small-rotation Euler-Bernoulli cantilever with a rectangular bilinear section."""

import math
from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, model_validator

Positive = Annotated[float, Field(gt=0)]
Nonnegative = Annotated[float, Field(ge=0)]


class Cantilever(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True, allow_inf_nan=False)

    schema_id: Literal["tcad.cantilever/1"] = Field(alias="schema")
    length_mm: Positive
    width_mm: Positive
    height_mm: Positive
    tip_force_n: Nonnegative
    young_modulus_mpa: Positive
    yield_strength_mpa: Positive
    tangent_modulus_mpa: Nonnegative
    density_kg_m3: Positive

    @model_validator(mode="after")
    def check_model(self):
        if self.length_mm < 10 * self.height_mm:
            raise ValueError("Slender beam required: length must be at least ten times height")
        if self.tangent_modulus_mpa >= self.young_modulus_mpa:
            raise ValueError("Tangent modulus must be below Young's modulus")
        return self


def _curvature_ratio(moment: float, tangent: float, yield_strain: float) -> float:
    """Invert M/My = a q + (1-a)(3 - 1/q**2)/2 beyond first yield, q = curvature / yield curvature."""
    if moment <= 1:
        return moment
    if tangent == 0 and moment >= 1.5:
        raise ValueError("Plastic collapse at or above the ideal plastic moment")

    # The bilinear law superposes a linear spring and a perfectly plastic branch.
    # Integrating the latter over the depth leaves an elastic core of height h/q.
    def load(q: float) -> float:
        return tangent * q + (1 - tangent) * (1.5 - 0.5 / q**2)

    lo = hi = 1.0
    while load(hi) < moment:
        if hi * yield_strain >= 0.01:
            raise ValueError("Surface strain exceeds the 1% small-strain limit")
        lo, hi = hi, hi * 2
    for _ in range(55):
        mid = (lo + hi) / 2
        if load(mid) < moment:
            lo = mid
        else:
            hi = mid
    return hi


def _plastic_tip(moment: float, q: float, a: float, scale: float) -> tuple[float, float]:
    """Loaded slope and displacement. Integrate in curvature space across the yielded region."""
    b = 1 - a
    # M(x)/My = m = moment * (1-x/L). Integrals of q dm and m q dm
    # include the elastic end (m <= 1), contributing 1/2 and 1/3 respectively.
    slope = 0.5 + a * (q**2 - 1) / 2 + b * (1 - 1/q)
    displacement = (
        1/3 + a*a * (q**3 - 1) / 3 + 0.75*a*b * (q**2 - 1)
        + 0.5*a*b * math.log(q) + 1.5*b*b * (1 - 1/q) + b*b * (1/q**3 - 1) / 6
    )
    return scale * slope / moment, scale * displacement / moment**2


def _solve(beam: Cantilever) -> dict:
    length, width, height = beam.length_mm, beam.width_mm, beam.height_mm
    young, strength = beam.young_modulus_mpa, beam.yield_strength_mpa
    inertia = width * height**3 / 12
    moment = beam.tip_force_n * length
    stress = moment * (height / 2) / inertia
    elastic_curve = moment / (young * inertia)
    elastic_tip = elastic_curve * length**2 / 3
    # Unloaded, uniform beam. First positive root of cos(beta) cosh(beta) = -1.
    line_mass = beam.density_kg_m3 * width * height * 1e-6
    frequency = 1.875104068711961**2 / (2 * math.pi) * math.sqrt(
        young * inertia * 1e-6 / (line_mass * (length * 1e-3)**4)
    )
    ratio = stress / strength
    a = beam.tangent_modulus_mpa / young
    yield_strain = strength / young
    if not all(math.isfinite(x) and x > 0 for x in (frequency, yield_strain, inertia, line_mass)):
        raise ValueError("Invalid section or material scale")
    if beam.tip_force_n and not all(math.isfinite(x) and x > 0 for x in (ratio, elastic_tip, elastic_curve)):
        raise ValueError("Invalid load scale")
    q = _curvature_ratio(ratio, a, yield_strain)
    if q * yield_strain > 0.01:
        raise ValueError("Surface strain exceeds the 1% small-strain limit")

    curve, surface = elastic_curve, stress
    slope, tip = elastic_curve * length / 2, elastic_tip
    if ratio > 1:
        yield_curve = 2 * yield_strain / height
        curve = q * yield_curve
        surface = strength * (1 + a * (q - 1))
        slope, relative_tip = _plastic_tip(ratio, q, a, yield_curve * length)
        tip = max(elastic_tip, relative_tip * length)
    if slope > 0.1:
        raise ValueError("Tip rotation exceeds the 0.1 rad small-rotation limit")

    # Elastic unloading removes the original linear response by superposition.
    return {
        "linear_tip_deflection_mm": elastic_tip,
        "linear_root_stress_mpa": stress,
        "first_bending_hz": frequency,
        "yield_safety_factor": strength / stress if stress else None,
        "yielded": ratio > 1,
        "tip_deflection_mm": tip,
        "tip_rotation_rad": slope,
        "residual_tip_deflection_mm": tip - elastic_tip,
        "root_stress_mpa": surface,
        "root_curvature_per_mm": curve,
        "residual_root_curvature_per_mm": curve - elastic_curve,
        "residual_root_stress_mpa": surface - stress,
    }


def analyze(data: dict) -> dict:
    """Return a bending screen for a single monotonic transverse end load, then removal."""
    beam = Cantilever.model_validate(data)
    try:
        result = _solve(beam)
    except ArithmeticError as exc:
        raise ValueError("Inputs exceed the numerical range of the beam model") from exc
    if any(isinstance(v, float) and not math.isfinite(v) for v in result.values()):
        raise ValueError("Non-finite beam result")
    return {
        "schema": "tcad.cantilever-result/1",
        "engineering_verification": False,
        "input": beam.model_dump(by_alias=True),
        "assumptions": [
            "Uniform solid rectangle, ideal clamp, transverse tip force along height. No self-weight or shear deformation.",
            "Monotonic bilinear stress-strain law with elastic unloading. No fracture, buckling, fatigue or stress concentrations.",
            "Linear stress and yield safety factor use the elastic trial. Residual stress refers to the initially tensile root face.",
            "First bending frequency in the load plane before loading, beam mass only. No attached mass or preload.",
        ],
        **result,
    }
