"""Predict one planar swing from the undeformed solids of a rigid assembly."""
import math
from dataclasses import dataclass
from pathlib import Path
from tempfile import TemporaryDirectory

from .rocking import _pivot_swing


def _positive(value):
    return type(value) in (int, float) and 0 < value < math.inf


@dataclass(frozen=True)
class Support:
    """World X pivots. Arms are signed Y offsets from the upright mass centre."""

    mass_kg: float
    negative_arm_m: float
    positive_arm_m: float
    height_m: float
    inertia_per_kg_m2: float

    def __post_init__(self):
        if (type(self.negative_arm_m) not in (int, float)
                or not all(_positive(v) for v in (self.mass_kg, -self.negative_arm_m,
                           self.positive_arm_m, self.height_m, self.inertia_per_kg_m2))):
            raise ValueError("Expected positive mass and inertia with the mass centre above and between pivots")

    def swing(self, angle_rad, *, gravity_m_s2=9.81, static_friction=None):
        """Release at rest. A positive rotation about X loads the negative Y pivot."""
        if (type(angle_rad) not in (int, float) or not 0 < abs(angle_rad) < math.pi/2
                or not _positive(gravity_m_s2)):
            raise ValueError("Expected a nonzero release below 90 degrees and positive gravity")
        a, b = -self.negative_arm_m, self.positive_arm_m
        if angle_rad < 0:
            a, b = b, a
        h = self.height_m
        k = self.inertia_per_kg_m2 + h*h
        result = _pivot_swing(a, b, h, k, abs(angle_rad), gravity_m_s2,
                              static_friction=static_friction)
        result.update(first_barrier_rad=math.copysign(math.atan2(a, h), angle_rad),
                      opposite_barrier_rad=math.copysign(math.atan2(b, h), -angle_rad))
        if result["status"] == "complete":
            result["peak_deg"] = math.copysign(result["peak_deg"], -angle_rad)
        return result


def from_solids(solids):
    """Input (world-space CAD part in mm, density in g/cm³) pairs must be bonded and disjoint."""
    from build123d import GeomType, Location
    from tcad.inertia import inertia_g_mm2
    from tcad.pipeline import _box, _FLOOR_TOUCH_MM

    components = []
    for shape, density in solids:
        if not _positive(density):
            raise ValueError("Expected positive material density in g/cm³")
        grams = shape.volume * density / 1000
        if not _positive(grams) or not shape.is_valid:
            raise ValueError("Expected valid CAD solids with positive volume")
        components.append((shape, grams))
    if not components:
        raise ValueError("Expected at least one CAD solid")
    total = math.fsum(mass for _, mass in components)
    weights = [(tuple(shape.center()), mass) for shape, mass in components]
    centre = tuple(math.fsum(p[i]*m for p, m in weights)/total for i in range(3))
    tensor = inertia_g_mm2(centre, components)
    if tensor is None:
        raise ValueError("Could not establish central CAD inertia")
    if any(abs(tensor[0][i]) > 1e-6*math.sqrt(tensor[0][0]*tensor[i][i]) for i in (1, 2)):
        raise ValueError("World X must be a principal axis for planar rocking")

    eps = _FLOOR_TOUCH_MM
    x, y, z = centre
    floor = min(_box(shape.wrapped)[0][2] for shape, _ in components)
    faces = [(f, _box(f.wrapped)) for shape, _ in components for f in shape.faces()
             if f.geom_type == GeomType.PLANE and f.normal_at().Z < 0]
    base = [(f, bounds) for f, bounds in faces if bounds[1][2] <= floor + eps]
    if not base:
        raise ValueError("Expected a flat floor contact")
    low = min(bounds[0][1] for _, bounds in base)
    high = max(bounds[1][1] for _, bounds in base)
    if not low + eps < y < high - eps or z <= floor + eps:
        raise ValueError("Mass centre must lie above and between the pivots")
    edges = [_box(edge.wrapped) for face, _ in base for edge in face.edges()
             if edge.geom_type == GeomType.LINE]
    for pivot in (low, high):
        span = [p[0] for edge in edges if all(abs(q[1]-pivot) <= eps for q in edge) for p in edge]
        if not span or not min(span) + eps < x < max(span) - eps:
            raise ValueError("Both floor extremes need straight X edges straddling the mass centre")
        # Clearance divided by cos(theta) is affine in tan(theta). Checking
        # the end pose catches overhangs that would change the active pivot.
        barrier = math.atan2(y - pivot, z - floor)
        pose = Location((0, 0, 0), (1, 0, 0), math.degrees(barrier)) * Location((0, -pivot, -floor))
        if any(_box(shape.wrapped.Moved(pose.wrapped))[0][2] < -eps for shape, _ in components):
            raise ValueError("Another part would touch the floor before the tipping barrier")
    return Support(total/1000, (low-y)/1000, (high-y)/1000, (z-floor)/1000,
                   tensor[0][0]/total*1e-6)


def from_design(root: Path):
    """Rebuild trusted TCAD sources in a temporary copy. Return support and input evidence."""
    from tcad import history
    from tcad.pipeline import BUILD_DIR, run
    from tcad.schema import load_design

    tree = load_design(root)
    spec = tree.spec
    if (spec.mounted or spec.gear_train or spec.shaft_network or spec.transmission
            or spec.simulation_inputs() or any(c.hinge or c.slide or c.contact for c in spec.connections)):
        raise ValueError("Expected one free rigid body without joints, loose contacts or imposed motion")
    connected = {spec.subsystems[0]}
    while True:
        more = {p for c in spec.connections if connected.intersection(c.pieces) for p in c.pieces}
        if more <= connected:
            break
        connected.update(more)
    if any(node.spec.source and node.spec.id not in connected for node in tree.walk()):
        raise ValueError("All solids must be joined by fixed connections")

    built = {}
    with TemporaryDirectory() as temp:
        files = [p for p in history.design_files(tree) if not p.startswith(f"{BUILD_DIR}/")]
        history._copy(tree.root, files, Path(temp))
        report, _ = run(Path(temp), on_built=built.update)
    data = report.to_json()
    issues = [row for row in data["checks"] if row["status"] != "pass"]
    for row in report.checks:
        if row.status != "pass" and row.kind in {"rebuild", "engine", "connection", "interference", "fasten"}:
            raise ValueError(f"Cannot use this build ({row.id}): {row.detail}")
    if not built or report.mass_g is None:
        raise ValueError("Incomplete or changed CAD source during rebuild")

    solids, materials = [], []
    for item in built.values():
        if item.part is None:
            continue
        material = item.node.spec.material
        solids.append((item.placed(), material.density_g_cm3))
        materials.append(dict(piece=item.id, material=material.name, density_g_cm3=material.density_g_cm3,
                              volume_mm3=item.part.volume, hardware_g=sum(f.mass for f in item.hardware)))
        for f in item.hardware:
            solids.append((item.world * f.pose * f.shape, 1000*f.mass/f.shape.volume))
    support = from_solids(solids)
    if not math.isclose(report.mass_g, support.mass_kg*1000):
        raise ValueError("CAD mass disagrees with material-weighted assembly")
    return support, dict(design=report.design, source_sha256=report.source_sha256,
                         build_verdict=data["verdict"], build_issues=issues, materials=materials)
