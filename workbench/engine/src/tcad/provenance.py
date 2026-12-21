"""Local drift detection for engineering checks, independent of Lab experiments."""

import hashlib
import json
import platform
from importlib.metadata import PackageNotFoundError, version
from pathlib import Path


def physics_identity(with_lift: bool, *, with_structures: bool = False) -> tuple[str, dict[str, str]]:
    engine = Path(__file__).resolve().parent
    files = {name: engine / name for name in (
        "pipeline.py", "manufacturing.py", "objectives.py", "schema.py", "model.py", "hardware.py", "access.py", "slide_fit.py", "operating.py", "gate.py", "pin_lock.py", "port_wall.py", "connector.py", "glb.py", "provenance.py",
        "rebuild_child.py", "lift.py", "inertia.py", "bore.py", "slot.py", "coverage.py", "calibration_evidence.py", "gears.py",
        "gear_specs.py", "gear_system.py", "rack.py", "gear_checks.py", "gear_trains.py",
        "transmission_specs.py", "transmission.py", "loop_cad.py", "screw_cad.py", "shaft_network.py",
        "cycle_pose.py", "cycle_check.py", "support.py", "hinge_fit.py",
        "shaft_catalog.py", "shaft_fit.py", "shaft_drive.py", "shaft_sequence.py", "parts_index.py",
    )}
    # Automatic drive attribution depends on equality with the shipped ratings.
    for path in (engine / "parts").glob("*/*/subsystem.yaml"):
        files[path.relative_to(engine).as_posix()] = path
    if with_structures:
        for name in ("automatic.py", "structural_study.py", "step_study.py", "step_mesh.py",
                     "solid.py", "tetra.py", "stress_view.py"):
            files[name] = engine / name
    if with_lift:
        viewer = engine.parents[3] / "packages/workbench-viewer"
        for name in ("physics.ts", "gearTrain.ts", "sharedPower.ts", "shaftNetwork.ts", "mechanismNetwork.ts", "linkage.ts", "preview.ts", "controller.ts", "supply.ts", "simulationForces.ts", "pose.ts", "inertia.ts", "drive.ts", "backlash.ts", "jointResistance.ts", "bearing.ts",
                     "networkMotor.ts", "networkStop.ts", "travelControl.ts", "inputShaft.ts", "shaftMaterial.ts", "torsionNetwork.ts", "support.ts", "effectiveMass.ts", "contactFilter.ts", "hingeHulls.ts", "joints.ts", "entity.ts", "lift.ts", "protocol.json"):
            files["viewer/" + name] = viewer / "src" / name
        for name in ("@dimforge/rapier3d-compat/package.json", "@dimforge/rapier3d-compat/rapier.cjs.js",
                     "three/package.json", "three/build/three.module.js", "three/build/three.core.js",
                     "three/examples/jsm/loaders/GLTFLoader.js", "three/examples/jsm/utils/BufferGeometryUtils.js"):
            files[name] = viewer / "node_modules" / name
    manifest = {"python": platform.python_version()}
    packages = ["build123d", "cadquery-ocp", "cadquery-ocp-novtk", "pydantic", "pyyaml", "scipy", "numpy"]
    if with_structures:
        packages.append("gmsh")
    for package in packages:
        try:
            manifest[package] = version(package)
        except PackageNotFoundError:
            if not package.startswith("cadquery-ocp"):
                manifest[package] = "unavailable"
    for name, path in files.items():
        manifest[name] = hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else "unavailable"
    return hashlib.sha256(json.dumps(manifest, sort_keys=True).encode()).hexdigest(), manifest
