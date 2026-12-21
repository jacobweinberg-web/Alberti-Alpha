"""Convert one STEP solid to a conforming linear volume mesh in millimetres."""

import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory


def mesh(path: Path, size_mm: float) -> dict:
    """Run the native mesher outside the solver process and its global CAD state."""
    if type(size_mm) not in (float, int) or not math.isfinite(size_mm) or size_mm <= 0:
        raise ValueError("Provide a positive, finite mesh size in mm")
    with TemporaryDirectory(prefix="tcad-mesh-") as directory:
        source = Path(directory) / "part.step"
        with path.open("rb") as stream:
            raw = stream.read(64 * 1024 * 1024 + 1)
        if not raw or len(raw) > 64 * 1024 * 1024:
            raise ValueError("Expected a nonempty STEP file up to 64 MiB")
        source.write_bytes(raw)
        output = Path(directory) / "mesh.json"
        try:
            child = subprocess.run(
                [sys.executable, "-I", str(Path(__file__).resolve()), str(source), str(size_mm), str(output)],
                cwd=directory, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=90,
            )
        except subprocess.TimeoutExpired as exc:
            raise ValueError("Meshing exceeded 90 s. Simplify the geometry or increase size_mm") from exc
        if not output.exists():
            raise ValueError("Gmsh exited without a mesh. Check installation and STEP geometry")
        result = json.loads(output.read_bytes())
        if child.returncode or "error" in result:
            raise ValueError(result.get("error", "Gmsh could not finish the STEP mesh"))
        return {**result, "step_sha256": hashlib.sha256(raw).hexdigest()}


def _generate(path: str, size: float) -> dict:
    try:
        import gmsh
    except ImportError as exc:
        raise ValueError('Install the mesh extra for STEP studies (uv run --extra mesh tcad structures ...)') from exc
    import numpy as np

    gmsh.initialize(readConfigFiles=False, interruptible=False)
    try:
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.option.setNumber("General.NumThreads", 1)
        gmsh.option.setString("Geometry.OCCTargetUnit", "MM")
        model = gmsh.model
        model.add("solid")
        model.occ.importShapes(path, highestDimOnly=False, format="step")
        model.occ.synchronize()
        solids = model.getEntities(3)
        if len(solids) != 1:
            raise ValueError("Expected a single solid in the STEP file")
        boundary = solids
        for dim in (2, 1, 0):
            boundary = list(set(model.getBoundary(boundary, combined=False, oriented=False)))
            if set(boundary) != set(model.getEntities(dim)):
                raise ValueError("Remove stray surfaces, edges or points outside the STEP solid")
        volume = model.occ.getMass(*solids[0])
        area = sum(model.occ.getMass(*face) for face in model.getEntities(2))
        if not math.isfinite(volume) or volume <= 0 or not math.isfinite(area) or area <= 0:
            raise ValueError("STEP solid has invalid volume or surface area")
        if size < max((volume / 25000)**(1/3), math.sqrt(area / 25000)):
            raise ValueError("Requested mesh is too dense. Increase size_mm")
        gmsh.option.setNumber("Mesh.MeshSizeMax", size)
        gmsh.option.setNumber("Mesh.MeshSizeMin", size)
        gmsh.option.setNumber("Mesh.MinimumCirclePoints", 24)
        gmsh.option.setNumber("Mesh.ElementOrder", 1)
        model.mesh.generate(3)
        kinds, _, connectivity = model.mesh.getElements(3)
        if list(kinds) != [4]:
            raise ValueError("Expected a nonempty mesh of first-order tetrahedra")
        tags, coords, _ = model.mesh.getNodes()
        cells = connectivity[0].reshape(-1, 4)
        if len(tags) > 5000 or len(cells) > 25000:
            raise ValueError("Mesh exceeds 5000 nodes or 25000 cells. Increase size_mm or simplify the solid")
        indices = {tag: i for i, tag in enumerate(tags)}
        tets = np.array([[indices[tag] for tag in cell] for cell in cells])
        points = coords.reshape(-1, 3)
        corners = points[tets]
        volumes = np.linalg.det(corners[:, 1:] - corners[:, :1]) / 6
        if not np.isfinite(volumes).all() or np.any(volumes <= 0):
            raise ValueError("Invalid or inverted elements. Reduce size_mm or repair the solid")
        mesh_volume = float(volumes.sum())
        error = abs(mesh_volume / volume - 1)
        if error > 0.01:
            raise ValueError(f"Mesh volume differs from STEP by {error:.2%} (limit 1%). Reduce size_mm")
        return {
            "nodes_mm": points.tolist(), "tetrahedra": tets.tolist(),
            "volume_mm3": volume, "mesh_volume_mm3": mesh_volume, "relative_volume_error": error,
            "gmsh_version": gmsh.__version__,
        }
    finally:
        gmsh.finalize()


if __name__ == "__main__":
    target = Path(sys.argv[3])
    try:
        result = _generate(sys.argv[1], float(sys.argv[2]))
        target.write_text(json.dumps(result, allow_nan=False), encoding="utf8")
    except Exception as exc:
        target.write_text(json.dumps({"error": f"STEP meshing failed: {str(exc)[:400]}"}), encoding="utf8")
        sys.exit(2)
