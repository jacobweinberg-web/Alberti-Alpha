import hashlib
import json
import shutil
import struct
from pathlib import Path

import pytest
from build123d import import_step

from tcad.cli import main


def test_export_uses_checked_solids_and_refuses_stale_or_overwritten_packages(tmp_path: Path) -> None:
    design = shutil.copytree(
        Path(__file__).parents[2] / "examples/plate_bracket", tmp_path / "design",
        ignore=shutil.ignore_patterns("build", ".tcad", ".history", "__pycache__"),
    )
    out = tmp_path / "kit"
    spec = design / "design.yaml"
    spec.write_text(spec.read_text().rstrip() + "\n    fasten: {screw: M4, nut: true}\n")
    material = design / "base_plate/subsystem.yaml"
    material.write_text(material.read_text().replace("mass_g: 80", "mass_g: 100"))
    command = ["export", str(design), "--out", str(out)]
    assert main(command) != 0
    assert not out.exists()
    rejected_height = json.loads((design / "build/report.json").read_bytes())
    height = next(row for row in rejected_height["requirements"] if row["id"] == "REQ-HEIGHT")
    assert height["status"] == "fail" and height["value"] == pytest.approx(56)
    spec.write_text(spec.read_text().replace("max: 55", "max: 56").replace("55 mm", "56 mm"))
    assert main(command) == 0
    report = json.loads((out / "report.json").read_bytes())
    assert report == json.loads((design / "build/report.json").read_bytes())
    assert report["verdict"] == "incomplete"
    assert "Checks incomplete" in (out / "ASSEMBLY.txt").read_text(encoding="utf-8")
    bom = json.loads((out / "bom.json").read_bytes())
    assert {p["id"] for p in bom["parts"]} == {"base_plate", "bracket"}
    assembly = import_step(out / "assembly.step")
    assert bom["hardware"] == report["hardware"]
    assert sum(row["count"] for row in bom["hardware"]) == 4
    assert "2 x M4x16 screw" in (out / "ASSEMBLY.txt").read_text(encoding="utf-8")
    assert assembly.bounding_box().size.Z == pytest.approx(56)
    volume = 0.0
    for piece in bom["parts"]:
        volume += import_step(out / piece["step"]).volume
        mesh = (out / piece["stl"]).read_bytes()
        triangles = struct.unpack_from("<I", mesh, 80)[0]
        assert triangles > 0 and len(mesh) == 84 + 50 * triangles
    assert assembly.volume > volume
    manifest = json.loads((out / "manifest.json").read_bytes())
    assert manifest["schema"] == "tcad.export/1"
    assert manifest["sha256"] == {
        path.relative_to(out).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in out.rglob("*") if path.is_file() and path.name != "manifest.json"
    }

    material.write_text(material.read_text().replace("2.70", "7.85"))
    assert main(command) != 0
    assert json.loads((out / "report.json").read_bytes()) == report
    rejected = tmp_path / "rejected"
    assert main([*command[:-1], str(rejected)]) != 0
    assert not rejected.exists()
    assert json.loads((design / "build/report.json").read_bytes())["verdict"] == "failed"


def test_manufactured_parts_cannot_silently_include_a_loose_body(tmp_path):
    design = shutil.copytree(
        Path(__file__).parents[2] / "examples/tool_organizer", tmp_path / "design",
        ignore=shutil.ignore_patterns("build", ".tcad", ".history", "__pycache__"),
    )
    source = design / "holder/model.py"
    source.write_text(source.read_text().replace(
        "model.part = holder.part",
        "from build123d import Pos\n    model.part = holder.part + Box(1, 1, 1).moved(Pos(0, 0, 23))",
    ))
    out = tmp_path / "kit"
    assert main(["export", str(design), "--out", str(out)]) != 0
    report = json.loads((design / "build/report.json").read_bytes())
    row = next(row for row in report["checks"] if row["id"] == "rebuild:holder")
    assert report["verdict"] == "failed"
    assert row["status"] == "fail" and "found 2" in row["detail"]
    assert not out.exists()


def test_publish_refuses_partial_or_changed_staged_packages(tmp_path, monkeypatch):
    from tcad import manufacturing
    from tcad.pipeline import run
    from tcad.schema import SchemaError

    design = shutil.copytree(
        Path(__file__).parents[2] / "examples/tool_organizer", tmp_path / "design",
        ignore=shutil.ignore_patterns("build", ".tcad", ".history", "__pycache__"),
    )
    built = {}
    report, tree = run(design, on_built=built.update)
    write = manufacturing._write
    out = tmp_path / "kit"
    for name in ("bom.json", "ASSEMBLY.txt", "report.json", "parts/part_holder.stl", "assembly.step"):
        def broken(folder, *args):
            write(folder, *args)
            (folder / name).write_bytes(b"{}")

        monkeypatch.setattr(manufacturing, "_write", broken)
        with pytest.raises(SchemaError, match="does not match|truncated|Cannot reopen"):
            manufacturing.publish_checked(out, report, tree, built)
        assert not out.exists()

    (design / "build/model.glb").write_bytes(b"replacement model")
    with pytest.raises(SchemaError, match="Design changed"):
        manufacturing.publish_checked(out, report, tree, built)
    assert not out.exists()


def test_export_detects_wrong_geometry_and_an_open_mesh(tmp_path):
    from build123d import Box, Pos, export_step, export_stl
    from tcad.manufacturing import _verify_step, _verify_stl
    from tcad.schema import SchemaError

    part = Box(10, 20, 30)
    step = tmp_path / "part.step"
    mesh = tmp_path / "part.stl"
    shifted = part.moved(Pos(1, 0, 0))
    assert export_step(shifted, step)
    assert export_stl(shifted, mesh)
    with pytest.raises(SchemaError, match="does not match"):
        _verify_step(step, part)
    with pytest.raises(SchemaError, match="mismatched"):
        _verify_stl(mesh, part)

    data = bytearray(mesh.read_bytes()[:-50])
    struct.pack_into("<I", data, 80, (len(data) - 84) // 50)
    mesh.write_bytes(data)
    with pytest.raises(SchemaError, match="open"):
        _verify_stl(mesh, shifted)


def test_equal_mass_and_bounds_cannot_hide_relocated_bolt_holes(tmp_path):
    from build123d import Box, Cylinder, Pos, export_step, export_stl
    from tcad.manufacturing import _verify_step, _verify_stl
    from tcad.schema import SchemaError

    def plate(x, y):
        hole = Cylinder(3, 12)
        return Box(60, 60, 6) - Pos(x, y) * hole - Pos(-x, -y) * hole

    horizontal, vertical = plate(15, 0), plate(0, 15)
    for extension, write, verify in [("step", export_step, _verify_step), ("stl", export_stl, _verify_stl)]:
        path = tmp_path / f"plate.{extension}"
        assert write(vertical, path)
        verify(path, vertical)
        with pytest.raises(SchemaError, match="does not match|mismatched surface"):
            verify(path, horizontal)
