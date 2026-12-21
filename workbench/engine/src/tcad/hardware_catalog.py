"""Metric hardware catalog backed by the same solids as connection fasteners."""
from __future__ import annotations

import re
from pathlib import Path

import yaml

from tcad import hardware as hw


def hardware_parts():
    for size, s in hw.SIZES.items():
        key = size.lower().replace(".", "_")
        for length in s.lengths:
            label = hw.screw_name(size, length)
            for head in ("socket", "hex"):
                if head == "hex" and size not in hw.HEX_HEIGHT:
                    continue
                if head == "socket":
                    family, name, source = "screw", "socket head cap screw", "ISO 4762:2004"
                    dims = dict(head_diameter=s.head_diameter, head_height=s.head_height,
                                socket_width=s.socket_width, socket_depth=s.socket_depth)
                else:
                    family, name = "bolt", "hex head bolt"
                    source = "https://www.ugatu.com/media/uploads/pdf/fichas-tecnicas/ISO_4017_DIN_933.pdf"
                    dims = dict(across_flats=s.nut_width, head_height=hw.HEX_HEIGHT[size])
                yield dict(id=f"{family}/{key}x{length:g}", name=f"{label} {name}", size=size,
                           dimensions_mm=dict(diameter=s.diameter, length=length, **dims),
                           source=source, fasten=dict(screw=label, head=head))
        yield dict(id=f"nut/{key}", name=f"{size} hex nut", size=size, source="ISO 4032:2012",
                   dimensions_mm=dict(bore=s.diameter, across_flats=s.nut_width, height=s.nut_height))
        for height in (s.washer_thickness, 2, 3, 5, 10):
            washer = height == s.washer_thickness
            yield dict(id=f"washer/{key}" if washer else f"spacer/{key}x{height}",
                       name=f"{size} plain washer" if washer else f"{size} x {height} mm plain spacer",
                       size=size, source="ISO 7089:2000" if washer else "Generic spacer using ISO 7089 washer diameters",
                       dimensions_mm=dict(bore=s.washer_hole, outer_diameter=s.washer_diameter, height=height))


def generated_parts():
    from tcad import parts_index

    for item in hardware_parts():
        yield item, None
    for entries in (parts_index.rotating, parts_index.small, parts_index.frame, parts_index.electronic):
        for item in entries():
            yield item, entries.__name__


def _terms(text):
    return re.sub(r"[-_]", " ", text.casefold().replace("×", "x"))


def search_parts(query: str):
    from tcad.cli import catalog, describe_part
    from tcad.shaft_catalog import mates

    if query.strip().lower().startswith("shaft/"):
        for item, _ in generated_parts():
            if item["id"] == query.strip().lower():
                yield {**item, "nominal_mates": mates(item["id"])}
                return
    terms = _terms(query).split()
    nouns = {"bolt", "screw", "nut", "washer", "spacer", "bearing", "bushing", "shaft", "ring", "collar",
             "insert", "standoff", "spring", "seat", "motor", "coupler", "bracket", "extrusion", "board"}
    terms = [term[:-1] if term.endswith("s") and term[:-1] in nouns else term for term in terms]
    for key, node in catalog().items():
        description = describe_part(node)
        if all(term in _terms(description) for term in terms):
            yield dict(id=key, name=node.spec.name, description=description, source=node.spec.bought.datasheet)
    for item, _ in generated_parts():
        text = _terms(f"{item['id']} {item['name']} {item.get('size', '')}")
        if all(re.search(rf"\b{re.escape(term)}(?![.\d])", item["name"], re.I) if term.upper() in hw.SIZES else term in text
               for term in terms):
            yield item


def materialize(root: Path, item: dict, module=None) -> Path:
    """Write only a resolved catalog entry, never interpolate a user-supplied path."""
    family, key = item["id"].split("/")
    if module is not None:
        spec = dict(schema="tcad/subsystem@0", id=f"{family}_{key}", name=item["name"],
                    purpose=item.get("purpose", item["name"]), source="model.py",
                    material=dict(name=item["material"], density_g_cm3=item["density"], made="buy"),
                    bought=dict(catalog=item["id"], datasheet=item["source"], unconfirmed=[item["limitations"]]),
                    interfaces=item.get("interfaces", []))
        # Snapshot the builder so face selections point to editable, fingerprinted design code.
        builder = Path(__file__).with_name(f"{module}_parts.py").read_text(encoding="utf-8")
        source = (builder.rstrip() + "\n\n\n"
                  f"DIMENSIONS = {item['dimensions_mm']!r}\n\n\ndef build():\n"
                  f"    return make_part({family!r}, **DIMENSIONS)\n")
        return _write_piece(root, spec, source)
    size, dims = item["size"], item["dimensions_mm"]
    shaft = family in ("screw", "bolt")
    if shaft:
        func = "hex_bolt" if family == "bolt" else "screw"
        shape = f"hardware.{func}({size!r}, {dims['length']})"
    elif family == "spacer":
        shape = f"hardware.spacer({size!r}, {dims['height']})"
    else:
        shape = f"hardware.{family}({size!r})"
    purpose = ("Under-head seat at Z=0, shank along -Z." if shaft else "Base at Z=0, axis along +Z.")
    bought = dict(catalog=item["id"], datasheet=item["source"], notes="Simplified steel geometry. No thread or load rating.")
    if family == "spacer":
        bought["unconfirmed"] = ["Generic spacer dimensions. Confirm against the selected supplier."]
    spec = dict(schema="tcad/subsystem@0", id=f"{family}_{key}", name=item["name"], purpose=purpose,
                bought=bought, source="model.py", material=dict(name="Steel", density_g_cm3=hw.STEEL_G_CM3, made="buy"))
    radius = (dims["diameter"] if shaft else dims["bore"]) / 2
    source = f"""from build123d import Axis, GeomType
from tcad import Model, hardware


def build():
    model = Model()
    part = {shape}
    planes = part.faces().filter_by(Axis.Z).sort_by(Axis.Z)
    model.tag("{"tip" if shaft else "base"}", planes[0])
    model.tag("top", planes[-1])
    model.tag("{"shank" if shaft else "bore"}", [face for face in part.faces().filter_by(GeomType.CYLINDER)
                    if abs(face.radius - {radius}) < 1e-6])
"""
    if shaft:
        source += '    model.tag("seat", [face for face in planes if abs(face.center().Z) < 1e-6])\n'
    return _write_piece(root, spec, source + "    model.part = part\n    return model\n")


def _write_piece(root, spec, source):
    folder = root / spec["id"]
    folder.mkdir()
    (folder / "subsystem.yaml").write_text(yaml.safe_dump(spec, sort_keys=False), encoding="utf-8")
    (folder / "model.py").write_text(source, encoding="utf-8")
    return folder
