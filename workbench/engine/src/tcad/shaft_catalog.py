"""Nominal catalog suggestions for one shaft. Installed geometry is checked separately."""

from itertools import chain

from tcad import parts_index
from tcad.parts.bearing.b608 import model as b608
from tcad.parts.bearing.b625 import model as b625


def shaft_dimensions(shaft_id: str) -> dict:
    for part in parts_index.rotating():
        if part["id"] == shaft_id and shaft_id.startswith("shaft/"):
            return part["dimensions_mm"]
    raise ValueError(f"Unknown shaft {shaft_id!r}. Choose an ID from tcad parts shaft.")


def _bearings():
    for key, model in (("bearing/b608", b608), ("bearing/b625", b625)):
        yield dict(id=key, dimensions_mm=dict(bore=model.BORE, outer_diameter=model.OUTER, length=model.WIDTH))


def mates(shaft_id: str) -> list[dict]:
    """Select matching interfaces by nominal diameter and available axial length."""
    shaft = shaft_dimensions(shaft_id)
    diameter = shaft["diameter"]
    land = shaft.get("groove_start", shaft["length"])
    matches = []
    for part in chain(_bearings(), parts_index.rotating(), parts_index.frame()):
        family = part["id"].split("/")[0]
        dims = part["dimensions_mm"]
        row = dict(id=part["id"], family=family, dimensions_mm=dims, ends=[])
        if family == "coupler":
            ends = [end for end in ("input", "output") if dims[f"{end}_bore"] == diameter]
            depth = dims["length"] / 2
            if not ends or depth > land:
                continue
            row.update(ends=ends, engagement_mm=depth,
                       placement=f"Insert the plain shaft end {depth:g} mm to the midpoint. "
                                 "Input at local Z=0, output at the other end.")
        elif family == "retaining_ring":
            if (dims["shaft_diameter"] != diameter or dims["bore"] != shaft.get("groove_diameter")
                    or dims["length"] > shaft["groove_width"]):
                continue
            base = shaft["groove_start"] + (shaft["groove_width"] - dims["length"]) / 2
            row.update(groove_base_z_mm=base,
                       placement=f"Center in groove with ring base at shaft Z={base:g} mm and axes aligned.")
        elif family in ("bearing", "linear_bearing", "bushing", "collar"):
            if dims["bore"] != diameter or dims["length"] > land:
                continue
            row["placement"] = (f"Align axes and keep the entire {dims['length']:g} mm bore "
                                f"within shaft Z=0 to {land:g} mm.")
        else:
            continue
        matches.append(row)
    return matches


def recommendations(spec):
    catalog = spec.bought.catalog if spec.bought else ""
    if not catalog.startswith("shaft/"):
        return {}
    try:
        return {"nominal_mates": mates(catalog)}
    except ValueError:
        return {"nominal_mates": []}
