"""Probe the placed robot solids for a running fit about the reported hinge."""

from itertools import pairwise
from math import cos, hypot, sin, tau

from build123d import GeomType
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Section
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.gp import gp_Dir, gp_Pln, gp_Pnt
from OCP.TopAbs import TopAbs_IN, TopAbs_OUT

EPS = 1e-5


def _cylinders(part, x, y, outward):
    groups = {}
    for face in part.faces():
        if face.geom_type != GeomType.CYLINDER:
            continue
        cylinder = BRepAdaptor_Surface(face.wrapped).Cylinder()
        origin, axis = cylinder.Location(), cylinder.Axis().Direction()
        if hypot(axis.X(), axis.Y()) > EPS or hypot(origin.X() - x, origin.Y() - y) > EPS:
            continue
        point, normal = face.position_at(.5, .5), face.normal_at()
        if ((point.X - x) * normal.X + (point.Y - y) * normal.Y > 0) == outward:
            groups.setdefault(cylinder.Radius(), []).append(face)
    return groups


def _full_circle(faces, radius, z):
    plane = gp_Pln(gp_Pnt(0, 0, z), gp_Dir(0, 0, 1))
    length = 0
    for face in faces:
        section = BRepAlgoAPI_Section(face.wrapped, plane)
        props = GProp_GProps()
        BRepGProp.LinearProperties_s(section.Shape(), props)
        length += props.Mass()
    return abs(length - tau * radius) < EPS


def _bands(outer, inner, post, bore):
    # A single trimmed face can include the unbroken band and split snap fingers.
    levels = sorted({v.Z for f in outer + inner for v in f.vertices()})
    for low, high in pairwise(levels):
        if high - low > EPS:
            zs = [low + t * (high - low) for t in (.25, .75)]
            if all(_full_circle(outer, post, z) and _full_circle(inner, bore, z) for z in zs):
                yield zs


def _running_fit(shaft, sleeve, x, y, z, post, bore):
    offset = min(.02, (bore - post) / 4)
    for i in range(12):
        a = tau * i / 12
        for r in (post - offset, post + offset, (post + bore) / 2, bore - offset, bore + offset):
            point = gp_Pnt(x + r * cos(a), y + r * sin(a), z)
            shaft.Perform(point, 1e-7)
            sleeve.Perform(point, 1e-7)
            if (shaft.State() != (TopAbs_IN if r < post else TopAbs_OUT)
                    or sleeve.State() != (TopAbs_IN if r > bore else TopAbs_OUT)):
                return False
    return True


def journal(parts, hinge):
    """Return the fit check and nearest measured radial gap across complete circular bands."""
    if not hinge or hypot(*hinge["axis"][:2]) > EPS or abs(hinge["axis"][2]) < 1 - EPS:
        return False, {"nearest_coaxial_gap_mm": None}
    x, y, _ = hinge["origin_mm"]
    nearest, passed = None, False
    for a, b in (("head", "base"), ("base", "head")):
        for post, outer in _cylinders(parts[a], x, y, True).items():
            if abs(post - 6) > EPS:
                continue
            shaft = BRepClass3d_SolidClassifier(parts[a].solids()[0].wrapped)
            sleeve = BRepClass3d_SolidClassifier(parts[b].solids()[0].wrapped)
            for bore, inner in _cylinders(parts[b], x, y, False).items():
                gap = bore - post
                if nearest is not None and abs(gap) > abs(nearest):
                    continue
                for zs in _bands(outer, inner, post, bore):
                    nearest = gap
                    passed = gap > EPS and all(_running_fit(shaft, sleeve, x, y, z, post, bore) for z in zs)
                    if passed:
                        break
    return passed, {"nearest_coaxial_gap_mm": nearest}
