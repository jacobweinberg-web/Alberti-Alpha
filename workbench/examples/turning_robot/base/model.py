from build123d import Axis, Plane, Rot, Solid, Wire

from tcad import Model

BORE, RECESS, LEDGE, SEAT = 6.4, 11, 5, 26
FOOT, TOWER, SHOULDER, RIM_Z = 29, 19, 12, 25.5
SLOT_IN, SLOT_OUT, SLOT_Z, SWEEP = 13.5, 17.5, 22, 130
START = 90 - SWEEP / 2


def cyl(r, bottom, top):
    return Solid.make_cylinder(r, top - bottom, Plane((0, 0, bottom)))


def sectors(profile, start, sweep, count):
    wire = Wire.make_polygon((r, 0, z) for r, z in profile)
    step = sweep / count
    sector = Solid.revolve(wire, step, Axis.Z)
    return [Rot(Z=start + i * step) * sector for i in range(count)]


def collision_parts():
    # The 90-degree foot sectors clear the hooks even along their inner chords.
    foot = [(RECESS, 0), (FOOT, 0), (FOOT, 4), (27, 7.2), (TOWER, 16.2),
            (TOWER, SLOT_Z), (RECESS, SLOT_Z)]
    parts = sectors(foot, 0, 360, 4)
    # Preserve both radial stop faces. At most 26 degrees per bearing sector
    # leaves the inside chord at radius 6.24, outside the 6 mm shaft.
    for radius, start, sweep, count in (
        (SLOT_IN, START, SWEEP, 5),
        (TOWER, START + SWEEP, 360 - SWEEP, 9),
    ):
        profile = [(BORE, LEDGE), (radius, LEDGE), (radius, RIM_Z),
                   (SHOULDER, RIM_Z), (SHOULDER, SEAT), (BORE, SEAT)]
        parts.extend(sectors(profile, start, sweep, count))
    rim = [(SLOT_OUT, SLOT_Z), (TOWER, SLOT_Z), (TOWER, RIM_Z), (SLOT_OUT, RIM_Z)]
    return parts + sectors(rim, START, SWEEP, 6)


def build():
    model = Model()
    foot = cyl(FOOT, 0, 4)
    foot = foot.fillet(1.1, foot.edges().filter_by_position(Axis.Z, 4, 4))
    body = foot + cyl(26, 3, 5.5) + cyl(27, 5.4, 7.2)
    body += Solid.make_cone(26, TOWER, 9, Plane((0, 0, 7.2)))
    body += cyl(TOWER, 16, 18) + cyl(18.3, 17.8, 20) + cyl(TOWER, 19.8, RIM_Z)
    body += cyl(SHOULDER, 25, SEAT)
    body -= cyl(BORE, -1, SEAT + 1) + cyl(RECESS, -2, LEDGE)
    arc = Rot(Z=START) * Solid.make_cylinder(SLOT_OUT, 6, Plane((0, 0, SLOT_Z)), SWEEP)
    body -= arc - cyl(SLOT_IN, 20, 29)
    model.tag("shoulder", body.faces().sort_by(Axis.Z)[-1])
    model.tag("ledge", body.faces().filter_by_position(Axis.Z, LEDGE, LEDGE))
    model.part = body
    return model
