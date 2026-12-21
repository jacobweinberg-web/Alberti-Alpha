"""Dimensions and provenance for generated purchased parts."""
from math import pi

from tcad import hardware
from tcad.frame_parts import _pattern


def _mount(dims):
    pattern = dict(hole_diameter_mm=dims["hole"], holes="mount_holes", positions_mm=_pattern(dims["pitch"]))
    return [dict(type="mechanical_mount", id="mount", face="mount", bolt_pattern=pattern)]


def frame():
    alloy = dict(material="Aluminum", density=2.7, source="Generic layout dimensions")
    for length in (100, 150, 200, 250, 300, 400, 500):
        yield dict(id=f"extrusion/p2020x{length}", name=f"2020 aluminum T-slot extrusion {length} mm",
                   dimensions_mm=dict(width=20, length=length, bore=4.2, slot=6.2, cavity=9.4, lip=1.6, depth=5),
                   purpose="Centered on Z, base at Z=0. Four open T-slots run along Z.",
                   limitations="Generic solid web and sharp corners. Check slot profile, mass and stiffness.", **alloy)
    for size, bore in [(3, 2.5), (4, 3.3), (5, 4.2)]:
        yield dict(id=f"tnut/m{size}_2020", name=f"M{size} T-slot nut for 2020 aluminum extrusion",
                   dimensions_mm=dict(width=9, length=14, thickness=3.2, neck=5.8, rise=1.4, bore=bore),
                   purpose="Thread axis +Z. Length along Y. Slide in from the extrusion end.",
                   material="Steel", density=7.85, source="Generic layout dimensions",
                   limitations="Tap-drill bore only. Check thread engagement and actual slot profile.")
    for a, b in [(5, 5), (5, 8), (5, 10), (8, 8), (8, 10), (10, 10)]:
        yield dict(id=f"coupler/rigid_{a}x{b}", name=f"Rigid shaft coupler {a} to {b} mm",
                   dimensions_mm=dict(diameter=20, length=30, input_bore=a, output_bore=b, set_hole=3.3),
                   purpose="Input at Z=0, output at Z=30. Each shaft seats up to the midpoint.",
                   limitations="Nominal bores. Radial M4 tap holes only. Set screws and torque transfer omitted.", **alloy)
    for length in (34, 48):
        dims = dict(width=42.3, length=length, pilot=22, pilot_height=2, shaft=5, shaft_length=24,
                    pitch=31, hole=2.5, hole_depth=5)
        yield dict(id=f"motor/square42x{length}", name=f"Generic 42 mm stepper motor, {length} mm body",
                   dimensions_mm=dims, interfaces=_mount(dims), material="Steel and aluminum", density=3.8527,
                   source="Generic envelope using the stepper/nema17_40 mount and effective density",
                   purpose="Front mount at Z=0, body behind, shaft toward +Z.",
                   limitations="Layout only. Confirm length, mounting, wiring clearance and mass. No drive ratings.")
    for thickness in (3.5, 5.5):
        dims = dict(width=50, thickness=thickness, pitch=31, hole=3.4, pilot=22.5, reach=35, foot_pitch=24, foot_hole=5.5)
        yield dict(id=f"bracket/stepper42_{int(thickness * 10)}", name=f"42 mm stepper motor L bracket {thickness} mm",
                   dimensions_mm=dims, interfaces=_mount(dims), purpose="Mount at Z=0. Foot on +X extends behind motor.",
                   limitations="Generic square corner. Check fillets, screw length, foot access and strength.", **alloy)



def rotating():
    nsk = "https://www.oss.nsk.com/asia-pacific/6000-dgbb-sr.html"
    dold = ("https://www.dold-mechatronik.de/documents/Datasheets/Linear_Guidance/"
            "Datasheet_linear_bearing-without-housing.pdf")
    # Effective density preserves published mass despite replacing internals with an annulus.
    for code, bore, outer, length, grams in (
        ("6000", 10, 26, 8, 18), ("LM5UU", 5, 10, 15, 4),
        ("LM8UU", 8, 15, 24, 15), ("LM10UU", 10, 19, 29, 29.5),
    ):
        linear = code.startswith("LM")
        key = f"linear_bearing/{code.lower()}" if linear else "bearing/b6000"
        kind = "linear bearing" if linear else "deep groove ball bearing"
        volume = pi * (outer**2 - bore**2) * length / 4
        yield dict(id=key, name=f"{code} {kind} ({bore} x {outer} x {length} mm)",
                   dimensions_mm=dict(bore=bore, outer_diameter=outer, length=length),
                   source=dold if linear else nsk, material="Bearing assembly", density=grams * 1000 / volume,
                   limitations="Rigid envelope with catalog mass. Grooves, fits, rolling elements and ratings omitted.")

    for diameter, od, width, neck, thickness, thread in (
        (5, 8, 8, 4.5, 0.6, 3), (8, 12, 10, 7.4, 0.8, 4), (10, 14, 12, 9.2, 1, 5),
    ):
        source = "Generic design geometry. Confirm dimensions and material with supplier."
        steel = dict(source=source, material="Steel", density=7.85)
        yield dict(id=f"bushing/d{diameter}x{od}x{width}",
                   name=f"Generic plain bronze sleeve bushing ({diameter} x {od} x {width} mm)",
                   dimensions_mm=dict(bore=diameter, outer_diameter=od, length=width),
                   source=source, material="Bronze", density=8.8, limitations="Nominal bore only. Check running fit and press fit.")
        for length in (50, 100, 200):
            yield dict(id=f"shaft/d{diameter}x{length}", name=f"Generic round shaft ({diameter} x {length} mm)",
                       dimensions_mm=dict(diameter=diameter, length=length), **steel,
                       limitations="Nominal shaft. Check fit, straightness and surface finish.")
        yield dict(id=f"shaft/d{diameter}x100_grooved", name=f"Generic {diameter} mm shaft with retaining ring groove",
                   dimensions_mm=dict(diameter=diameter, length=100, groove_diameter=neck,
                                      groove_width=thickness + 0.1, groove_start=95), **steel,
                   limitations="Concept groove for the matching generic split ring. Check groove strength and tolerances.")
        yield dict(id=f"retaining_ring/d{diameter}", name=f"Generic split retaining ring for {diameter} mm grooved shaft",
                   dimensions_mm=dict(shaft_diameter=diameter, bore=neck, outer_diameter=od,
                                      length=thickness, gap=1), **steel,
                   limitations="Installed envelope only. Requires matching groove. Spring action and retention unchecked.")
        yield dict(id=f"collar/d{diameter}", name=f"Generic {diameter} mm shaft collar with radial M{thread} screw hole",
                   dimensions_mm=dict(bore=diameter, outer_diameter=2 * diameter + 2,
                                      length=width, screw_diameter=thread), **steel,
                   limitations="Smooth radial hole. Set screw, threads and holding force omitted.")



def small():
    brass = dict(material="Brass", density=8.5, source="Generic layout dimensions",
                 purpose="Base at Z=0, nominal thread bore along +Z.")
    for key, diameter, outer, height, flats in [
        ("m2", 2, 3.2, 4, 4), ("m2_5", 2.5, 4, 5, 5), ("m3", 3, 4.6, 5.7, 5.5),
        ("m4", 4, 6.3, 8, 7), ("m5", 5, 7.1, 9.5, 8),
    ]:
        yield dict(id=f"insert/{key}", name=f"M{diameter:g} brass heat-set insert", **brass,
                   dimensions_mm=dict(bore=diameter, outer_diameter=outer, height=height),
                   limitations="Smooth maximum envelope only. Verify supplier profile, pilot hole and installed fit. No thread or pull-out check.")
        for length in (6, 10, 12, 15, 20):
            yield dict(id=f"standoff/{key}x{length}", name=f"M{diameter:g} x {length} mm threaded hex standoff", **brass,
                       dimensions_mm=dict(bore=diameter, across_flats=flats, height=length),
                       limitations="Assumed through-threaded body. Confirm flats, length, usable thread depth and mass.")
    steel = dict(material="Steel", density=hardware.STEEL_G_CM3, source="Generic layout dimensions",
                 purpose="Lower seat at Z=0, axis along +Z.")
    for outer, wire, length, turns in [(6, 0.6, 12, 6), (8, 0.8, 16, 7), (10, 1, 20, 8), (12, 1.2, 25, 8), (16, 1.6, 32, 9)]:
        yield dict(id=f"spring/d{outer}x{length}", name=f"{outer} x {length} mm compression spring", **steel,
                   dimensions_mm=dict(outer_diameter=outer, wire_diameter=wire, height=length, pitch=length / turns),
                   limitations="Rigid free-length helix with ground ends. Verify end geometry, rate, solid height and travel independently.")
        yield dict(id=f"seat/d{outer}", name=f"Spring seat for {outer} mm compression spring", **steel,
                   dimensions_mm=dict(outer_diameter=outer + 4, bore=outer + 0.6, height=4, depth=2),
                   limitations="Assumed cup and radial clearance. Verify spring expansion, seating and mounting.")



def electronic():
    for board, name, source, length, width, diameter, centers, assumptions in [
        ("raspberry_pi_4", "Raspberry Pi 4 Model B",
         "https://datasheets.raspberrypi.com/rpi4/raspberry-pi-4-mechanical-drawing.pdf",
         85, 56, 2.7, [[x, y] for x in (3.5, 61.5) for y in (3.5, 52.5)], "Hole diameter assumed."),
        ("raspberry_pi_zero_2_w", "Raspberry Pi Zero 2 W",
         "https://datasheets.raspberrypi.com/rpizero2/raspberry-pi-zero-2-w-mechanical-drawing.pdf",
         65, 30, 2.7, [[x, y] for x in (3.5, 61.5) for y in (3.5, 26.5)],
         "Hole diameter and corner radius assumed. No GPIO header fitted."),
        ("arduino_uno_r3", "Arduino UNO R3",
         "https://docs.arduino.cc/resources/datasheets/A000066-datasheet.pdf",
         68.58, 53.34, 3.2, [[13.97, 2.54], [15.24, 50.8], [66.04, 7.62], [66.04, 35.56]],
         "Rectangular outline omits corner steps. Lower-left hole X estimated from drawing."),
    ]:
        yield dict(id=f"board/{board}", name=name, source=source, material="PCB assembly", density=1.85,
                   purpose="PCB underside at Z=0, mounting centers measured from the lower left of the top view.",
                   dimensions_mm=dict(board=board, length=length, width=width, thickness=1.6,
                                      hole_diameter=diameter, mount_centers=centers),
                   limitations=f"{assumptions} Approximate PCB thickness, mass and major component blocks. "
                               "Small components and underside details omitted. Verify port and cable clearance.")
