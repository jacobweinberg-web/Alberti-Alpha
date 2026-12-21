"""Rebuild the compact P0 / smooth-pin trials and check the rig and contact in series."""
import argparse
import hashlib
import io
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np
from scipy.signal import savgol_filter

from alberti_physics.contact_calibration import Measurements, fit


ROOT = "DATA_Zenodo/2. Slip-initiation measurements/"
CONTACT = "2.1 Measurements/2.1.01 50N_1s_CATP0_1mms_S.csv"
RIG_X = "2.2 Calibration/2.2.01 Calibration_X.csv"
RIG_Z = "2.2 Calibration/2.2.02 Calibration_Z.csv"
DIGESTS = {
    CONTACT: "f930ca83cdb20faca5111b2e141a66ac135c0d645d58c0852f98e015dfdac357",
    RIG_X: "4f9e45cbde127c58216dd22deea0c5cf49a64449fa1f2ec75b463f4c2c7acaa2",
    RIG_Z: "dba5a0345f205afa7415e03d78d4a248e7d92b8975c6a7dee520fc74ef3fdb09",
}


def steps(archive, name):
    with archive.open(ROOT + name) as member:
        raw = member.read(1_000_000)
    if hashlib.sha256(raw).hexdigest() != DIGESTS[name]:
        raise ValueError(f"Unexpected raw file for {name}")
    # Each Bruker step has a local clock and its own metadata, header and units.
    for block in raw.decode("latin1").split("Step No. ")[1:]:
        rows = block.split("sec,N,N,mm", 1)[1].splitlines()[1:]
        yield np.loadtxt(io.StringIO("\n".join(rows)), delimiter=",").T


def compliance(archive, name, force, position, upper):
    ramp = next(steps(archive, name))
    load = ramp[force]
    use = (abs(load) >= 10) & (abs(load) <= upper)
    return float(np.polyfit(load[use], ramp[position, use], 1)[0])


def compression(ramp, cz):
    time, _, force, z = ramp[:4]
    # Average adjacent positions before differencing. Fit the response above
    # a measured preload so no contact-origin or Hertz exponent is assumed.
    indices = np.flatnonzero((force >= 10) & (force <= 50))
    windows = np.array_split(indices, 10)
    t, n, pos = np.array([[a[w].mean() for w in windows] for a in (time, force, z)])
    travel = pos - pos[0]
    depth = travel - cz*(n - n[0])
    samples = [dict(indentation_mm=round(float(d), 7), rate_mm_s=round(float(v), 7),
                    normal_n=round(float(f), 7))
               for d, v, f in zip(depth, np.gradient(depth, t), n, strict=True)]
    return dict(kind="compression", preload_n=samples[0]["normal_n"], samples=samples[1:]), travel, n


def friction(step, cx):
    # Exclude deceleration and unloading, where the normal force approaches zero.
    t, fx, fz, _, x = step[:5, step[0] <= 15]
    travel = x[0] - x - cx*(fx[0] - fx)
    ratio = savgol_filter(abs(fx)/fz, 31, 2)
    peak = 15 + np.argmax(ratio[15:-15])
    onset = dict(kind="breakaway", samples=[
        dict(normal_n=float(fz[peak]), threshold_n=round(float(fz[peak]*ratio[peak]), 7))])
    samples = []
    for start in range(6, 14):
        window = (travel >= start) & (travel < start + 1)
        speed = np.polyfit(t[window], travel[window], 1)[0]
        samples.append(dict(speed_mm_s=round(float(speed), 7),
                            normal_n=round(float(fz[window].mean()), 7),
                            tangent_n=round(float(fx[window].mean()), 7)))
    return onset, dict(kind="sliding", samples=samples)


def check_location(spec, run, travel, force, cz):
    trials = [t.model_copy(update={"role": "held_out" if t.run_id == run else "fit"}) for t in spec.traces]
    result = fit(spec.model_copy(update={"traces": trials}))
    # The same residual in machine coordinates is smaller by 1/(1 + k*Cz).
    # Only the initial preload enters this prediction after window selection.
    k = result["parameters"]["stiffness_n_m"]
    error = force[0] + travel[1:]/(cz + 1000/k) - force[1:]
    return dict(parameters=result["parameters"],
                held_out=[t for t in result["traces"] if t["role"] == "held_out"],
                raw_travel=dict(samples=len(error), rms_n=float(np.sqrt(np.mean(error**2))),
                                max_abs_n=float(abs(error).max())))


def compare(path, out=None):
    traces = []
    machine = {}
    with ZipFile(path) as archive:
        cx = compliance(archive, RIG_X, 1, 4, 85)
        cz = compliance(archive, RIG_Z, 2, 3, 50)
        data = steps(archive, CONTACT)
        for i, (ramp, _, lateral) in enumerate(zip(data, data, data, strict=True), 1):
            push, travel, force = compression(ramp, cz)
            machine[f"p0-{i}"] = travel, force
            for trial in (push, *friction(lateral, cx)):
                traces.append(dict(id=f"p0-{i}-{trial['kind']}", run_id=f"p0-{i}",
                                   role="fit" if i < 3 else "held_out", **trial))
    spec = Measurements(
        protocol="alberti.contact/1", normal_model="spring", friction_speed_m_s=.0001,
        source=dict(description="Zurek, Rebenda, Vrbka and Hartl (2026), doi:10.5281/zenodo.22671100, "
                                "CC BY 4.0. Derived means and peak ratios from 2.1.01, 2.2.01 and 2.2.02.",
                    instrument="Bruker UMT TriboLab, DFH-100G, rigid steel compliance correction",
                    recorded="2026-05-20", synthetic=False),
        interface="P0 rubber bonded to PMMA, smooth spherical polyester pin, 20 mm radius",
        conditions="Three fresh locations. Nominal 0.3 mm/s approach, 50 N hold for 1 s, 1 mm/s lateral. "
                   "Preloaded ramp, peak resistance proxy and 6 to 14 mm sliding windows. "
                   "Pin speed is a slip proxy. No independent interface motion or impact damping.",
        traces=traces)
    folds = {key: check_location(spec, key, x, n, cz) for key, (x, n) in machine.items()}
    if out is not None:
        out.write_text(spec.model_dump_json(indent=2) + "\n", encoding="utf-8")
    return dict(member_sha256=DIGESTS, rig_mm_per_n=dict(x=cx, z=cz),
                leave_one_location_out=folds, calibration=fit(spec), engineering_verification=False)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path, help="Original DATA_Zenodo.zip")
    parser.add_argument("--out", type=Path, help="Write compact contact trials as JSON")
    print(json.dumps(compare(**vars(parser.parse_args())), indent=2, allow_nan=False))
