"""Uniform tension patch test. Run with Python to regenerate study.json."""

import json
from itertools import pairwise, product
from pathlib import Path


def study():
    nodes = list(product(range(0, 41, 10), (0, 10), (0, 10)))
    # Each brick shares a body diagonal from local corner 0 to 7.
    # Visit its six other corners in cyclic order, keeping the same face
    # diagonal on either side of every brick interface.
    ring = (4, 6, 2, 3, 1, 5, 4)
    tetrahedra = [
        [i, i + a, i + b, i + 7]
        for i in range(0, 16, 4)
        for a, b in pairwise(ring)
    ]
    supports = [
        {"nodes": [i for i, p in enumerate(nodes) if p[j] == 0], "axes": axis}
        for j, axis in enumerate("xyz")
    ]

    # Each end triangle has area 50 mm^2 and distributes 500 N equally
    # to its three vertices. The face diagonal belongs to both triangles.
    loads = [
        {"nodes": [16, 19], "total_force_n": [2000 / 3, 0, 0]},
        {"nodes": [17, 18], "total_force_n": [1000 / 3, 0, 0]},
    ]
    return {
        "schema": "tcad.solid/1",
        "nodes_mm": nodes,
        "tetrahedra": tetrahedra,
        "material": {"young_modulus_mpa": 200000, "poisson_ratio": 0.3, "yield_strength_mpa": 250},
        "supports": supports,
        "loads": loads,
        "displacement_references": [
            {"node": 19, "axis": "x", "kind": "analytical", "source": "Axial extension F L / (A E)",
             "expected_mm": 0.002, "tolerance_mm": 1e-9},
        ],
        "provenance": {
            "geometry": "Synthetic 40 x 10 x 10 mm block, four cubes split into six tetrahedra each.",
            "material": "Illustrative isotropic constants for a numerical patch test. No measurements.",
            "supports": "Zero normal displacement on the three coordinate planes allows lateral contraction.",
            "loads": "Uniform 10 MPa tension on the x = 40 mm face. Expected extension 0.002 mm and reaction -1000 N along x.",
        },
    }


if __name__ == "__main__":
    Path(__file__).with_name("study.json").write_bytes((json.dumps(study(), indent=2) + "\n").encode())
