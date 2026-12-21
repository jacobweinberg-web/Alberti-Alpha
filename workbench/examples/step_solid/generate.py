"""Generate the example plate as a new STEP file in the working directory."""
from pathlib import Path

from build123d import Box, Cylinder, export_step

if __name__ == "__main__":
    with Path("plate.step").open("xb") as output:
        export_step(Box(40, 20, 10) - Cylinder(3, 15), output)
