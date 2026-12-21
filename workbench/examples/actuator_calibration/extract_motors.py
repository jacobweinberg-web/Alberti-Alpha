"""Extract published full-duty trials from MotorsData_rev.xlsx version 2."""

import hashlib
import io
import json
from pathlib import Path
import re
from statistics import mean
import sys
import zipfile


SHA256 = "85203c4b3ad6fbdd05221e1be7fd41ce733376c0f316d7fd5542b604a6854605"


def extract(sheet, motor):
    # The pinned workbook repeats a two-row header per trial, with 13 columns per load.
    traces = []
    for kg, column in enumerate(("LA", "LN", "MA", "MN"), 1):
        def values(offset):
            label = column[0] + chr(ord(column[1]) + offset)
            pattern = rf'<c r="{label}([0-9]+)"[^>]*><v>([^<]+)</v>'
            return {int(row): float(value) for row, value in re.findall(pattern, sheet)}

        time, speed, voltage, status, pwm = map(values, (0, 2, 9, 10, 11))
        starts = [row for row, value in time.items() if value == 20 and time.get(row + 1) == 0]
        for index, start in enumerate(starts):
            end = starts[index + 1] if index + 1 < len(starts) else max(time) + 1
            window = [r for r in range(start + 2, end) if 500000 <= time[r] < 1250000]
            if len(window) != 75 or any(status[r] != 1 or pwm[r] != 255 for r in window):
                raise ValueError(f"Unexpected full-duty trial {motor} {kg} kg row {start}")
            volts = mean(voltage[r] for r in window)
            traces.append({
                "id": f"{motor}-{kg}kg-{index+1}",
                "role": "fit" if kg <= 2 else "held_out",
                "note": f"StepLoaded-Motor{motor} {column}{start}, mean terminal voltage {volts:.4f} V",
                "samples": [{"load": kg * 9.81 * 0.0061, "speed": mean(speed[r] for r in window)}],
            })
    return {
        "protocol": "alberti.calibration/1",
        "actuator": {"kind": "hinge", "name": f"A58-555-1280 motor {motor}",
                     "conditions": "100% PWM, clockwise lift, nominal 12 V, 6.1 mm pulley arm"},
        "source": {"synthetic": False, "recorded": "published 2021, trial dates unknown",
                   "description": "dos Reis, Couto and Morandin Junior, doi:10.17632/2rkpsss6fd.2, CC BY 4.0. Mean 0.50 to 1.25 s per trial. See README.md.",
                   "instrument": "Arduino Mega 2560, encoder velocity at 100 Hz"},
        "units": {"load": "N m", "speed": "rpm"},
        "held_out_tolerance_speed": 40.0,
        "traces": traces,
    }


if __name__ == "__main__":
    data = Path(sys.argv[1]).read_bytes()
    if hashlib.sha256(data).hexdigest() != SHA256:
        raise ValueError("Expected MotorsData_rev.xlsx from Mendeley version 2")
    with zipfile.ZipFile(io.BytesIO(data)) as book:
        for number, motor in enumerate("AB", 22):
            result = extract(book.read(f"xl/worksheets/sheet{number}.xml").decode(), motor)
            with Path(f"motor_{motor}.json").open("x", encoding="utf-8", newline="\n") as out:
                json.dump(result, out, indent=2, allow_nan=False)
                out.write("\n")
