"""Extract pulley trials from the pinned dos Reis et al. workbook."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import statistics
import zipfile


def extract(sheet, motor, duty=90, *, startup=False):
    trials = []
    columns, command = {50: (("CA", "CN"), 127), 70: (("FA", "FN"), 178),
                        80: (("HA", "HN", "IA", "IN"), 204), 90: (("JA", "JN", "KA", "KN"), 229)}[duty]
    for kg, column in enumerate(columns, 3 if duty == 50 else 1):
        def values(offset):
            label = column[0] + chr(ord(column[1]) + offset)
            pattern = rf'<c r="{label}([0-9]+)"[^>]*><v>([^<]+)</v>'
            return {int(row): float(value) for row, value in re.findall(pattern, sheet)}

        time, count, speed, status, pwm = map(values, (0, 1, 2, 10, 11))
        mass = values(3)
        starts = [i for i in time if time[i] == 20 and time.get(i+1) == 0]
        if len(starts) < 2:
            raise ValueError(f"Missing replicates at {column}")
        for index, (start, end) in enumerate(zip(starts, starts[1:] + [max(time)+1])):
            first = next(i for i in range(start+2, end) if pwm[i] == command)
            zero = first - 1
            if (count[start] != duty or mass[start] != kg or pwm[zero] != 0 or zero + 100 >= end
                    or any(pwm[i] != command or status[i] != 1 or time[i] <= time[i-1]
                           for i in range(first, zero+101))):
                raise ValueError(f"Unexpected command at {column}{start}")
            trial = dict(id=f"{motor}-{column}{start}", mass_kg=kg)
            if duty != 90:
                window = [i for i in range(start+2, end) if 500000 <= time[i] < 1250000]
                if len(window) != 75:
                    raise ValueError(f"Missing speed samples at {column}{start}")
                intervals = range(first, max(zero + 100, window[-1]) + 1)
                if any(pwm[i] != command or status[i] != 1 or time[i] <= time[i-1] for i in intervals):
                    raise ValueError(f"Unexpected speed window at {column}{start}")
                trial["peak_counts_per_s"] = max(1e6 * abs(count[i]-count[i-1]) / (time[i]-time[i-1])
                                                 for i in intervals)
                trial["rpm"] = statistics.mean(speed[i] for i in window)
                trial["role"] = "fit" if duty == 70 or index < len(starts)//2 else "held_out"
                if kg >= 3 and (startup or trial["role"] == "held_out"):
                    stop = zero + (21 if startup else 101)
                    trial["time_us"] = [int(time[i]-time[zero]) for i in range(first, stop)]
                    trial["counts"] = [int(count[zero]-count[i]) for i in range(first, stop)]
            elif kg <= 2:
                trial["rpm"] = statistics.mean(speed[i] for i in range(first+49, first+100))
            else:
                trial["samples"] = [
                    [(time[i]-time[zero])/1e6, (count[zero]-count[i])*2*math.pi*6.1/(1800*17)]
                    for i in range(first, zero+101)
                ]
            if not startup:
                trials.append(trial)
            elif kg >= 3 and trial["role"] == "fit":
                trials.append({k: trial[k] for k in ("id", "time_us", "counts")})
    return trials


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("workbook", type=Path)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--sweep", action="store_true", help="extract the separate 50, 70 and 80 percent trials")
    group.add_argument("--startup", action="store_true", help="extract the first 20 samples of heavy training lifts")
    args = parser.parse_args()
    path = args.workbook
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    if digest != "85203c4b3ad6fbdd05221e1be7fd41ce733376c0f316d7fd5542b604a6854605":
        raise ValueError("Expected MotorsData_rev.xlsx v2")
    with zipfile.ZipFile(path) as book:
        rows = {}
        for i, m in enumerate("AB", 22):
            sheet = book.read(f"xl/worksheets/sheet{i}.xml").decode()
            if args.startup:
                rows[m] = [r for d in (50, 80) for r in extract(sheet, m, d, startup=True)]
            else:
                rows[m] = ({d: extract(sheet, m, d) for d in (50, 70, 80)} if args.sweep else extract(sheet, m))
    filename = "startup.json" if args.startup else "sweep.json" if args.sweep else "pulley.json"
    with Path(filename).open("x", encoding="utf8", newline="\n") as out:
        json.dump(dict(source="https://doi.org/10.17632/2rkpsss6fd.2", sha256=digest, motors=rows),
                  out, allow_nan=False)
        out.write("\n")
