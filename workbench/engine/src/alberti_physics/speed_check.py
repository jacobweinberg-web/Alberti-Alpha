"""Count-based shaft speed comparison on synchronous, unidirectional windows."""
import hashlib
import math
from fractions import Fraction
from pathlib import Path
from typing import Literal

from pydantic import Field, field_validator, model_validator

from .calibration import MAX_INPUT_BYTES, Spec, _read


class PulseStream(Spec):
    instrument: str = Field(min_length=1, max_length=256, pattern=r"\S")
    pulses_per_rev: int = Field(gt=0, le=10**9)
    counts_per_pulse: int
    turns_per_output_rev: float = Field(gt=0)
    frequency_limit_hz: float | None = Field(default=None, gt=0)

    @field_validator("counts_per_pulse")
    @classmethod
    def count_mode(cls, value):
        if value not in (1, 2, 4):
            raise ValueError("Expected x1, x2 or x4 decoding")
        return value

    def turns(self, counts):
        return Fraction(counts, self.pulses_per_rev * self.counts_per_pulse) / Fraction(str(self.turns_per_output_rev))


class Window(Spec):
    id: str = Field(min_length=1, max_length=80, pattern=r"\S")
    duration_s: float = Field(gt=0)
    encoder_counts: int = Field(ge=0, le=2**53-1)
    tachometer_counts: int = Field(ge=0, le=2**53-1)
    encoder_peak_hz: float | None = Field(default=None, ge=0)
    tachometer_peak_hz: float | None = Field(default=None, ge=0)


class SpeedCheck(Spec):
    protocol: Literal["alberti.speed_check/1"]
    source: str = Field(min_length=1, max_length=512, pattern=r"\S")
    synthetic: bool
    scale_inferred: bool
    encoder: PulseStream
    tachometer: PulseStream
    duration_error_s: float = Field(ge=0)
    tolerance_rpm: float = Field(gt=0)
    windows: list[Window] = Field(min_length=1, max_length=1024)

    @model_validator(mode="after")
    def consistent(self):
        if self.encoder.instrument.strip().casefold() == self.tachometer.instrument.strip().casefold():
            raise ValueError("Use two different instruments")
        if len({w.id for w in self.windows}) != len(self.windows):
            raise ValueError("Duplicate observation window")
        if any(w.duration_s <= self.duration_error_s for w in self.windows):
            raise ValueError("Every window must exceed the clock error bound")
        return self


def _window(spec, row):
    seconds = Fraction(str(row.duration_s))
    dt = Fraction(str(spec.duration_error_s))
    delta = Fraction(str(spec.tolerance_rpm))
    channels = ((spec.encoder, row.encoder_counts), (spec.tachometer, row.tachometer_counts))
    a, b = (stream.turns(n) for stream, n in channels)
    # Each counter can miss part of a cycle at a window edge. The same clock
    # divides both turn counts, so take the difference before varying duration.
    low = spec.encoder.turns(max(0, row.encoder_counts - 1)) - spec.tachometer.turns(row.tachometer_counts + 1)
    high = spec.encoder.turns(row.encoder_counts + 1) - spec.tachometer.turns(max(0, row.tachometer_counts - 1))
    least = 60 * max(0, low, -high) / (seconds + dt)
    most = 60 * max(abs(low), abs(high)) / (seconds - dt)
    status = "outside" if least > delta else "unresolved" if most > delta else "within"
    flags = []
    for (stream, n), peak in zip(channels, (row.encoder_peak_hz, row.tachometer_peak_hz), strict=True):
        limit = stream.frequency_limit_hz
        if limit is not None and ((peak is not None and peak > limit)
                                  or n + 1 > Fraction(str(limit)) * (seconds - dt) * stream.counts_per_pulse):
            flags.append(stream.instrument)
    if not a or not b:
        flags.append("missing_motion")
    return dict(**row.model_dump(exclude_none=True),
                encoder_rpm=float(60 * a / seconds), tachometer_rpm=float(60 * b / seconds),
                difference_rpm=float(60 * (a - b) / seconds), abs_error_rpm=[float(least), float(most)],
                agreement=status, range_or_motion_flags=flags)


def compare(spec: SpeedCheck):
    rows = [_window(spec, w) for w in spec.windows]
    errors = [r["difference_rpm"] for r in rows]
    scale = max(map(abs, errors))
    rms = scale * math.sqrt(math.fsum((e / scale)**2 for e in errors) / len(rows)) if scale else 0.0
    return dict(status="experimental", engineering_verification=False, source=spec.source,
                synthetic=spec.synthetic, scale_inferred=spec.scale_inferred,
                encoder=spec.encoder.model_dump(), tachometer=spec.tachometer.model_dump(),
                tolerance_rpm=spec.tolerance_rpm, duration_error_s=spec.duration_error_s,
                scope="Window averages only. Edge quantization and common timing bounds assume every pulse "
                      "is detected. Agreement cannot verify absolute scale, peak frequency or synchronization.",
                all_windows_consistent=all(r["agreement"] == "within" and not r["range_or_motion_flags"] for r in rows),
                rms_rpm=rms, max_abs_rpm=scale, windows=rows)


def run(path: Path):
    raw = _read(path, MAX_INPUT_BYTES)
    return compare(SpeedCheck.model_validate_json(raw)) | dict(input_sha256=hashlib.sha256(raw).hexdigest())
