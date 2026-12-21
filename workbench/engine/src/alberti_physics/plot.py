"""Self-contained trajectory plots for the Lab report and project image preview."""

from html import escape


def _indices(values: list[float]):
    # Keep both extrema in time order so brief spikes survive at preview resolution.
    yield 0
    stride = max(1, (len(values) + 799) // 800)
    for start in range(1, len(values) - 1, stride):
        bucket = range(start, min(start + stride, len(values) - 1))
        low = min(bucket, key=values.__getitem__)
        high = max(bucket, key=values.__getitem__)
        yield from sorted({low, high})
    yield len(values) - 1


def render(report: dict) -> str:
    """Overlay the two trajectories on shared time and measurement axes."""
    runs = [report["baseline"], report["experimental"]]
    traces = [run["trajectory"] for run in runs]
    times = traces[0]["time_s"]
    if times != traces[1]["time_s"] or len(times) < 2 or times[-1] <= times[0]:
        raise ValueError("Plot needs a shared, increasing time grid")
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 900 720" role="img">',
        '<title>Pendulum damping experiment</title>',
        '<desc>Baseline and experimental angle and energy over time. Numerical simulation only.</desc>',
        '<rect width="900" height="720" fill="#fafcfb"/>',
        '<g font-family="system-ui, sans-serif" font-size="15" fill="#425565">',
        '<text x="36" y="38" font-weight="700" fill="#006e66" letter-spacing="2">ALBERTI LAB</text>',
        '<text x="36" y="79" font-size="31" font-weight="650" fill="#152b37">Pendulum damping</text>',
        '<text x="858" y="77" text-anchor="end">Numerical simulation only</text>',
    ]
    styles = ['stroke="#00766b"', 'stroke="#bc4a13" stroke-dasharray="8 5"']
    for x, label, run, style in zip((40, 450), ("Baseline", "Experimental"), runs, styles):
        name = escape(run["model"])
        svg.append(f'<path d="M{x} 116h42" {style} stroke-width="3"/>')
        svg.append(f'<text x="{x + 56}" y="122" font-size="17">{label} · {name}</text>')

    for top, key, title in [(190, "angle_rad", "Angle (rad)"), (465, "energy_j", "Mechanical energy (J)")]:
        series = [trace[key] for trace in traces]
        if any(len(values) != len(times) for values in series):
            raise ValueError("Every sample needs a time, angle and energy")
        limit = max(abs(value) for values in series for value in values) or 1
        lower = -limit if key == "angle_rad" or any(min(values) < 0 for values in series) else 0
        svg.append(f'<text x="36" y="{top - 23}" fill="#152b37" font-weight="650" font-size="18">{title}</text>')
        for i in range(5):
            y = top + 44 * i
            value = limit - (limit - lower) * i / 4
            color = "#98abb0" if value == 0 else "#d6e0e2"
            svg.append(f'<path d="M108 {y}h750" stroke="{color}"/>')
            svg.append(f'<text x="96" y="{y + 5}" text-anchor="end">{value:.3g}</text>')
        for i in range(6):
            x = 108 + 150 * i
            time = times[0] + (times[-1] - times[0]) * i / 5
            svg.append(f'<path d="M{x} {top}v176" stroke="#d6e0e2"/>')
            svg.append(f'<text x="{x}" y="{top + 200}" text-anchor="middle">{time:.3g}</text>')
        for values, style in zip(series, styles):
            points = []
            for i in _indices(values):
                x = 108 + 750 * (times[i] - times[0]) / (times[-1] - times[0])
                y = top + 176 * (limit - values[i]) / (limit - lower)
                points.append(f"{x:.2f},{y:.2f}")
            svg.append(f'<polyline fill="none" {style} stroke-width="2.5" points="{" ".join(points)}"/>')
    svg.append('<text x="483" y="699" text-anchor="middle">Time (s)</text></g></svg>')
    return "\n".join(svg)
