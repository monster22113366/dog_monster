"""Export plot and historical RF geometry summaries with the standard library."""
import csv
import json
import math
import sys
from pathlib import Path

NAMES = ("Baseline", "Tilt", "Capacity", "Effort", "Velocity", "Contact", "Wrench", "Tilt + velocity", "Missing velocity")
COLORS = ("#374151", "#d55e00", "#0072b2", "#cc79a7", "#009e73", "#84540a", "#6b51b3", "#e83550", "#909090")
METRICS = ("Pressure", "Cadence (Hz)", "Duty fraction", "Stance travel (m)", "Swing height (m)", "Landing x (m)")


def plot(path, out):
    data = [[] for _ in NAMES]
    startup, gait = [], []
    for row in csv.reader(path.read_text().splitlines()):
        if row[0] == "adapt":
            data[int(row[1])].append(tuple(float(x) for x in row[3:9]))
        elif row[0] == "startup":
            startup.append(row[1:])
        elif row[0] == "gait":
            gait.append(row[1:])
    assert data and all(len(rows) == 90 for rows in data)
    for filename, header, rows in (
        ("startup.csv", ("tick", "stage", "mode", "ref_hip_rad", "candidate_joint_nm"), startup),
        ("gait.csv", ("us", "unloading", "phase_lf", "admitted_mask", "alpha_lf", "reason"), gait),
    ):
        with (out / filename).open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(header)
            writer.writerows(rows)
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="1000" height="745" viewBox="0 0 1000 745">',
           '<rect width="1000" height="745" fill="#fff"/>',
           '<g font-family="sans-serif" fill="#172331" font-size="13">',
           '<text x="35" y="32" font-size="20">NEXT gait feedback with fixed 0.24 m/s command</text>',
           '<text x="35" y="53">Synthetic disturbances from 0.40 to 1.30 s. Curves show candidate parameters.</text>']
    for metric, label in enumerate(METRICS):
        x0 = 65 + metric % 2 * 490
        y0 = 85 + metric // 2 * 190
        width, height = 385, 122
        column = [row[metric] for rows in data for row in rows]
        lo, hi = min(column), max(column)
        def x_at(sample):
            return x0 + width * sample / 89
        def y_at(value):
            return y0 + height - height * (value-lo)/(hi-lo)
        svg += [f'<text x="{x0}" y="{y0-7}">{label}</text>',
                f'<rect x="{x_at(20)}" y="{y0}" width="{x_at(65)-x_at(20)}" height="{height}" fill="#eaf0f4"/>']
        for part in range(4):
            value = lo + (hi-lo)*part/3
            y = y_at(value)
            svg += [f'<path d="M{x0},{y} h{width}" stroke="#ccd3da"/>',
                    f'<text x="{x0-7}" y="{y+4}" text-anchor="end">{value:.3f}</text>']
        for t in (0, 20, 65, 89):
            svg.append(f'<text x="{x_at(t)}" y="{y0+height+17}" text-anchor="middle">{t*.02:.2f} s</text>')
        for rows, color in zip(data, COLORS):
            points = ' '.join(f'{x_at(i):.2f},{y_at(row[metric]):.2f}' for i,row in enumerate(rows))
            svg.append(f'<polyline points="{points}" stroke="{color}" fill="none" stroke-width="1.65"/>')
    for i,(name,color) in enumerate(zip(NAMES,COLORS)):
        x, y = 50 + (i % 5)*185, 684 + (i//5)*24
        svg += [f'<path d="M{x},{y-4} h22" stroke="{color}" stroke-width="3"/>',
                f'<text x="{x+29}" y="{y}">{name}</text>']
    svg.append("</g></svg>")
    (out / "adaptive-feedback.svg").write_text("\n".join(svg)+"\n")


def historical(path):
    radii, spreads = [], []
    with path.open() as stream:
        for row in csv.DictReader(stream):
            if row["zeroed"] != "1":
                continue
            qh, qk = (float(row[f"q.RF.{j}"]) for j in ("hip", "knee"))
            if not math.isfinite(qh) or not math.isfinite(qk):
                continue
            spread = qk-qh
            radius = .21*math.cos(spread/2)+math.sqrt(.25**2-(.21*math.sin(spread/2))**2)
            radii.append(radius)
            spreads.append(spread)
    return {"source": str(path), "rows": len(radii), "below_136mm": sum(r<.136 for r in radii),
            "absolute_spread_above_pi": sum(abs(s)>math.pi for s in spreads),
            "radial_range_mm": [f(radii)*1000 for f in (min,max)],
            "spread_range_deg": [math.degrees(f(spreads)) for f in (min,max)]}


if __name__ == "__main__":
    out = Path(sys.argv[2])
    plot(Path(sys.argv[1]), out)
    if len(sys.argv) > 3 and sys.argv[3]:
        (out / "e04-geometry.json").write_text(json.dumps(historical(Path(sys.argv[3])), indent=2)+"\n")
