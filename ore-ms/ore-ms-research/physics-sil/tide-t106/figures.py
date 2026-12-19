"""Draw deterministic SVG figures from one predeclared representative history."""
from pathlib import Path
import sys

from study106 import ARMS, read

COLORS = {"P0":"#516679","P1":"#b35a23","P2":"#006d77"}


def svg(path,body,height):
    path.write_text(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 760 {height}">'
                    f'<rect width="760" height="{height}" fill="white"/>'
                    '<g font-family="Arial,sans-serif" font-size="13" fill="#17212b">'
                    + "".join(body)+'</g></svg>\n')


def text(x,y,value):
    return f'<text x="{x}" y="{y}">{value}</text>'


def main(root,out):
    results = read(root/"results.json")
    seed = results["admitted_seeds"][0]
    run = read(root/f"history-{seed}.json")
    span = 12.
    def x(t):
        return 65+640*t/span
    maximum = max(e for a in ARMS for e in run["metrics"][a]["translation_error_m"] if e is not None)
    ymax = max(.01,1.1*maximum)
    def y(e):
        return 284-212*e/ymax
    error = [text(24,29,f"T106 · First admitted atmospheric history {seed}"),
             text(66,54,"Metric translation error (m), first-pose gauge")]
    retention = [text(24,29,f"T106 · Active keyframe ages, history {seed}"),
                 text(65,49,"Darker marks indicate older retained observations within a policy.")]
    for i in range(5):
        e = ymax*i/4
        error += [f'<path d="M65 {y(e)}H705" stroke="#d9e0e5"/>',text(12,y(e)+5,f"{e:.3f}")]
    for a in ARMS:
        previous = None
        rows = run["rows"][a]
        for r,e in zip(rows,run["metrics"][a]["translation_error_m"],strict=True):
            if previous is not None and e is not None:
                px,py = previous
                error.append(f'<path d="M{px} {py}L{x(r["time_s"])} {y(e)}" stroke="{COLORS[a]}" stroke-width="1.5" fill="none"/>')
            previous = (x(r["time_s"]),y(e)) if e is not None else None
        i = ARMS.index(a)
        error += [f'<path d="M{538+i*61} 53h19" stroke="{COLORS[a]}" stroke-width="2"/>',
                  text(561+i*61,58,a)]
        row_y = 73+56*i
        retention.append(text(24,row_y+21,a))
        for r in rows:
            for j,idx in enumerate(sorted(r["active"],reverse=True)):
                age = r["time_s"]-rows[idx]["time_s"]
                opacity = .18+.82*min(age/3,1)
                retention.append(f'<rect x="{x(r["time_s"]):.2f}" y="{row_y+10*j}" '
                                 f'width="4.9" height="9" fill="{COLORS[a]}" opacity="{opacity:.3f}"/>')
    for t in range(0,13,2):
        error.append(text(x(t)-4,303,str(t)))
        retention.append(text(x(t)-4,239,str(t)))
    error.append(text(306,330,"Recorded time (s)"))
    retention.append(text(306,264,"Recorded time (s)"))
    svg(out/"trajectory-error.svg",error,345)
    svg(out/"keyframe-retention.svg",retention,278)


if __name__ == "__main__":
    main(*(Path(arg) for arg in sys.argv[1:]))
