import sys, csv, math
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
S = sys.argv[1]
examples = sys.argv[2:]
def load(p):
    rows = [list(map(float, r)) for r in csv.reader(open(p)) if r]
    t = [r[0] for r in rows]
    cols = list(zip(*[r[1:] for r in rows]))
    out = []
    for c in cols:
        u, prev, off = [], None, 0.0
        for v in c:
            if prev is not None:
                d = v - prev
                if d > 180: off -= 360
                elif d < -180: off += 360
            prev = v
            u.append(v + off)
        out.append(u)
    return t, out
fig, axes = plt.subplots(len(examples), 1, figsize=(10, 3.2 * len(examples)))
for ax, name in zip(axes, examples):
    tk, kb = load(f"{S}/{name}/kb.csv")
    tm, mj = load(f"{S}/{name}/mj.csv")
    colors = plt.rcParams["axes.prop_cycle"].by_key()["color"]
    shown = 0
    for b in range(1, len(kb)):
        span = max(max(kb[b]) - min(kb[b]), max(mj[b]) - min(mj[b]) if b < len(mj) else 0)
        if span < 2:
            continue
        c = colors[shown % len(colors)]; shown += 1
        ax.plot(tk, kb[b], color=c, lw=1.6, label=f"b{b} Kinebrick")
        if b < len(mj):
            ax.plot(tm, mj[b], color=c, lw=1.2, ls="--", label=f"b{b} MuJoCo")
    ax.set_title(name)
    ax.set_ylabel("turn about Z (°)")
    ax.legend(fontsize=7, ncol=4, loc="best")
    ax.grid(alpha=0.3)
axes[-1].set_xlabel("time (s)")
fig.tight_layout()
fig.savefig(f"{S}/compare.png", dpi=110)
print("wrote", f"{S}/compare.png")
