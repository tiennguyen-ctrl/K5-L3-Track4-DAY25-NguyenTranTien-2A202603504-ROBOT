"""Bonus trình bày: heatmap số lượt tới đích theo bề rộng hành lang W x khoảng nhìn trước l_d (TN B).

Đọc results/phase.csv (do run_all.py sinh ra), chỉ dùng các dòng seed tuning:
  - trái: đường tham chiếu = tâm hành lang (TN B),
  - phải: đường tham chiếu = đường A* (bonus `phase --astar`).
Ô có viền đậm là l_d được `choose` chọn cho mỗi W; đường bậc thang là ranh giới "còn 5/5 tới đích".

Chạy từ src/robot/:  python figures/plot.py
"""
import csv
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.colors import BoundaryNorm, ListedColormap  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
OUT = HERE / "phase_heatmap.png"

# Thang tuần tự một màu (xanh dương, nhạt -> đậm) cho 0..5 lượt tới đích.
RAMP = ["#eef5fe", "#b6d5f8", "#84b9f3", "#519ced", "#2370cd", "#0e3d7e"]
TEXT, TEXT2 = "#191919", "#666666"
EDGE = "#f26e0c"   # ranh giới 5/5
MARK = "#ffc61a"   # viền ô l_d được chọn (nổi trên cả ô nhạt và ô đậm)


def load():
    """success[source][W][l_d] = số lượt tới đích (trên 5) trên seed tuning."""
    succ = defaultdict(lambda: defaultdict(lambda: defaultdict(int)))
    with open(ROOT / "results" / "phase.csv", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            if r["split"] == "tuning":
                succ[r["path_source"]][float(r["width"])][float(r["lookahead"])] += int(r["success"])
    return succ


def chosen_lookahead():
    """l_d đã chọn cho mỗi W, lấy từ results.json (không tính lại)."""
    import json
    res = json.loads((ROOT / "results.json").read_text(encoding="utf-8"))
    return {float(c["width"]): float(c["lookahead"]) for c in res["phase"]["chosen"]}


def panel(ax, grid, widths, lds, title, chosen=None):
    cmap = ListedColormap(RAMP)
    norm = BoundaryNorm(np.arange(-0.5, 6.5, 1.0), cmap.N)
    im = ax.imshow(grid, origin="lower", cmap=cmap, norm=norm, aspect="auto")
    # 2px khe bằng màu nền giữa các ô
    ax.set_xticks(np.arange(-0.5, len(lds)), minor=True)
    ax.set_yticks(np.arange(-0.5, len(widths)), minor=True)
    ax.grid(which="minor", color="white", linewidth=2)
    ax.tick_params(which="minor", length=0)
    for i in range(len(widths)):
        for j in range(len(lds)):
            v = int(grid[i, j])
            ax.text(j, i, str(v), ha="center", va="center", fontsize=9,
                    color="white" if v >= 4 else TEXT)
    # Ranh giới: cạnh phải của ô cuối cùng còn 5/5 (tính từ trái) ở mỗi hàng
    xs, ys = [], []
    for i in range(len(widths)):
        last = -1
        for j in range(len(lds)):
            if grid[i, j] == 5:
                last = j
            else:
                break
        edge = last + 0.5
        xs += [edge, edge]
        ys += [i - 0.5, i + 0.5]
    ax.plot(xs, ys, color=EDGE, linewidth=2, clip_on=True)
    if chosen:
        for i, W in enumerate(widths):
            j = lds.index(chosen[W])
            ax.add_patch(plt.Rectangle((j - 0.38, i - 0.38), 0.76, 0.76, fill=False, edgecolor=MARK, linewidth=2.5))
    ax.set_xticks(range(len(lds)), [f"{v:.1f}".replace(".", ",") for v in lds])
    ax.set_yticks(range(len(widths)), [f"{v:.1f}".replace(".", ",") for v in widths])
    ax.set_xlabel("Khoảng nhìn trước l_d (m)", color=TEXT)
    ax.set_title(title, fontsize=10, color=TEXT)
    for s in ax.spines.values():
        s.set_visible(False)
    ax.tick_params(colors=TEXT2, length=0)
    return im


def main():
    succ = load()
    widths = sorted(succ["centerline"])
    lds = sorted(succ["centerline"][widths[0]])
    chosen = chosen_lookahead()
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.4), sharey=True)
    for ax, src, title in ((axes[0], "centerline", "Bám tâm hành lang (TN B)"),
                           (axes[1], "astar", "Bám đường A* (bonus phase --astar)")):
        if src not in succ:
            ax.set_visible(False)
            continue
        grid = np.array([[succ[src][W][ld] for ld in lds] for W in widths])
        im = panel(ax, grid, widths, lds, title, chosen if src == "centerline" else None)
    axes[0].set_ylabel("Bề rộng hành lang W (m)", color=TEXT)
    fig.subplots_adjust(left=0.07, right=0.86, top=0.86, bottom=0.22, wspace=0.08)
    cax = fig.add_axes([0.885, 0.22, 0.018, 0.64])     # thanh màu riêng, không đè lên panel
    cb = fig.colorbar(im, cax=cax, ticks=range(6))
    cb.set_label("Số lượt tới đích / 5 seed tuning", color=TEXT)
    cb.outline.set_visible(False)
    cb.ax.tick_params(colors=TEXT2, length=0)
    handles = [plt.Line2D([], [], color=EDGE, linewidth=2),
               plt.Rectangle((0, 0), 1, 1, fill=False, edgecolor=MARK, linewidth=2.5)]
    fig.legend(handles, ["ranh giới: bên trái đường là 5/5 tới đích", "l_d được choose() chọn (tâm hành lang)"],
               loc="lower center", ncol=2, frameon=False, fontsize=9)
    fig.suptitle("Số lượt tới đích theo bề rộng hành lang W và khoảng nhìn trước l_d · v_ref 0,6 m/s · mô phỏng numpy 2D",
                 fontsize=11, color=TEXT)
    fig.savefig(OUT, dpi=130, facecolor="white")
    print(f"đã lưu {OUT} ({OUT.stat().st_size / 1024:.0f} KB)")


if __name__ == "__main__":
    main()
