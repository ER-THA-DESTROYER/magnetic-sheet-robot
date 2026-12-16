"""Report version of Figure 1 (stage side view) with the labels at twice their printed size.

    python sim/tools/report_jig_figure.py

Starts from the website figure media/jig_side_view.png (Onshape render with labels, printed 6.3 in
wide in the report). The callout dots, old leader lines and blue dimension arrows are found in the
image, so a re-rendered figure with the same label layout works too. The old labels, leaders, dots and
dimension text are removed (white-out on the white background, OpenCV inpainting where a leader crosses
the render) and redrawn at twice the printed size with the labels split five a side. Writes docs/figures/fig1_jig.png.
AI-assisted code.
"""
from pathlib import Path

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.patheffects as pe
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D

ROOT = Path(__file__).resolve().parents[2]
# Website files: web/ next to sim/ in the working copy, the repository root when this is source/ in it.
WEB = ROOT / "web" if (ROOT / "web").is_dir() else ROOT.parent
SRC = WEB / "media/jig_side_view.png"
OUT = ROOT / "docs/figures/fig1_jig.png"

# Printed size of the original text (Arial equivalents at 6.3 in): label 6.2 pt bold, sublabel 5.3 pt,
# dimensions 5.6 pt, "21.3" 6.7 pt bold. Doubled:
F_MAIN, F_SUB, F_DIM, F_213 = 12.4, 10.6, 11.2, 13.4
BLUE, RED, GREY = "#1565c0", "#c62828", "#555555"

# Labels, top to bottom on each side, in the order of the website figure's leader lines
# (left: 4 lines, right: 6). The table label moves to the left column here, anchored on the table.
LEFT_OLD = [("Spin servo (continuous)", "turns the magnet"),
            ("Pinion, 20\u00a0teeth, module\u00a02", "pitch radius 20\u00a0mm"),
            ("Rail", "keeps the rack meshed"),
            ("Stand post, sleeve and pin", "6 heights")]
RIGHT_OLD = [("Acrylic table, 2.3\u00a0mm", "clear, laser cut"),
             ("N52 cube magnet, 19.05\u00a0mm", "in the holder on the spin\u00a0servo"),
             ("Carriage with rack", "slides along the rail"),
             ("Rack servo (270°)", "drives the pinion"),
             ("Rotating plate", "on the inner race"),
             ("Bearing ring drum on base plate", "turntable servo and Nano inside")]
X_LEFT, X_RIGHT = (598, 611), (2300, 2350)   # white strips the old leader lines cross [px]


def _runs(col):
    """Centres of the runs of True in a 1-D mask."""
    ys, out = np.where(col)[0], []
    for y in ys:
        if out and y - out[-1][-1] <= 2:
            out[-1].append(y)
        else:
            out.append([y])
    return [float(np.mean(r)) for r in out]


def measure(img):
    """Find the callout dots, the old leader lines and the blue dimension arrows in the render."""
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    b, gr, r = (img[..., i].astype(int) for i in range(3))
    blue = (b > 150) & (r < 90) & (gr > 60) & (gr < 150)        # the dimension blue, not the blue CAD part
    dark = g < 140
    light = cv2.morphologyEx(g, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8)) > 170   # background, thin lines closed
    # dots: white disc with a dark ring, or the red magnet dot
    circ = cv2.HoughCircles(g, cv2.HOUGH_GRADIENT, 1, 20, param1=100, param2=12, minRadius=5, maxRadius=12)[0]
    cand = []
    for cx, cy, rad in circ:
        cx, cy = int(round(cx)), int(round(cy))
        ring = [g[int(cy + (rad + 1) * np.sin(t)), int(cx + (rad + 1) * np.cos(t))]
                for t in np.linspace(0, 6.28, 16)]
        inside = X_LEFT[1] + 40 < cx < X_RIGHT[0] - 10 and cy < 1250   # on the drawing, not in the labels
        white = g[cy, cx] > 200 and np.mean(ring) < 175                 # white dot, dark ring
        red = r[cy, cx] > 170 and gr[cy, cx] < 90 and b[cy, cx] < 90     # the magnet's red dot
        if inside and (white or red):
            cand.append((float(cx), float(cy)))
    cand = np.array(cand)
    geo = {}
    for side, (xa, xb) in (("left", X_LEFT), ("right", X_RIGHT)):
        ya = _runs(dark[:1250, xa])
        found = []
        for y in ya:
            # the dot whose straight path from this line's label end is inked all the way
            # (checked only where the background is light: a thin line shows up there, not on the CAD body)
            def inked(d):
                n = int(abs(d[0] - xa))
                xs = np.linspace(xa, d[0], n)[3:-14]
                ys = y + (xs - xa) * (d[1] - y) / (d[0] - xa)
                pts = [(int(round(u)), int(round(v))) for u, v in zip(xs, ys)]
                pts = [(u, v) for u, v in pts if light[v, u]]
                if len(pts) < 20:
                    return 0.0
                return np.mean([dark[v - 1:v + 2, u].any() for u, v in pts])
            found.append(((xa, y), tuple(max(cand, key=inked))))
        geo[side] = found
    geo["rack_y"] = int(np.argmax(blue[:400].sum(axis=1)))
    xs = np.where(blue[geo["rack_y"]])[0]
    geo["rack_x"] = (int(xs.min()), int(xs.max()))
    geo["base_y"] = 900 + int(np.argmax(blue[900:1300].sum(axis=1)))
    xs = np.where(blue[geo["base_y"]])[0]
    geo["base_x"] = (int(xs.min()), int(xs.max()))
    geo["stand_x"] = int(np.argmax(blue[:, :900].sum(axis=0)))
    ys = np.where(blue[:, geo["stand_x"]])[0]
    geo["stand_y"] = (int(ys.min()), int(ys.max()))
    geo["dim_x"] = 1900 + int(np.argmax(blue[150:500, 1900:2250].sum(axis=0)))
    mag = geo["right"][1][1]
    geo["ext_y"] = 300 + int(np.argmax(blue[300:450, int(mag[0]) + 20:geo["dim_x"] - 5].sum(axis=1)))
    return geo


def clean(img, geo):
    mask = np.zeros(img.shape[:2], np.uint8)
    for (lx, ly), (dx, dy) in geo["left"] + geo["right"]:
        # extend the old line beyond its label end so the whole stroke is covered
        x_end = 540 if lx < dx else 2420
        y_end = dy + (ly - dy) * (x_end - dx) / (lx - dx)
        cv2.line(mask, (int(dx), int(dy)), (int(x_end), int(y_end)), 255, 15)
        cv2.circle(mask, (int(dx), int(dy)), 14, 255, -1)
    out = cv2.inpaint(img, mask, 9, cv2.INPAINT_NS)
    ry, (rx0, rx1), by, (bx0, bx1) = geo["rack_y"], geo["rack_x"], geo["base_y"], geo["base_x"]
    sx, (sy0, sy1), dx, ey = geo["stand_x"], geo["stand_y"], geo["dim_x"], geo["ext_y"]
    rc, bc = (rx0 + rx1) // 2, (bx0 + bx1) // 2
    for x0, y0, x1, y1 in [(rc - 360, ry - 72, rc + 360, ry - 10),       # "Rack travel ..." text
                           (bc - 300, by + 16, bc + 300, by + 76),       # "Base plate ..." text
                           (dx - 117, ey - 92, dx - 9, ey - 30),         # "21.3"
                           (sx - 61, sy0 + 30, sx - 7, sy1 - 30)]:       # "Stand 140.5 mm"
        out[y0:y1, x0:x1] = 255
    return out


LH_MAIN, LH_SUB, GAP = F_MAIN * 1.13 / 72, F_SUB * 1.13 / 72, 0.07     # line heights and gap [in]
COL = 1.62                                                                  # label column width [in]


def wrap(text, size, bold):
    """Greedy word wrap to the label column, measured with the real font."""
    from matplotlib.font_manager import FontProperties
    from matplotlib.textpath import TextPath
    fp = FontProperties(family=["Arial", "DejaVu Sans"], weight="bold" if bold else "normal", size=size)
    width = lambda t: TextPath((0, 0), t, prop=fp).get_extents().width / 72
    lines = []
    for word in text.split(" "):
        if lines and width(lines[-1] + " " + word) <= COL - 0.04:
            lines[-1] += " " + word
        else:
            lines.append(word)
    return "\n".join(lines)


def block_h(main, sub):
    return (main.count("\n") + 1) * LH_MAIN + (sub.count("\n") + 1) * LH_SUB


def place(targets, heights, lo, hi):
    """Top edges [in] near the targets, top to bottom, without overlap, inside [lo, hi]."""
    tops = list(targets)
    for i in range(1, len(tops)):
        tops[i] = min(tops[i], tops[i - 1] - heights[i - 1] - GAP)
    shift = lo - (tops[-1] - heights[-1])
    if shift > 0:
        tops = [t + shift for t in tops]
    for i in range(len(tops) - 2, -1, -1):
        tops[i] = max(tops[i], tops[i + 1] + heights[i] + GAP)
    over = tops[0] - hi
    return [t - over for t in tops] if over > 0 else tops


def main():
    raw = cv2.imread(str(SRC))
    geo = measure(raw)
    rgb = cv2.cvtColor(clean(raw, geo), cv2.COLOR_BGR2RGB)
    x0, y0 = geo["stand_x"] - 75, geo["rack_y"] - 22       # crop: stand dimension to right post,
    x1, y1 = X_RIGHT[0] - 15, geo["base_y"] + 22            # rack arrow to base plate arrow
    left_dots = [d for _, d in geo["left"]]
    right_dots = [d for _, d in geo["right"]]
    table = (left_dots[3][0] + 75, right_dots[0][1])        # on the table, just inside the left post
    LEFT = [(*RIGHT_OLD[0], table)] + [(*lab, d) for lab, d in zip(LEFT_OLD, left_dots)]
    RIGHT = [(*lab, d) for lab, d in zip(RIGHT_OLD[1:], right_dots[1:])]
    plt.rcParams["font.family"] = ["Arial", "DejaVu Sans"]
    W, col = 6.5, COL
    wrapped = lambda items: [(wrap(m, F_MAIN, True), wrap(t, F_SUB, False), p) for m, t, p in items]
    left, right = wrapped(LEFT), wrapped(RIGHT)
    img_w = W - 2 * col - 0.2
    img_h = img_w * (y1 - y0) / (x1 - x0)
    need = max(sum(block_h(m, s) for m, s, _ in side) + GAP * (len(side) - 1) for side in (left, right))
    H = max(need, img_h + 0.45) + 0.1
    bot = (H - img_h) / 2 + 0.1                     # image centred, room below for the base plate dimension
    fig = plt.figure(figsize=(W, H))
    ax = fig.add_axes([(col + 0.1) / W, bot / H, img_w / W, img_h / H])
    ax.imshow(rgb, interpolation="lanczos")
    ax.set_xlim(x0, x1)
    ax.set_ylim(y1, y0)
    ax.axis("off")
    to_in = lambda p: fig.dpi_scale_trans.inverted().transform(ax.transData.transform(p))

    # dimensions: keep the drawn arrows, redraw their text
    mag, dx, ey = right_dots[1], geo["dim_x"], geo["ext_y"]
    (rx0, rx1), (bx0, bx1), (sy0, sy1) = geo["rack_x"], geo["base_x"], geo["stand_y"]
    ax.plot([mag[0], dx], [ey, ey], color=BLUE, lw=0.6)                          # magnet centre level
    ax.text((rx0 + rx1) / 2 - 110, geo["rack_y"] - 19, "Rack travel ±45 mm (along the rail)", color=BLUE,
            fontsize=F_DIM, ha="center", va="bottom", clip_on=False)
    ax.text((bx0 + bx1) / 2, geo["base_y"] + 32, "Base plate 152.4 mm dia.", color=BLUE, fontsize=F_DIM,
            ha="center", va="top", clip_on=False)
    ax.text(dx - 19, ey - 62, "21.3", color=BLUE, fontsize=F_213, fontweight="bold", ha="right", va="center")
    stand = ax.text(geo["stand_x"] - 32, (sy0 + sy1) / 2, "Stand 140.5 mm", color=BLUE, fontsize=F_DIM,
                    rotation=90, ha="center", va="center",
                    path_effects=[pe.withStroke(linewidth=3, foreground="white")])

    halo = [pe.withStroke(linewidth=1.8, foreground="white")]
    for side, items in (("L", left), ("R", right)):
        items = sorted(items, key=lambda it: it[2][1])
        pts = [to_in(p) for _, _, p in items]
        hs = [block_h(m, s) for m, s, _ in items]
        tops = place([py + LH_MAIN / 2 for _, py in pts], hs, 0.05, H - 0.05)
        for (main, sub, _), (px, py), top in zip(items, pts, tops):
            red = main.startswith("N52")
            if side == "L":
                xt, ha, xl = col, "right", col + 0.04
            else:
                xt, ha, xl = W - col, "left", W - col - 0.04
            fig.text(xt / W, top / H, main, ha=ha, va="top", fontsize=F_MAIN, fontweight="bold",
                     color=RED if red else "#1a1a1a", linespacing=1.0)
            nl = main.count("\n") + 1
            fig.text(xt / W, (top - nl * LH_MAIN) / H, sub, ha=ha, va="top", fontsize=F_SUB, color=GREY,
                     linespacing=1.0)
            yl = top - LH_MAIN / 2
            fig.add_artist(Line2D([xl / W, px / W], [yl / H, py / H], color=RED if red else "#222222", lw=0.7,
                                  path_effects=halo))
            ax.plot(*ax.transData.inverted().transform(fig.dpi_scale_trans.transform((px, py))), "o", ms=4.2,
                    mfc=RED if red else "white", mec="#222222", mew=0.8)
    stand.remove()                                  # redraw on top of the leader lines
    stand.set_zorder(10)
    fig.add_artist(stand)
    stand.set_transform(ax.transData)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT, dpi=300)
    print("wrote", OUT, f"{W} x {H:.2f} in")


if __name__ == "__main__":
    main()
