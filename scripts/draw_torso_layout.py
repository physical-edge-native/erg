"""Draw the torso's layout (erg/torso_layout.py) as an SVG: a top view and a side view, one colour per kind of part,
each part labelled, with a legend. Plain SVG, no plotting library.

    uv run python scripts/draw_torso_layout.py [out.svg]   (default docs/design/images/torso-layout.svg)
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from erg import cad_l1, torso_layout as T  # noqa: E402

# Kind -> (fill colour, legend text). Colours chosen to be told apart, including the stop button from the battery.
KINDS = {
    "servo": ("#b0b0b0", "abduction servo"),
    "adapter": ("#4a7bd0", "servo bus adapter"),
    "boards": ("#3fa34d", "XIAO ESP32-S3 and IMU (on a shelf)"),
    "battery": ("#f0a030", "battery tray (pack slides in from the left)"),
    "converter": ("#8e5bc4", "5 V converter (iFlight PD100W)"),
    "estop": ("#e02020", "stop button"),
    "switch": ("#7a3b1a", "power switch"),
    "head": ("#20a0a0", "head pad (M3, 30.5 mm square)"),
    "passage": ("#ffffff", "cable passage to the head"),
}
SCALE = 3.0  # px per mm
MARGIN = 40.0


def kind_of(name: str) -> str:
    for key in ("adapter", "boards", "battery", "converter", "estop", "switch", "passage"):
        if key in name:
            return {"battery": "battery", "passage": "passage"}.get(key, key)
    if name.startswith("abd"):
        return "servo"
    if name == "head_pad":
        return "head"
    return "boards"


LABELS = {"battery_tray": "battery tray", "converter_5v": "5 V converter", "estop": "stop button",
          "power_switch": "power switch", "head_pad": "head pad", "head_passage": "passage"}


def label(name: str) -> str:
    if name in LABELS:
        return LABELS[name]
    if name.startswith("abd_"):
        return "abd. servo"
    leg, part = name.split("_", 1)
    return f"{leg} {'adapter' if part == 'adapter' else 'boards'}"


def items():
    out = [it for it in T.electronics() if not it.name.endswith("_shelf")]
    out += T.abduction_servos()
    out += [T.battery_tray(), T.converter(), T.ESTOP, T.SWITCH, T.head_pad(), T.head_passage()]
    return out


def view(parts, axes, title, ox, oy, extent):
    """One view: `axes` picks (horizontal, vertical) item axes (0 x, 1 y, 2 z); x (forward) runs right."""
    h_ax, v_ax = axes
    (h0, h1), (v0, v1) = extent
    w, h = (h1 - h0) * SCALE, (v1 - v0) * SCALE

    def px(a, b):  # model mm -> svg px (vertical axis upwards)
        return ox + (a - h0) * SCALE, oy + (v1 - b) * SCALE

    svg = [f'<text x="{ox:.1f}" y="{oy - 10:.1f}" font-size="14" font-weight="bold">{title}</text>',
           f'<rect x="{ox:.1f}" y="{oy:.1f}" width="{w:.1f}" height="{h:.1f}" fill="none" stroke="#999" '
           'stroke-dasharray="4 3"/>']
    # the torso's outline
    if axes == (0, 1):
        a0, b0 = px(-T.LENGTH / 2, T.WIDTH / 2)
        svg.append(f'<rect x="{a0:.1f}" y="{b0:.1f}" width="{T.LENGTH * SCALE:.1f}" height="{T.WIDTH * SCALE:.1f}" '
                   'fill="#f6f6f6" stroke="#333" stroke-width="1.5"/>')
        lx, ly = cad_l1.LID_OPENING
        cx = getattr(cad_l1, "LID_OPENING_X", 0.0)
        a0, b0 = px(cx - lx / 2, ly / 2)
        svg.append(f'<rect x="{a0:.1f}" y="{b0:.1f}" width="{lx * SCALE:.1f}" height="{ly * SCALE:.1f}" fill="none" '
                   'stroke="#333" stroke-dasharray="6 3"/>')
        svg.append(f'<text x="{a0 + 3:.1f}" y="{b0 + 12:.1f}" font-size="10" fill="#333">lid opening</text>')
    else:
        a0, b0 = px(-T.LENGTH / 2, T.LID_Z + T.T)
        svg.append(f'<rect x="{a0:.1f}" y="{b0:.1f}" width="{T.LENGTH * SCALE:.1f}" '
                   f'height="{(T.LID_Z - T.FLOOR_Z + 2 * T.T) * SCALE:.1f}" fill="#f6f6f6" stroke="#333" '
                   'stroke-width="1.5"/>')
    # parts: largest first, so that small ones stay visible
    for it in sorted(parts, key=lambda i: -i.size[h_ax] * i.size[v_ax]):
        k = kind_of(it.name)
        colour = KINDS[k][0]
        c_h, c_v = it.centre[h_ax], it.centre[v_ax]
        s_h, s_v = it.size[h_ax], it.size[v_ax]
        a0, b0 = px(c_h - s_h / 2, c_v + s_v / 2)
        dash = ' stroke-dasharray="3 2"' if k == "passage" else ""
        svg.append(f'<rect x="{a0:.1f}" y="{b0:.1f}" width="{s_h * SCALE:.1f}" height="{s_v * SCALE:.1f}" '
                   f'fill="{colour}" fill-opacity="0.85" stroke="#222"{dash}><title>{it.name}</title></rect>')
    # labels at the centres, once per name
    for it in parts:
        c_v = it.centre[v_ax]
        if axes == (0, 1) and it.name.endswith("_adapter"):  # under the boards: label near its outer end
            c_v += (it.size[1] / 2 - 4.0) * (1 if it.centre[1] > 0 else -1)
        if axes == (0, 1) and it.name == "head_pad":  # the passage's label sits at the pad's centre
            c_v += it.size[1] / 2 - 5.0
        a, b = px(it.centre[h_ax], c_v)
        svg.append(f'<text x="{a:.1f}" y="{b + 3:.1f}" font-size="9" text-anchor="middle" fill="#000">{label(it.name)}</text>')
    svg.append(f'<text x="{ox + w:.1f}" y="{oy + h + 14:.1f}" font-size="10" text-anchor="end">front (+x) →</text>')
    return svg, w, h


LAYERS = (  # top views, one per level, so that nothing hides another part
    ("Top view: on the lid and the deck", lambda n: n in ("estop", "power_switch", "head_pad", "head_passage")),
    ("Top view: inside the bay (boards on shelves above the adapters)", lambda n: n.endswith(("_adapter", "_boards"))
     or n.startswith("abd_")),
    ("Top view: under the floor", lambda n: n in ("battery_tray", "converter_5v")),
)


def draw() -> str:
    parts = items()
    top_ext = ((-T.LENGTH / 2 - 5, T.LENGTH / 2 + 5), (-T.WIDTH / 2 - 5, T.WIDTH / 2 + 5))
    zmin = T.battery_tray().centre[2] - T.battery_tray().size[2] / 2 - 5
    zmax = max(i.centre[2] + i.size[2] / 2 for i in parts) + 5
    side_ext = (top_ext[0], (zmin, zmax))
    svg, y, widths = [], MARGIN + 10, []
    for title, keep in LAYERS:
        chosen = [p for p in parts if keep(p.name)]
        if "bay" in title:  # boards drawn over their adapters at half width, so that both show
            chosen = [p for p in chosen if not p.name.endswith("_boards")] + [
                T.Item(p.name, (p.centre[0], p.centre[1], p.centre[2]), (p.size[0] / 2, p.size[1], p.size[2]))
                for p in chosen if p.name.endswith("_boards")]
        v, w, h = view(chosen, (0, 1), title, MARGIN, y, top_ext)
        svg += v
        widths.append(w)
        y += h + 50
    side_parts = [p for p in parts if not p.name.startswith("abd") and not p.name[1:2] == "R"]  # left legs only
    side, w2, h2 = view(side_parts, (0, 2), "Side view (z up; left legs' electronics)", MARGIN, y,
                        side_ext)
    svg += side
    legend_y = y + h2 + 40
    legend = []
    for i, (k, (colour, text)) in enumerate(KINDS.items()):
        x, yy = MARGIN + (i % 2) * 260, legend_y + (i // 2) * 18
        legend.append(f'<rect x="{x}" y="{yy}" width="12" height="12" fill="{colour}" stroke="#222"/>')
        legend.append(f'<text x="{x + 18}" y="{yy + 10}" font-size="11">{text}</text>')
    width = MARGIN * 2 + max(max(widths), w2, 520)
    height = legend_y + (len(KINDS) + 1) // 2 * 18 + MARGIN
    body = "\n".join(svg + legend)
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{width:.0f}" height="{height:.0f}" '
            f'font-family="sans-serif">\n<rect width="100%" height="100%" fill="white"/>\n{body}\n'
            '<text x="40" y="20" font-size="12" fill="#555">Torso layout of body L1 (erg/torso_layout.py), 3 px per mm; '
            'generated by scripts/draw_torso_layout.py</text>\n</svg>\n')


def main():
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent / "docs/design/images/torso-layout.svg"
    out.write_text(draw(), encoding="utf-8", newline="\n")
    print(out)


if __name__ == "__main__":
    main()
