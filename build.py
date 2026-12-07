from pathlib import Path

from build123d import Align, Box, Compound, Plane, Pos

import holder as h
from cadtools import export_part, render_section, render_views, validity_report
from checks import run_checks

PRINT_DIR = Path("print")
RENDER_DIR = Path("renders")
COLOURS = {
    "holder": "#243c66", "stored card (inner)": "#008878", "stored card (outer)": "#3aa89a",
    "displayed card": "#c25718", "YubiKey": "#933a92",
}
VIEWS = ("top", "isometric", "front", "side")


def displayed_corner(card):
    return Compound(card.intersect(h.box(h.STOP_X - 10, h.X_MAX, 0, h.DISPLAY_Y0 + 12, 0, h.THICKNESS)))


def main():
    for stale in RENDER_DIR.glob("*.png"):
        stale.unlink()
    part = h.build_holder()
    cards = h.seated_cards()
    key = h.seated_key()
    report = validity_report(part)
    assert report["is_valid"] and report["solid_count"] == 1, report
    print_part = h.build_print_holder()
    report = validity_report(print_part)
    assert report["is_valid"] and report["solid_count"] == 1, report
    for stale in PRINT_DIR.glob("*"):
        stale.unlink()
    export_part(part, PRINT_DIR, "badge_holder")
    export_part(print_part, PRINT_DIR, "badge_holder_print_tied")

    scene = {"holder": part, "stored card (inner)": cards[0], "stored card (outer)": cards[1], "displayed card": cards[2], "YubiKey": key}
    flip = Plane.XY
    render_views(part, RENDER_DIR, "holder", views=VIEWS, svg=False)
    render_views(scene, RENDER_DIR, "assembly", views=VIEWS, colours=COLOURS, svg=False)
    render_views(part.mirror(flip), RENDER_DIR, "holder_rear", views=("top", "isometric"), svg=False)
    render_views({name: shape.mirror(flip) for name, shape in scene.items()}, RENDER_DIR, "assembly_rear", views=("top", "isometric"), colours=COLOURS, svg=False)

    assembly = Compound([part, *cards, key])
    centre_x = Plane.YZ.offset(h.X_CENTRE)
    key_y = Plane.XZ.offset(-(h.KEY_POCKET_Y0 + h.KEY_POCKET_Y1) / 2)
    display_bump_y = Plane.XZ.offset(-(h.DISPLAY_Y1 - h.BUMP_FROM_POCKET_END - h.BUMP_SPAN / 2))
    stored_bump_y = Plane.XZ.offset(-(h.STORED_Y1 - h.BUMP_FROM_POCKET_END - h.BUMP_SPAN / 2))
    ring_y = Plane.XZ.offset(-h.RING_HOLE_Y)
    for name, shape in (("", part), ("_loaded", assembly)):
        render_section(shape, centre_x, RENDER_DIR / f"section_lengthwise_yz{name}.png")
        render_section(shape, display_bump_y, RENDER_DIR / f"section_display_pocket_xz{name}.png")
        render_section(shape, stored_bump_y, RENDER_DIR / f"section_stored_pocket_xz{name}.png")
        render_section(shape, key_y, RENDER_DIR / f"section_key_seat_xz{name}.png")
    render_section(part, Plane.XY.offset(h.KEY_Z0 + 1.5), RENDER_DIR / "section_key_seat_xy.png")
    render_section(part, ring_y, RENDER_DIR / "section_ring_hole_xz.png")
    lug_region = Compound(part.intersect(Pos(h.LUG_HANG_X, h.HEIGHT - 6, 0) * Box(36, 20, h.THICKNESS, align=(Align.CENTER, Align.MIN, Align.MIN))))
    render_section(lug_region, Plane.XY.offset(h.RING_HOLE_Z), RENDER_DIR / "section_lug_xy.png")
    render_section(lug_region, Plane.YZ.offset(h.LUG_HANG_X), RENDER_DIR / "section_lug_yz.png")
    stop_corner = Compound(part.intersect(h.box(h.STOP_X - 10, h.X_MAX, 0, h.DISPLAY_Y0 + 12, 0, h.THICKNESS)))
    render_section(stop_corner, Plane.XY.offset((h.DISPLAY_Z0 + h.DISPLAY_Z1) / 2), RENDER_DIR / "section_end_stop_xy.png")
    render_section(stop_corner + displayed_corner(cards[2]), Plane.XY.offset((h.DISPLAY_Z0 + h.DISPLAY_Z1) / 2 - 0.1), RENDER_DIR / "section_end_stop_xy_loaded.png")
    render_views(print_part, RENDER_DIR, "print_tied", views=("top", "isometric"), svg=False)
    notch = h.box(h.X_MIN, h.X_MIN + 18, h.SCALLOP_Y - 18, h.SCALLOP_Y + 18, 0, h.THICKNESS)
    render_section(Compound(print_part.intersect(notch)), Plane.XY.offset((h.STORED_Z1 + h.DISPLAY_Z0) / 2), RENDER_DIR / "section_bed_tie_xy.png")
    render_section(Compound(print_part.intersect(notch)), Plane.YZ.offset(h.X_MIN + h.BED_TIE_THICKNESS / 2), RENDER_DIR / "section_bed_tie_yz.png")
    run_checks(part, print_part, cards, key)


if __name__ == "__main__":
    main()
