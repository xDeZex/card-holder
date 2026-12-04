from pathlib import Path

from build123d import Compound, Plane

import holder as h
from cadtools import export_part, render_section, render_views, validity_report
from checks import run_checks

PRINT_DIR = Path("print")
RENDER_DIR = Path("renders")
COLOURS = {"holder": "#243c66", "card 1": "#008878", "card 2": "#3aa89a", "card 3 (displayed)": "#c25718", "YubiKey": "#933a92"}


def main():
    part = h.build_holder()
    cards = h.seated_cards()
    key = h.seated_key()
    report = validity_report(part)
    assert report["is_valid"] and report["solid_count"] == 1, report
    export_part(part, PRINT_DIR, "badge_holder")
    render_views(part, RENDER_DIR, "holder", svg=False)
    scene = {"holder": part, "card 1": cards[0], "card 2": cards[1], "card 3 (displayed)": cards[2], "YubiKey": key}
    render_views(scene, RENDER_DIR, "assembly", colours=COLOURS, svg=False)
    assembly = Compound([part, *cards, key])
    mid_card_y = h.POCKET_Y0 + 25
    mid_key_y = h.KEY_POCKET_Y0 + h.KEY_POCKET_WIDTH / 2
    render_section(part, Plane.XZ.offset(-mid_card_y), RENDER_DIR / "section_card_pocket_lips_xz.png")
    render_section(part, Plane.YZ, RENDER_DIR / "section_centre_yz.png")
    render_section(assembly, Plane.YZ, RENDER_DIR / "section_centre_yz_loaded.png")
    render_section(assembly, Plane.XZ.offset(-mid_card_y), RENDER_DIR / "section_card_pocket_lips_xz_loaded.png")
    render_section(assembly, Plane.XZ.offset(-mid_key_y), RENDER_DIR / "section_key_seat_xz_loaded.png")
    render_section(part, Plane.XZ.offset(-mid_key_y), RENDER_DIR / "section_key_seat_xz.png")
    render_section(part, Plane.XY.offset(h.FLOOR + 1.5), RENDER_DIR / "section_key_seat_xy.png")
    render_section(part, Plane.YZ.offset(h.KEY_STEP_X + 2), RENDER_DIR / "section_key_band_yz.png")
    run_checks(part, cards, key)


if __name__ == "__main__":
    main()
