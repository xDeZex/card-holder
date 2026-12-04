import json
from math import isclose
from pathlib import Path

from build123d import Align, Box, Cylinder, Plane, import_step, import_stl
from PIL import Image

from cadtools import (
    export_part,
    interference_volume,
    render_preview,
    render_section,
    render_views,
    validity_report,
)
from reference import FlushFace, id1_card_centered_xy_bottom_z0, yubikey_centered_xy_bottom_z0


def main():
    output = Path("output/smoke")
    plate = Box(110, 80, 6, align=(Align.CENTER, Align.CENTER, Align.MIN))
    pocket = Box(40, 25, 4, align=(Align.CENTER, Align.CENTER, Align.MIN)).translate((-20, 0, 2))
    hole = Cylinder(4, 6, align=(Align.CENTER, Align.CENTER, Align.MIN)).translate((35, 0, 0))
    placeholder = plate - pocket - hole
    report = validity_report(placeholder)
    assert report["is_valid"] and report["solid_count"] == 1
    assert isclose(report["volume_mm3"], 48498.40710525538, abs_tol=1e-6)
    assert all(isclose(actual, expected, abs_tol=1e-6) for actual, expected in zip(report["bounding_box_size_mm"], (110, 80, 6)))
    assert isclose(report["mass_g"], 60.13802481051667, abs_tol=1e-8)
    assert isclose(validity_report(placeholder, density_g_cm3=1.0)["mass_g"], 48.49840710525538, abs_tol=1e-8)
    exports = export_part(placeholder, output, "placeholder")
    assert all(path.is_file() and path.stat().st_size > 100 for path in exports.values())
    assert isclose(validity_report(import_step(exports["step"]))["volume_mm3"], 48498.40710525538, abs_tol=1e-6)
    assert len(import_stl(exports["stl"]).faces()) > 0
    card = id1_card_centered_xy_bottom_z0().translate((0, 0, 9))
    key = yubikey_centered_xy_bottom_z0().translate((65, 0, 0))
    assert all(isclose(actual, expected, abs_tol=1e-6) for actual, expected in zip(validity_report(card)["bounding_box_size_mm"], (85.60, 53.98, 0.76)))
    for flush_face in FlushFace:
        reference_key = yubikey_centered_xy_bottom_z0(flush_face=flush_face)
        key_report = validity_report(reference_key)
        assert key_report["is_valid"] and key_report["solid_count"] == 1
        assert all(isclose(actual, expected, abs_tol=1e-6) for actual, expected in zip(key_report["bounding_box_size_mm"], (18, 45, 3.3)))
        bottom_tongue_probe = Box(1, 1, 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN)).translate((0, 20, 0.2))
        top_tongue_probe = Box(1, 1, 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN)).translate((0, 20, 2.5))
        expected_bottom = 0.5 if flush_face == FlushFace.BACK_Z_ZERO else 0.0
        expected_top = 0.5 if flush_face == FlushFace.FRONT_Z_MAX else 0.0
        assert isclose(interference_volume(reference_key, bottom_tongue_probe), expected_bottom, abs_tol=1e-8)
        assert isclose(interference_volume(reference_key, top_tongue_probe), expected_top, abs_tol=1e-8)
        keyring_probe = Cylinder(1, 3.3, align=(Align.CENTER, Align.CENTER, Align.MIN)).translate((0, -17.3, 0))
        assert isclose(interference_volume(reference_key, keyring_probe), 0.0, abs_tol=1e-8)
    interference = {
        "placeholder_card_mm3": interference_volume(placeholder, card),
        "placeholder_yubikey_mm3": interference_volume(placeholder, key),
        "card_yubikey_mm3": interference_volume(card, key),
        "positive_control_mm3": interference_volume(placeholder, Box(2, 3, 1, align=(Align.CENTER, Align.CENTER, Align.MIN)).translate((0, 30, 1))),
        "touching_control_mm3": interference_volume(placeholder, Box(2, 3, 1, align=(Align.CENTER, Align.CENTER, Align.MIN)).translate((0, 30, 6))),
    }
    assert all(isclose(interference[name], 0.0, abs_tol=1e-8) for name in ("placeholder_card_mm3", "placeholder_yubikey_mm3", "card_yubikey_mm3", "touching_control_mm3"))
    assert isclose(interference["positive_control_mm3"], 6.0, abs_tol=1e-8)
    scene = {"placeholder": placeholder, "ID-1 card": card, "YubiKey dummy": key}
    colours = {"placeholder": "#243c66", "ID-1 card": "#008878", "YubiKey dummy": "#c25718"}
    previews = render_views(scene, output, "assembly", colours=colours, hidden=True)
    single = render_preview(placeholder, output / "placeholder_isometric.png", svg=True)
    section_paths = render_section(placeholder, Plane.XY.offset(3), output / "placeholder_section_z3.png", svg=True)
    for paths in [*previews.values(), single, section_paths]:
        for path in paths.values():
            assert path.is_file() and path.stat().st_size > 100
        with Image.open(paths["png"]) as image:
            assert max(image.size) == 1200
            assert image.convert("RGB").getextrema() != ((255, 255), (255, 255), (255, 255))
    try:
        render_section(placeholder, Plane.XY.offset(100), output / "empty_section.png")
    except ValueError:
        pass
    else:
        raise AssertionError("An empty section must be rejected")
    print(json.dumps({"validity": report, "interference": interference, "exports": {key: str(value) for key, value in exports.items()}, "previews": {view: {key: str(value) for key, value in paths.items()} for view, paths in previews.items()}, "single": {key: str(value) for key, value in single.items()}, "section": {key: str(value) for key, value in section_paths.items()}}, indent=2))


if __name__ == "__main__":
    main()
