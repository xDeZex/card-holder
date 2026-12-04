import holder as h
from cadtools import interference_volume, validity_report


def run_checks(part, cards, key):
    report = validity_report(part)
    print("valid", report["is_valid"], "solids", report["solid_count"])
    print("bbox", tuple(round(v, 2) for v in report["bounding_box_size_mm"]), "mass_g", round(report["mass_g"], 2))
    assert report["is_valid"] and report["solid_count"] == 1


if __name__ == "__main__":
    run_checks(h.build_holder(), h.seated_cards(), h.seated_key())
