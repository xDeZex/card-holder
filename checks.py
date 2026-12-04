from build123d import Align, Axis, Box, Cylinder, Pos

import holder as h
from cadtools import interference_volume, validity_report

CONTACT_VOLUME_MM3 = 1e-4
TRAVEL_LIMIT = 4.0
TRAVEL_RESOLUTION = 0.01
CAPTURE_TRAVEL_MAX = 1.0
VISIBLE_FRACTION_MIN = 0.85
RAY_GRID_STEP = 2.0
MIN_STRUCTURAL_WALL = 0.8
MIN_KEYRING_MATERIAL = 3.0
MAX_SNAP_STRAIN = 0.02
MIN_HOOK_ENGAGEMENT = 0.5
MIN_LATCH_OVERLAP = 0.8

DIRECTIONS = {"+X": (1, 0, 0), "-X": (-1, 0, 0), "+Y": (0, 1, 0), "-Y": (0, -1, 0), "+Z": (0, 0, 1), "-Z": (0, 0, -1)}


def moved(shape, direction, distance):
    return shape.translate(tuple(component * distance for component in direction))


def travel(part, shape, direction):
    if interference_volume(part, moved(shape, direction, TRAVEL_LIMIT)) <= CONTACT_VOLUME_MM3:
        probe = sum(
            interference_volume(part, moved(shape, direction, TRAVEL_LIMIT * step / 8)) for step in range(1, 8)
        )
        if probe <= CONTACT_VOLUME_MM3:
            return None
    low, high = 0.0, TRAVEL_LIMIT
    for step in range(1, 41):
        distance = TRAVEL_LIMIT * step / 40
        if interference_volume(part, moved(shape, direction, distance)) > CONTACT_VOLUME_MM3:
            low, high = distance - TRAVEL_LIMIT / 40, distance
            break
    while high - low > TRAVEL_RESOLUTION:
        middle = (low + high) / 2
        if interference_volume(part, moved(shape, direction, middle)) > CONTACT_VOLUME_MM3:
            high = middle
        else:
            low = middle
    return round(low, 2)


def solid_fraction(part, x0, x1, y0, y1, z0, z1):
    probe = Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=(Align.MIN,) * 3)
    return interference_volume(part, probe) / probe.volume


def visible_fraction(part, card):
    box = card.bounding_box()
    z = box.max.Z + 0.01
    total = seen = 0
    x = box.min.X + RAY_GRID_STEP / 2
    while x < box.max.X:
        y = box.min.Y + RAY_GRID_STEP / 2
        while y < box.max.Y:
            hits = part.find_intersection_points(Axis((x, y, z), (0, 0, 1)))
            total += 1
            seen += not any(point.Z > z for point, _ in hits)
            y += RAY_GRID_STEP
        x += RAY_GRID_STEP
    return seen / total, total


def check(label, ok, evidence):
    print(f"{'PASS' if ok else 'FAIL'}  {label}: {evidence}")
    return ok


def run_checks(part, cards, key):
    results = []
    report = validity_report(part)
    size = tuple(round(v, 2) for v in report["bounding_box_size_mm"])
    results.append(check("valid single solid", report["is_valid"] and report["solid_count"] == 1, f"valid={report['is_valid']} solids={report['solid_count']}"))
    print(f"INFO  bounding box mm: {size}")
    print(f"INFO  mass g: PLA {report['mass_g']:.2f}, PETG {validity_report(part, 1.27)['mass_g']:.2f}; volume mm3 {report['volume_mm3']:.0f}")

    items = {"card 1": cards[0], "card 2": cards[1], "card 3": cards[2], "YubiKey": key}
    names = list(items)
    worst = 0.0
    for name in names:
        worst = max(worst, interference_volume(part, items[name]))
    for index, first in enumerate(names):
        for second in names[index + 1:]:
            worst = max(worst, interference_volume(items[first], items[second]))
    results.append(check("zero interference, holder vs 3 cards + YubiKey and pairwise", worst <= 1e-6, f"max {worst:.6f} mm3 over 10 pairs"))

    stack = cards[0] + cards[1] + cards[2]
    card_travel = {name: travel(part, stack, direction) for name, direction in DIRECTIONS.items()}
    key_travel = {name: travel(part, key, direction) for name, direction in DIRECTIONS.items()}
    print(f"INFO  measured free travel of 3-card stack before contact, mm: {card_travel}")
    print(f"INFO  measured free travel of YubiKey before contact, mm: {key_travel}")
    designed_card = {"+X": h.CARD_CLEARANCE_SIDE, "-X": h.CARD_CLEARANCE_SIDE, "+Y": h.CARD_CLEARANCE_TOP, "-Y": h.CARD_CLEARANCE_BOTTOM, "-Z": 0.0}
    designed_key = {"+X": h.KEY_CLEARANCE_END, "-X": h.KEY_CLEARANCE_END, "+Y": h.KEY_CLEARANCE_SIDE, "-Y": h.KEY_CLEARANCE_SIDE, "+Z": h.KEY_CLEARANCE_Z, "-Z": 0.0}
    results.append(check(
        "card clearances as designed",
        all(card_travel[k] is not None and abs(card_travel[k] - v) <= 0.02 for k, v in designed_card.items())
        and card_travel["+Z"] is not None and card_travel["+Z"] >= h.CARD_CLEARANCE_Z - 0.02,
        f"designed {designed_card}, +Z >= {h.CARD_CLEARANCE_Z} (at wall; lip is chamfered)",
    ))
    results.append(check(
        "YubiKey clearances as designed",
        all(key_travel[k] is not None and abs(key_travel[k] - v) <= 0.02 for k, v in designed_key.items()),
        f"designed {designed_key}",
    ))
    results.append(check(
        "cards captured in +-X, +-Y, +-Z (rigid translation hits holder)",
        all(v is not None and v <= CAPTURE_TRAVEL_MAX for v in card_travel.values()),
        f"max travel {max(v if v is not None else 99 for v in card_travel.values())} mm",
    ))
    results.append(check(
        "YubiKey captured in +-X, +-Y, +-Z (rigid translation hits holder)",
        all(v is not None and v <= CAPTURE_TRAVEL_MAX for v in key_travel.values()),
        f"max travel {max(v if v is not None else 99 for v in key_travel.values())} mm",
    ))

    front_lift = travel(part, cards[0], DIRECTIONS["+Z"])
    lone_front_card = moved(cards[0], DIRECTIONS["+Z"], front_lift)
    lone_exit = travel(part, lone_front_card, DIRECTIONS["+Y"])
    results.append(check(
        "single card pushed fully forward is still stopped by the latch",
        lone_exit is not None and lone_exit <= CAPTURE_TRAVEL_MAX and h.LATCH_OVERLAP_MIN >= MIN_LATCH_OVERLAP,
        f"lifted {front_lift} mm, +Y travel {lone_exit} mm, latch overlap on that card {h.LATCH_OVERLAP_MIN:.2f} mm",
    ))
    shifted_key = moved(key, DIRECTIONS["+Y"], h.KEY_CLEARANCE_SIDE - 0.01)
    shifted_exit = travel(part, shifted_key, DIRECTIONS["+X"])
    results.append(check(
        "YubiKey shifted fully away from the hook is still stopped by it",
        shifted_exit is not None and shifted_exit <= CAPTURE_TRAVEL_MAX and h.HOOK_ENGAGEMENT_MIN >= MIN_HOOK_ENGAGEMENT,
        f"+X travel {shifted_exit} mm, hook overlap on flat end {h.HOOK_ENGAGEMENT_MIN:.2f} mm (uses corner radius estimate)",
    ))
    exposed = h.KEY_FREE_END_X - h.KEY_BAND_END_X
    tilt_lift = h.KEY_CLEARANCE_Z * (1 + exposed / h.KEY_BODY_BAND)
    results.append(check(
        "YubiKey cannot tilt out over the hook",
        tilt_lift < h.THICKNESS - h.FLOOR - 1.0,
        f"free-end lift {tilt_lift:.2f} mm under {h.KEY_BODY_BAND:.1f} mm body band vs hook height {h.THICKNESS - h.FLOOR:.2f} mm",
    ))

    fraction, rays = visible_fraction(part, cards[-1])
    window_w = h.POCKET_WIDTH - 2 * h.LIP_OVERHANG
    window_h = h.POCKET_HEIGHT - h.LIP_OVERHANG
    results.append(check(
        "displayed card visible from the front",
        fraction >= VISIBLE_FRACTION_MIN,
        f"{fraction:.1%} of {rays} +Z rays from the top card face are unobstructed; opening {window_w:.2f} x {window_h:.2f} mm",
    ))

    walls = {
        "floor": h.FLOOR, "side wall": h.SIDE_WALL, "divider wall": h.DIVIDER_WALL, "bottom wall / hook arm": h.BOTTOM_WALL,
        "YubiKey ceiling": h.KEY_CEILING, "lip tip": h.LIP_TIP, "top bar / lug": h.TOP_BAR_THICKNESS, "latch tongue": h.FLOOR,
    }
    half = h.WIDTH / 2
    probes = {
        "floor": solid_fraction(part, 5, 15, h.POCKET_Y0 + 2, h.POCKET_Y0 + 10, 0, h.FLOOR),
        "side wall": solid_fraction(part, half - h.SIDE_WALL, half, h.POCKET_Y0 + 5, h.POCKET_Y0 + 40, 0, h.LIP_UNDERSIDE_Z),
        "divider wall": solid_fraction(part, -15, 0, h.KEY_POCKET_Y1, h.POCKET_Y0, 0, h.LIP_UNDERSIDE_Z),
        "bottom wall": solid_fraction(part, -15, 0, 0, h.BOTTOM_WALL, 0, h.LIP_UNDERSIDE_Z),
        "YubiKey ceiling": solid_fraction(part, h.KEY_POCKET_X0, h.KEY_BAND_END_X, h.KEY_POCKET_Y0, h.KEY_POCKET_Y1, h.KEY_CEILING_Z, h.THICKNESS),
    }
    results.append(check(
        "minimum structural wall",
        min(walls.values()) >= MIN_STRUCTURAL_WALL - 1e-9 and all(abs(v - 1) < 1e-6 for v in probes.values()),
        f"min {min(walls.values()):.2f} mm of { {k: round(v, 2) for k, v in walls.items()} }; solid-fill probes {{{', '.join(f'{k}: {v:.3f}' for k, v in probes.items())}}}",
    ))

    centred = (Align.CENTER, Align.CENTER, Align.MIN)
    hole_probe = Pos(0, h.LUG_HOLE_Y, 0) * Cylinder(h.KEYRING_HOLE_DIAMETER / 2 - 0.01, h.LUG_THICKNESS, align=centred)
    oversize_probe = Pos(0, h.LUG_HOLE_Y, 0) * Cylinder(h.KEYRING_HOLE_DIAMETER / 2 + 0.05, h.LUG_THICKNESS, align=centred)
    ring = Pos(0, h.LUG_HOLE_Y, 0) * (
        Cylinder(h.KEYRING_HOLE_DIAMETER / 2 + h.KEYRING_HOLE_MATERIAL, h.LUG_THICKNESS, align=centred)
        - Cylinder(h.KEYRING_HOLE_DIAMETER / 2, h.LUG_THICKNESS, align=centred)
    )
    ring_fill = interference_volume(part, ring) / ring.volume
    results.append(check(
        "keyring hole and material around it",
        interference_volume(part, hole_probe) <= 1e-6 and interference_volume(part, oversize_probe) > 1e-3
        and abs(ring_fill - 1) < 1e-6 and h.KEYRING_HOLE_MATERIAL >= MIN_KEYRING_MATERIAL,
        f"hole {h.KEYRING_HOLE_DIAMETER:.1f} mm clear; {h.KEYRING_HOLE_MATERIAL:.1f} mm solid ring all round (fill {ring_fill:.4f}), {h.LUG_THICKNESS:.1f} mm thick",
    ))

    arm_free = h.ARM_LENGTH - h.HOOK_LENGTH
    arm_strain = 1.5 * h.ARM_THICKNESS * h.HOOK_PROTRUSION / arm_free**2
    latch_strain = 1.5 * h.FLOOR * h.LATCH_BUMP_HEIGHT / (h.LATCH_LENGTH - h.LATCH_ZONE + h.LATCH_SLOT) ** 2
    results.append(check(
        "snap elements stay within elastic strain at full release deflection",
        max(arm_strain, latch_strain) <= MAX_SNAP_STRAIN,
        f"hook arm {arm_strain:.2%} at {h.HOOK_PROTRUSION} mm, card latch {latch_strain:.2%} at {h.LATCH_BUMP_HEIGHT} mm",
    ))

    print(f"RESULT {sum(results)}/{len(results)} checks passed")
    assert all(results)


if __name__ == "__main__":
    run_checks(h.build_holder(), h.seated_cards(), h.seated_key())
