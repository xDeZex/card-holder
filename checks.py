from math import cos, radians, sin

from build123d import Align, Axis, Box, Cylinder, Pos

import holder as h
from cadtools import interference_volume, validity_report

CONTACT_VOLUME_MM3 = 1e-4
TRAVEL_LIMIT = 4.0
TRAVEL_RESOLUTION = 0.01
CAPTURE_TRAVEL_MAX = 1.5
VISIBLE_FRACTION_MIN = 0.85
RAY_GRID_STEP = 2.0
MIN_STRUCTURAL_WALL = 0.8
MIN_RING_MATERIAL_LOAD_PATH = 3.0
MIN_BUMP_OVERLAP = 0.3
MAX_CARD_STRAIN = h.CARD_YIELD_STRAIN / 3
MAX_CARD_FORCE_N = 10.0
MAX_PROTRUSION_SLENDERNESS = 2.0
MAX_HOLDER_DEFLECTION_MM = 0.02
HOLDER_MODULUS_MPA = 2000.0
SLIDE_STEP = 4.0
KEY_EXIT_TILT_DEG = 25.0
RING_DIAMETERS = (25.0, 30.0)

DIRECTIONS = {"+X": (1, 0, 0), "-X": (-1, 0, 0), "+Y": (0, 1, 0), "-Y": (0, -1, 0), "+Z": (0, 0, 1), "-Z": (0, 0, -1)}


def moved(shape, direction, distance):
    return shape.translate(tuple(component * distance for component in direction))


def hits(obstacles, shape):
    return sum(interference_volume(obstacle, shape) for obstacle in obstacles) > CONTACT_VOLUME_MM3


def travel(obstacles, shape, direction):
    steps = 40
    for step in range(1, steps + 1):
        distance = TRAVEL_LIMIT * step / steps
        if hits(obstacles, moved(shape, direction, distance)):
            low, high = distance - TRAVEL_LIMIT / steps, distance
            break
    else:
        return None
    while high - low > TRAVEL_RESOLUTION:
        middle = (low + high) / 2
        if hits(obstacles, moved(shape, direction, middle)):
            high = middle
        else:
            low = middle
    return round(low, 2)


def travels(obstacles, shape):
    return {name: travel(obstacles, shape, direction) for name, direction in DIRECTIONS.items()}


def captured(result):
    return all(value is not None and value <= CAPTURE_TRAVEL_MAX for value in result.values())


def matches(result, designed):
    return all(result[name] is not None and abs(result[name] - value) <= 0.02 for name, value in designed.items())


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
            found = part.find_intersection_points(Axis((x, y, z), (0, 0, 1)))
            total += 1
            seen += not any(point.Z > z for point, _ in found)
            y += RAY_GRID_STEP
        x += RAY_GRID_STEP
    return seen / total, total


def slide_obstruction(part, card):
    x_max = z_min = z_max = None
    blocked_steps = steps = 0
    distance = h.CARD_CLEARANCE_SLIDE_END + 0.05
    while distance < h.CARD_WIDTH + h.MOUTH_SILL:
        steps += 1
        overlap = part.intersect(moved(card, DIRECTIONS["-X"], distance))
        solids = [solid for shape in overlap or [] for solid in shape.solids() if solid.volume > CONTACT_VOLUME_MM3]
        if solids:
            blocked_steps += 1
            for solid in solids:
                box = solid.bounding_box()
                x_max = box.max.X if x_max is None else max(x_max, box.max.X)
                z_min = box.min.Z if z_min is None else min(z_min, box.min.Z)
                z_max = box.max.Z if z_max is None else max(z_max, box.max.Z)
        distance += SLIDE_STEP
    return {"steps": steps, "blocked": blocked_steps, "x_max": x_max, "z_min": z_min, "z_max": z_max}


def bow_estimate(bow, free_length):
    inertia = h.CARD_HEIGHT * h.CARD_THICKNESS**3 / 12
    strain = 1.5 * bow * h.CARD_THICKNESS / free_length**2
    force = 3 * h.CARD_ELASTIC_MODULUS_MPA * inertia * bow / free_length**3
    return strain, force


def check(label, ok, evidence):
    print(f"{'PASS' if ok else 'FAIL'}  {label}: {evidence}")
    return bool(ok)


def run_checks(part, cards, key):
    results = []
    stored_inner, stored_outer, displayed = cards
    holder = [part]

    report = validity_report(part)
    size = tuple(round(v, 2) for v in report["bounding_box_size_mm"])
    results.append(check("valid single solid", report["is_valid"] and report["solid_count"] == 1, f"valid={report['is_valid']} solids={report['solid_count']}"))
    print(f"INFO  bounding box mm (width, height incl. lug, thickness): {size}; body {h.WIDTH:.2f} x {h.HEIGHT:.2f} x {h.THICKNESS:.2f}")
    print(f"INFO  mass g: PLA {report['mass_g']:.2f}, PETG {validity_report(part, 1.27)['mass_g']:.2f}; volume mm3 {report['volume_mm3']:.0f}")

    items = {"stored card inner": stored_inner, "stored card outer": stored_outer, "displayed card": displayed, "YubiKey": key}
    names = list(items)
    worst = max(interference_volume(part, items[name]) for name in names)
    for index, first in enumerate(names):
        for second in names[index + 1:]:
            worst = max(worst, interference_volume(items[first], items[second]))
    results.append(check("zero interference, holder vs 3 cards + YubiKey and pairwise", worst <= 1e-6, f"max {worst:.6f} mm3 over 10 pairs"))

    print("INFO  capture method: rigid-body translation of each seated item along +-X, +-Y, +-Z until it overlaps the holder (bisection, 0.01 mm). It does not model rotation, card bending, friction or impact loads.")
    edge, end, gap = h.CARD_CLEARANCE_EDGE, h.CARD_CLEARANCE_SLIDE_END, h.CARD_CLEARANCE_Z
    stored_float = h.STORED_Z1 - h.STORED_Z0 - h.CARD_THICKNESS
    display_travel = travels(holder, displayed)
    inner_travel = travels(holder, stored_inner)
    outer_travel = travels(holder, stored_outer)
    pair_travel = travels(holder, stored_inner + stored_outer)
    print(f"INFO  free travel mm, displayed card: {display_travel}")
    print(f"INFO  free travel mm, stored inner card alone: {inner_travel}")
    print(f"INFO  free travel mm, stored outer card alone: {outer_travel}")
    print(f"INFO  free travel mm, both stored cards together: {pair_travel}")
    results.append(check(
        "displayed card clearances as designed",
        matches(display_travel, {"+X": end, "-X": end, "+Y": edge, "-Y": edge, "+Z": gap, "-Z": 0.0}),
        f"designed +-X {end}, +-Y {edge}, +Z {gap}, -Z 0",
    ))
    results.append(check(
        "stored card clearances as designed",
        matches(inner_travel, {"+X": end, "-X": end, "+Y": edge, "-Y": edge, "+Z": 0.0, "-Z": stored_float})
        and matches(pair_travel, {"+X": end, "-X": end, "+Y": edge, "-Y": edge, "+Z": 0.0, "-Z": gap}),
        f"designed +-X {end}, +-Y {edge}, -Z {gap} for the pair and {stored_float:.2f} for one card alone",
    ))
    results.append(check(
        "each card captured in +-X, +-Y, +-Z by the holder alone",
        captured(display_travel) and captured(inner_travel) and captured(outer_travel) and captured(pair_travel),
        f"max travel {max(max(t.values()) for t in (display_travel, inner_travel, outer_travel, pair_travel))} mm (limit {CAPTURE_TRAVEL_MAX})",
    ))

    lifted_display = moved(displayed, DIRECTIONS["+Z"], gap - 0.01)
    lifted_stored = moved(stored_inner, DIRECTIONS["-Z"], stored_float - 0.01)
    display_exit = travel(holder, lifted_display, DIRECTIONS["-X"])
    stored_exit = travel(holder, lifted_stored, DIRECTIONS["-X"])
    results.append(check(
        "card floated fully away from its bump is still stopped by it",
        display_exit is not None and stored_exit is not None and max(display_exit, stored_exit) <= h.MOUTH_SILL
        and min(h.DISPLAY_BUMP_OVERLAP_MIN, h.STORED_BUMP_OVERLAP_MIN) >= MIN_BUMP_OVERLAP,
        f"-X travel displayed {display_exit} mm, single stored {stored_exit} mm; bump overlap on card edge >= {h.DISPLAY_BUMP_OVERLAP_MIN:.2f} / {h.STORED_BUMP_OVERLAP_MIN:.2f} mm",
    ))

    key_travel = travels(holder, key)
    key_locked = travels([part, lifted_display], key)
    print(f"INFO  free travel mm, YubiKey vs holder alone: {key_travel}")
    print(f"INFO  free travel mm, YubiKey vs holder + displayed card at its highest: {key_locked}")
    results.append(check(
        "YubiKey clearances as designed",
        matches(key_travel, {"+X": h.KEY_CLEARANCE_END, "-X": h.KEY_CLEARANCE_END, "+Y": h.KEY_CLEARANCE_SIDE, "-Y": h.KEY_CLEARANCE_SIDE, "-Z": 0.0})
        and matches(travels([part, displayed], key), {"+Z": h.KEY_CLEARANCE_Z}),
        f"designed +-X {h.KEY_CLEARANCE_END}, +-Y {h.KEY_CLEARANCE_SIDE}, -Z 0, +Z {h.KEY_CLEARANCE_Z} to the displayed card",
    ))
    pocket_depth = h.DISPLAY_Z0 - h.KEY_Z0
    results.append(check(
        "YubiKey captured in +-X, +-Y, +-Z with the displayed card in place",
        captured(key_locked) and key_locked["+Z"] < pocket_depth / 2,
        f"max travel {max(key_locked.values())} mm; +Z {key_locked['+Z']} mm vs {pocket_depth:.2f} mm pocket depth it would have to rise",
    ))

    pivot = Axis((0, key.bounding_box().min.Y, h.KEY_Z0), (1, 0, 0))
    tilt_shift = h.KEY_THICKNESS * sin(radians(KEY_EXIT_TILT_DEG)) - 0.2
    tilted = key.rotate(pivot, KEY_EXIT_TILT_DEG).translate((0, tilt_shift, 0))
    out = (0, cos(radians(KEY_EXIT_TILT_DEG)), sin(radians(KEY_EXIT_TILT_DEG)))
    path_clear = not any(hits(holder, moved(tilted, out, distance)) for distance in (0, 2, 4, 8, 12, 16, 20))
    path_locked = hits([displayed], tilted)
    results.append(check(
        "YubiKey removal path by hand exists once the displayed card is out, and is closed while it is in",
        path_clear and path_locked and key_travel["+Z"] is not None,
        f"tilted {KEY_EXIT_TILT_DEG:.0f} deg about its lower edge then slid 20 mm out along its plane: interference-free={path_clear}; same pose overlaps the displayed card={path_locked}; "
        f"straight +Z lift without the card is stopped by the bottom lip after {key_travel['+Z']} mm",
    ))

    fraction, rays = visible_fraction(part, displayed)
    results.append(check(
        "displayed card visible from the front, portrait",
        fraction >= VISIBLE_FRACTION_MIN and h.CARD_HEIGHT > h.CARD_WIDTH,
        f"{fraction:.1%} of {rays} +Z rays from the displayed card face are unobstructed; card long axis {h.CARD_HEIGHT} mm along Y (hanging direction)",
    ))

    walls = {
        "back skin under YubiKey": h.BACK_SKIN, "divider between pockets": h.DIVIDER, "lip": h.LIP_THICKNESS,
        "end stop wall": h.END_STOP_WALL, "bottom wall": h.BOTTOM_WALL, "footer divider wall": h.FOOTER_DIVIDER_WALL,
        "top wall": h.TOP_WALL, "ring hole side": h.RING_HOLE_SIDE_MATERIAL,
    }
    mid_y = (h.KEY_POCKET_Y0 + h.KEY_POCKET_Y1) / 2
    probes = {
        "back skin": solid_fraction(part, 5, 15, mid_y - 3, mid_y + 3, 0, h.BACK_SKIN),
        "divider": solid_fraction(part, 0, 20, h.STORED_Y0 + 5, h.DISPLAY_Y1 - 5, h.STORED_Z1, h.DISPLAY_Z0),
        "bottom wall": solid_fraction(part, -15, 15, 0, h.BOTTOM_WALL, 0, h.THICKNESS),
        "footer divider wall": solid_fraction(part, -15, 15, h.KEY_POCKET_Y1, h.STORED_Y0, h.LIP_THICKNESS, h.DISPLAY_Z0),
        "top wall": solid_fraction(part, -15, 15, h.STORED_Y1, h.HEIGHT, 0, h.THICKNESS),
        "end stop": solid_fraction(part, h.STOP_X, h.X_MAX, h.DISPLAY_Y0 + h.EDGE_CHAMFER, h.DISPLAY_Y0 + h.LIP_OVERHANG + h.LIP_CORNER_GUSSET, h.DISPLAY_Z0, h.THICKNESS),
        "lip": solid_fraction(part, 5, 20, h.DISPLAY_Y0, h.DISPLAY_Y0 + h.LIP_OVERHANG, h.DISPLAY_Z1, h.THICKNESS),
    }
    results.append(check(
        "minimum structural wall",
        min(walls.values()) >= MIN_STRUCTURAL_WALL - 1e-9 and all(abs(v - 1) < 1e-6 for v in probes.values()),
        f"min {min(walls.values()):.2f} mm of { {k: round(v, 2) for k, v in walls.items()} }; solid-fill probes {{{', '.join(f'{k}: {v:.3f}' for k, v in probes.items())}}}",
    ))

    centre = (h.X_CENTRE, h.RING_HOLE_Y, h.RING_HOLE_Z)
    radius = h.RING_HOLE_DIAMETER / 2
    lug_span = h.LUG_TOP_WIDTH + 2 * h.LUG_FLANK
    along_x = Pos(*centre) * Cylinder(radius - 0.01, lug_span).rotate(Axis.Y, 90)
    along_x_oversize = Pos(*centre) * Cylinder(radius + 0.05, h.LUG_TOP_WIDTH).rotate(Axis.Y, 90)
    along_z = Pos(*centre) * Cylinder(radius - 0.01, h.THICKNESS)
    above = solid_fraction(part, h.X_CENTRE - h.LUG_TOP_WIDTH / 2, h.X_CENTRE + h.LUG_TOP_WIDTH / 2, h.RING_HOLE_Y + radius + 0.01, h.RING_HOLE_Y + radius + h.RING_HOLE_MATERIAL_ABOVE, 0, h.THICKNESS)
    side = min(
        solid_fraction(part, h.X_CENTRE - h.LUG_TOP_WIDTH / 2, h.X_CENTRE + h.LUG_TOP_WIDTH / 2, h.HEIGHT, h.HEIGHT + h.LUG_HEIGHT, z0, z1)
        for z0, z1 in ((0, h.RING_HOLE_SIDE_MATERIAL - 0.01), (h.THICKNESS - h.RING_HOLE_SIDE_MATERIAL + 0.01, h.THICKNESS))
    )
    results.append(check(
        "ring hole size, sideways orientation and material around it",
        interference_volume(part, along_x) <= 1e-6 and interference_volume(part, along_x_oversize) > 1e-3
        and interference_volume(part, along_z) > 1.0 and abs(above - 1) < 1e-6 and abs(side - 1) < 1e-6
        and h.RING_HOLE_MATERIAL_ABOVE >= MIN_RING_MATERIAL_LOAD_PATH and h.RING_HOLE_SIDE_MATERIAL >= MIN_STRUCTURAL_WALL,
        f"{h.RING_HOLE_DIAMETER:.1f} mm round hole clear along X (in the holder plane, across the width) through the whole lug; the same probe along Z is blocked, so no through-thickness hole; "
        f"{h.RING_HOLE_MATERIAL_ABOVE:.1f} mm solid above the hole in the hanging load path, {h.RING_HOLE_SIDE_MATERIAL:.2f} mm front and back",
    ))

    hole_top_length = h.LUG_TOP_WIDTH + h.RING_HOLE_MATERIAL_ABOVE
    hole_bottom_length = h.LUG_TOP_WIDTH + h.RING_HOLE_MATERIAL_ABOVE + h.RING_HOLE_DIAMETER
    radial_room = h.RING_HOLE_DIAMETER - h.RING_WIRE_DIAMETER
    sagittas = {
        diameter: (hole_top_length**2 / (8 * (diameter / 2 - h.RING_WIRE_DIAMETER)), hole_bottom_length**2 / (8 * (diameter / 2 - h.RING_WIRE_DIAMETER)))
        for diameter in RING_DIAMETERS
    }
    results.append(check(
        "assumed split ring passes the hole and can lie in the holder plane",
        h.RING_AXIAL_THICKNESS < h.RING_HOLE_DIAMETER and all(max(pair) < radial_room for pair in sagittas.values()),
        f"ring section {h.RING_WIRE_DIAMETER} radial x {h.RING_AXIAL_THICKNESS} axial mm in a {h.RING_HOLE_DIAMETER} mm hole; ring curvature needs "
        + ", ".join(f"{pair[0]:.2f} (hanging) / {pair[1]:.2f} (folded down) mm for a {diameter:.0f} mm ring" for diameter, pair in sagittas.items())
        + f" of the {radial_room:.1f} mm radial room",
    ))

    paths = {
        "displayed card": (displayed, [part], h.DISPLAY_Z0, 1, h.DISPLAY_FREE_LENGTH),
        "stored inner card": (stored_inner, [part], h.STORED_Z1, -1, h.STORED_FREE_LENGTH),
        "stored outer card (inner one in place)": (stored_outer, [part], h.STORED_Z1 - h.CARD_THICKNESS, -1, h.STORED_FREE_LENGTH),
    }
    path_ok = True
    path_text = []
    for name, (card, obstacles, face_z, direction, free_length) in paths.items():
        found = slide_obstruction(part, card)
        sill = Pos(h.X_MIN, card.bounding_box().min.Y, min(face_z, face_z + direction * 3)) * Box(h.MOUTH_SILL, h.CARD_HEIGHT, 3, align=(Align.MIN,) * 3)
        crest = [solid.bounding_box() for shape in part.intersect(sill) or [] for solid in shape.solids()]
        bow = max(max(abs(box.max.Z - face_z), abs(box.min.Z - face_z)) for box in crest)
        strain, force = bow_estimate(bow, free_length)
        only_bump = found["blocked"] > 0 and found["x_max"] <= h.MOUTH_X + 1e-6
        path_ok &= only_bump and strain <= MAX_CARD_STRAIN and force <= MAX_CARD_FORCE_N
        path_text.append(
            f"{name}: slides {h.CARD_WIDTH + h.MOUTH_SILL:.1f} mm along -X out of the open side (in along +X); over {found['steps']} positions the only overlap is the mouth bump "
            f"(x <= {found['x_max']:.2f}), which the trailing {free_length:.0f} mm of the card must bow {bow:.2f} mm to clear; strain {strain:.2%}, force about {force:.1f} N"
        )
    results.append(check(
        "insertion/removal path and single-card bow for each card",
        path_ok,
        "; ".join(path_text) + f". Limits: strain <= {MAX_CARD_STRAIN:.2%} (a third of {h.CARD_YIELD_STRAIN:.1%} PVC yield), force <= {MAX_CARD_FORCE_N} N; cantilever estimate with E = {h.CARD_ELASTIC_MODULUS_MPA:.0f} MPa, untested",
    ))

    _, worst_force = bow_estimate(h.STORED_BUMP_HEIGHT, h.STORED_FREE_LENGTH)
    lip_length = h.STOP_X - h.MOUTH_X - h.STORED_FREE_LENGTH
    lip_deflection = worst_force * h.LIP_OVERHANG**3 / (3 * HOLDER_MODULUS_MPA * lip_length * h.LIP_THICKNESS**3 / 12)
    slenderness = {
        "lip overhang/thickness": h.LIP_OVERHANG / h.LIP_THICKNESS,
        "display bump height/base": h.DISPLAY_BUMP_HEIGHT / h.MOUTH_SILL,
        "stored bump height/base": h.STORED_BUMP_HEIGHT / h.MOUTH_SILL,
        "lug height/root": h.LUG_HEIGHT / (h.LUG_TOP_WIDTH + h.LUG_FLANK),
    }
    results.append(check(
        "no feature relies on holder flex",
        max(slenderness.values()) <= MAX_PROTRUSION_SLENDERNESS and lip_deflection <= MAX_HOLDER_DEFLECTION_MM and worst <= 1e-6,
        f"by construction the model has no slots, arms, hooks or latches: every protrusion is a stub on a solid wall, slenderness { {k: round(v, 2) for k, v in slenderness.items()} } (limit {MAX_PROTRUSION_SLENDERNESS}); "
        f"all items seat with zero interference, so nothing is preloaded; the largest card bow force ({worst_force:.1f} N) deflects a lip by {lip_deflection * 1000:.1f} um against a card bow of {h.STORED_BUMP_HEIGHT} mm",
    ))

    print(f"RESULT {sum(results)}/{len(results)} checks passed")
    assert all(results)


if __name__ == "__main__":
    run_checks(h.build_holder(), h.seated_cards(), h.seated_key())
