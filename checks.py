from math import asin, atan2, cos, degrees, radians, sin

import numpy as np
from build123d import Align, Axis, Box, CenterOf, Compound, Cylinder, GeomType, Plane, Pos, Torus, section
from PIL import Image, ImageDraw
from scipy import ndimage

import holder as h
from cadtools import interference_volume, validity_report

CONTACT_VOLUME_MM3 = 1e-4
TRAVEL_LIMIT = 4.0
TRAVEL_RESOLUTION = 0.01
CAPTURE_TRAVEL_MAX = 1.5
VISIBLE_FRACTION_MIN = 0.85
RAY_GRID_STEP = 2.0
MIN_STRUCTURAL_WALL = 1.0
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
RING_WIRES = (1.5, 2.0)
RING_WIRE_REQUIRED = 1.5
RING_SWING_ANGLES = (30, 60, 90, 120)
RING_SLIDES = (-2, -1, 0, 1, 2)
RING_SHIFTS = (-0.5, -0.25, 0, 0.25, 0.5)
RING_SWING_MIN_DEG = 90
MIN_RING_SIDE_MATERIAL = 1.2
MAX_HANG_TILT_DEG = 1.0
HOLDER_DENSITY = 1.27e-3
CARD_DENSITY = 1.35e-3
KEY_MASS_G = 3.0
LAYER_HEIGHT = 0.2
LAYER_PIXEL = 0.05
MAX_UNSUPPORTED_REACH = 1.0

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


def span(part, axis, component, minimum=None):
    values = [getattr(point, component) for point, _ in part.find_intersection_points(axis)]
    values = [value for value in values if minimum is None or value > minimum]
    return max(values) - min(values) if values else 0.0


def ring(wire, diameter):
    centreline = diameter / 2 - wire / 2
    turns = [Pos(0, 0, offset) * Torus(centreline, wire / 2) for offset in (-wire / 2, wire / 2)]
    return (turns[0] + turns[1]).translate((h.LUG_HANG_X, h.RING_HOLE_Y + centreline, h.RING_HOLE_Z))


def swings(obstacle, shape, axis, angle):
    turned = shape.rotate(axis, angle)
    a = radians(angle)
    poses = sorted(((x, r, p) for x in RING_SLIDES for r in RING_SHIFTS for p in RING_SHIFTS), key=lambda pose: abs(pose[0]) / 4 + abs(pose[1]) + abs(pose[2]))
    return any(
        not hits([obstacle], turned.translate((x, r * cos(a) - p * sin(a), r * sin(a) + p * cos(a))))
        for x, r, p in poses
    )


def outline(wire):
    points = []
    for edge in wire.order_edges():
        count = 1 if edge.geom_type == GeomType.LINE else 24
        run = [edge.position_at(index / count) for index in range(count + 1)]
        if points and (run[0] - points[-1]).length > (run[-1] - points[-1]).length:
            run.reverse()
        points.extend(run)
    return points


def layer_masks(part):
    box = part.bounding_box()
    y0, z0 = box.min.Y - LAYER_PIXEL * 4, box.min.Z - LAYER_PIXEL * 4
    size = (round((box.size.Y) / LAYER_PIXEL) + 8, round((box.size.Z) / LAYER_PIXEL) + 8)
    x = box.min.X + LAYER_HEIGHT / 2
    while x < box.max.X:
        mask = np.zeros((size[1], size[0]), dtype=bool)
        for face in section(part, section_by=Plane.YZ.offset(x)).faces():
            image = Image.new("1", size, 0)
            draw = ImageDraw.Draw(image)
            for wire, fill in [(face.outer_wire(), 1), *((inner, 0) for inner in face.inner_wires())]:
                draw.polygon([((p.Y - y0) / LAYER_PIXEL, (p.Z - z0) / LAYER_PIXEL) for p in outline(wire)], fill=fill)
            mask |= np.array(image, dtype=bool)
        yield x, mask, (y0, z0)
        x += LAYER_HEIGHT


def layer_support(part):
    previous = None
    islands = []
    worst = (0.0, None)
    layers = 0
    for x, mask, (y0, z0) in layer_masks(part):
        layers += 1
        if previous is not None:
            labels, count = ndimage.label(mask, structure=np.ones((3, 3)))
            near = ndimage.binary_dilation(previous, iterations=2)
            for index in range(1, count + 1):
                region = labels == index
                if region.sum() >= 4 and not (region & near).any():
                    rows, columns = np.nonzero(region)
                    islands.append((round(x, 2), round(float(y0 + columns.mean() * LAYER_PIXEL), 2), round(float(z0 + rows.mean() * LAYER_PIXEL), 2)))
            reach = ndimage.distance_transform_edt(~previous) * LAYER_PIXEL * mask
            if reach.max() > worst[0]:
                row, column = np.unravel_index(reach.argmax(), reach.shape)
                worst = (float(reach.max()), (round(x, 2), round(float(y0 + column * LAYER_PIXEL), 2), round(float(z0 + row * LAYER_PIXEL), 2)))
        previous = mask
    bed = [face.area for face in part.faces() if face.bounding_box().max.X - h.X_MIN < 1e-6]
    return {"layers": layers, "bed": bed, "islands": islands, "reach": worst[0], "reach_at": worst[1]}


def opening(part, x, centre_y, z):
    ys = [point.Y for point, _ in part.find_intersection_points(Axis((x, -1, z), (0, 1, 0)))]
    return min(y for y in ys if y > centre_y) - max(y for y in ys if y < centre_y)


def check(label, ok, evidence):
    print(f"{'PASS' if ok else 'FAIL'}  {label}: {evidence}")
    return bool(ok)


def run_checks(part, print_part, cards, key):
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

    hole = Axis((h.LUG_HANG_X, h.RING_HOLE_Y, h.RING_HOLE_Z), (1, 0, 0))
    radius = h.RING_HOLE_DIAMETER / 2
    lug_only = Compound(part.intersect(Pos(h.LUG_HANG_X, h.HEIGHT + 0.01, 0) * Box(30, 20, h.THICKNESS, align=(Align.CENTER, Align.MIN, Align.MIN))))
    along_x = Pos(*hole.position) * Cylinder(radius - 0.01, h.WIDTH).rotate(Axis.Y, 90)
    along_x_oversize = Pos(*hole.position) * Cylinder(radius + 0.05, 1.0).rotate(Axis.Y, 90)
    along_z = Pos(*hole.position) * Cylinder(radius - 0.01, h.THICKNESS)
    cheek_z = h.RING_HOLE_Z + radius + h.RING_HOLE_EDGE_CHAMFER + 0.2
    bore = {
        name: span(part, Axis((h.X_MIN - 1, y, cheek_z), (1, 0, 0)), "X")
        for name, y in (("floor", h.RING_HOLE_FLOOR_Y), ("centreline", h.RING_HOLE_Y), ("ceiling", h.RING_HOLE_CEILING_Y))
    }
    above = {
        name: span(part, Axis((x, h.RING_HOLE_Y, h.RING_HOLE_Z), (0, 1, 0)), "Y", h.RING_HOLE_Y)
        for name, x in (
            ("1 mm inside the -X rim", h.lug_left_x(h.RING_HOLE_CEILING_Y) + 1.0),
            ("mid bore", h.LUG_HANG_X), ("1 mm inside the +X rim", h.LUG_HANG_X + h.RING_BORE_LENGTH / 2 - 1.0),
        )
    }
    walls_z = sorted(point.Z for point, _ in part.find_intersection_points(Axis((h.LUG_HANG_X, h.RING_HOLE_Y, -1), (0, 0, 1))))
    side = min(walls_z[1] - walls_z[0], walls_z[3] - walls_z[2]) if len(walls_z) == 4 else 0.0
    results.append(check(
        "ring hole 4.0 mm along X, bore 6.0 mm long at floor, centreline and ceiling, material around it",
        abs(h.RING_HOLE_DIAMETER - 4.0) < 1e-9 and interference_volume(part, along_x) <= 1e-6 and interference_volume(part, along_x_oversize) > 1e-3
        and interference_volume(part, along_z) > 1.0 and all(abs(v - h.RING_BORE_LENGTH) < 0.01 for v in bore.values())
        and side >= MIN_RING_SIDE_MATERIAL
        and min(above["mid bore"], above["1 mm inside the +X rim"]) >= MIN_RING_MATERIAL_LOAD_PATH - 0.02,
        f"{2 * radius - 0.02:.2f} mm probe passes along X (in the holder plane), {2 * radius + 0.1:.2f} mm probe does not, the probe along Z is blocked; "
        f"lug length along the bore axis {{{', '.join(f'{k}: {v:.2f}' for k, v in bore.items())}}} mm, rims chamfered {h.RING_HOLE_EDGE_CHAMFER} mm; "
        f"{side:.2f} mm front and back (limit {MIN_RING_SIDE_MATERIAL}); material above the hole {{{', '.join(f'{k}: {v:.2f}' for k, v in above.items())}}} mm "
        f"(limit {MIN_RING_MATERIAL_LOAD_PATH} from mid bore towards +X; the -X start of the rim is checked separately)",
    ))

    fits = {}
    for wire in RING_WIRES:
        for diameter in RING_DIAMETERS:
            seated = ring(wire, diameter)
            if hits([lug_only], seated):
                fits[(wire, diameter)] = None
                continue
            play = {name: travel([lug_only], seated, DIRECTIONS[name]) for name in ("+Y", "-Y", "+Z", "-Z")}
            fits[(wire, diameter)] = (play["+Y"] + play["-Y"], play["+Z"] + play["-Z"])
    results.append(check(
        "assumed double-turn split ring passes the bore lying in the holder plane",
        all(fits[(RING_WIRE_REQUIRED, diameter)] is not None for diameter in RING_DIAMETERS),
        "; ".join(
            f"wire {wire} x {diameter:.0f} mm OD: " + ("does not fit" if fit is None else f"fits, play {fit[0]:.2f} mm floor to ceiling, {fit[1]:.2f} mm front to back")
            for (wire, diameter), fit in fits.items()
        ) + f". Ring = two round wires side by side; sizes are assumptions, pass criterion is the {RING_WIRE_REQUIRED} mm wire",
    ))

    top = Compound(part.intersect(Pos(0, h.HEIGHT - 30, -20) * Box(80, 60, 40 + h.THICKNESS, align=(Align.CENTER, Align.MIN, Align.MIN))))
    hanging = ring(RING_WIRE_REQUIRED, RING_DIAMETERS[0])
    swing = {}
    for sign in (1, -1):
        swing[sign] = 0
        for angle in RING_SWING_ANGLES:
            if not swings(top, hanging, hole, sign * angle):
                break
            swing[sign] = angle
    masses = [(part.volume * HOLDER_DENSITY, part.center(CenterOf.MASS))]
    masses += [(card.volume * CARD_DENSITY, card.center(CenterOf.MASS)) for card in cards]
    masses.append((KEY_MASS_G, key.center(CenterOf.MASS)))
    total = sum(mass for mass, _ in masses)
    com_x = sum(mass * centre.X for mass, centre in masses) / total
    com_y = sum(mass * centre.Y for mass, centre in masses) / total
    tilt = degrees(atan2(h.LUG_HANG_X - com_x, h.RING_HOLE_CEILING_Y - com_y))
    results.append(check(
        "ring swings freely about the bore and the loaded holder hangs straight",
        min(swing.values()) >= RING_SWING_MIN_DEG and abs(tilt) <= MAX_HANG_TILT_DEG,
        f"{RING_WIRE_REQUIRED} x {RING_DIAMETERS[0]:.0f} mm ring rotated about the bore axis in {RING_SWING_ANGLES[0]} deg steps, free to slide up to {max(RING_SLIDES)} mm along the bore and {max(RING_SHIFTS)} mm across it, finds an interference-free pose up to {swing[1]} deg towards the front and {swing[-1]} deg towards the back (limit {RING_SWING_MIN_DEG}); "
        f"loaded mass {total:.1f} g with centre at x {com_x:.2f}, bore mid at x {h.LUG_HANG_X:.2f}: hang tilt {tilt:.2f} deg (limit {MAX_HANG_TILT_DEG})",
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
        "lug height/bore length": h.LUG_HEIGHT / h.RING_BORE_LENGTH,
    }
    results.append(check(
        "no feature relies on holder flex",
        max(slenderness.values()) <= MAX_PROTRUSION_SLENDERNESS and lip_deflection <= MAX_HOLDER_DEFLECTION_MM and worst <= 1e-6,
        f"by construction the model has no slots, arms, hooks or latches: every protrusion is a stub on a solid wall, slenderness { {k: round(v, 2) for k, v in slenderness.items()} } (limit {MAX_PROTRUSION_SLENDERNESS}); "
        f"all items seat with zero interference, so nothing is preloaded; the largest card bow force ({worst_force:.1f} N) deflects a lip by {lip_deflection * 1000:.1f} um against a card bow of {h.STORED_BUMP_HEIGHT} mm",
    ))

    ceiling_x0 = h.lug_left_x(h.RING_HOLE_CEILING_Y)
    rim = {}
    for step in range(1, round((h.LUG_NOSE_X - ceiling_x0) / 0.1)):
        x = ceiling_x0 + step * 0.1 + 0.003
        ys = sorted(p.Y for p, _ in lug_only.find_intersection_points(Axis((x, h.RING_HOLE_Y, h.RING_HOLE_Z), (0, 1, 0))) if p.Y > h.RING_HOLE_Y)
        pairs = [(a, b) for a, b in zip(ys, ys[1:]) if b - a > 1e-6 and solid_fraction(part, x - 0.001, x + 0.001, a, b, h.RING_HOLE_Z - 0.001, h.RING_HOLE_Z + 0.001) > 0.5]
        if pairs:
            rim[round(x - ceiling_x0, 1)] = (pairs[0][0] - h.RING_HOLE_CEILING_Y, pairs[0][1] - pairs[0][0])
    on_ceiling = {x: t for x, (lift, t) in rim.items() if abs(lift) < 1e-3}
    lifted = {x: t for x, (lift, t) in rim.items() if lift >= 1e-3 and x < h.RING_RIM_START}
    ring_slope = max(degrees(asin((h.RING_BORE_LENGTH - h.RING_RIM_START) / diameter)) for diameter in RING_DIAMETERS)
    land = max(on_ceiling) - min(on_ceiling) + 0.1
    results.append(check(
        "ring bears only on a rim that starts thick: no feather edge at the bore ceiling",
        min(on_ceiling.values()) >= h.RING_RIM_START - 0.01 and min(on_ceiling) >= h.RING_RIM_START - 0.05
        and ring_slope < h.PRINT_OVERHANG_ANGLE_DEG and land >= h.RING_BORE_LENGTH - h.RING_RIM_START - h.RING_HOLE_EDGE_CHAMFER - 0.2,
        f"sampled every 0.1 mm along the bore at mid thickness: the 4 mm ceiling carries the ring from {min(on_ceiling):.1f} mm behind the -X face for {land:.1f} mm, "
        f"material above it min {min(on_ceiling.values()):.2f} mm (design start {h.RING_RIM_START}, full {h.RING_HOLE_MATERIAL_ABOVE}); "
        f"before this fix the rim met the ceiling at 0 mm and reached {h.RING_RIM_START} mm only {h.RING_RIM_START:.1f} mm in. Ahead of the start the rim is relieved clear of the ring under a 45 deg gable roof "
        f"({len(lifted)} samples, rim {min(lifted.values()):.2f}-{max(lifted.values()):.2f} mm thick, lifted {min(rim[x][0] for x in lifted):.2f}-{max(rim[x][0] for x in lifted):.2f} mm off the ceiling), "
        f"so the rim grows {2 * LAYER_HEIGHT:.1f} mm per layer instead of {LAYER_HEIGHT:.1f}; a {min(RING_DIAMETERS):.0f} mm ring leaves the ceiling at no more than {ring_slope:.1f} deg, "
        f"below the {h.PRINT_OVERHANG_ANGLE_DEG:.0f} deg roof, so it bears on the thick start and not on the thin rim",
    ))

    stops = {}
    for name, wall, direction, z0, z1, anchors in (
        ("display low", h.DISPLAY_Y0, 1, h.DISPLAY_Z0, h.DISPLAY_Z1, (h.DISPLAY_Z0 - 0.3, h.DISPLAY_Z1 + 0.3)),
        ("display high", h.DISPLAY_Y1, -1, h.DISPLAY_Z0, h.DISPLAY_Z1, (h.DISPLAY_Z0 - 0.3, h.DISPLAY_Z1 + 0.3)),
        ("stored low", h.STORED_Y0, 1, h.STORED_Z0, h.STORED_Z1, (h.STORED_Z0 - 0.3, h.STORED_Z1 + 0.3)),
        ("stored high", h.STORED_Y1, -1, h.STORED_Z0, h.STORED_Z1, (h.STORED_Z0 - 0.3, h.STORED_Z1 + 0.3)),
    ):
        inner = wall + direction * (h.LIP_OVERHANG + h.LIP_CORNER_GUSSET)
        knee = wall + direction * h.END_STOP_GUSSET
        flat = sorted((knee + direction * 0.02, inner - direction * 0.02))
        corner = sorted((wall, knee))
        stops[name] = {
            "flat mm2": sum(f.area for f in part.faces() if f.geom_type == GeomType.PLANE and abs(f.center().X - h.STOP_X) < 1e-6 and abs(f.normal_at().X) > 0.99
                            and z0 - 1e-6 <= f.center().Z <= z1 + 1e-6 and min(wall, inner) <= f.center().Y <= max(wall, inner)),
            "before mm2": (h.LIP_OVERHANG + h.LIP_CORNER_GUSSET) * (z1 - z0),
            "span": z1 - z0,
            "stop face clear": solid_fraction(part, h.STOP_X - 0.05, h.STOP_X - 0.001, *flat, z0 + 0.01, z1 - 0.01),
            "stop solid": solid_fraction(part, h.STOP_X + 0.001, h.X_MAX - 0.001, *flat, z0 + 0.01, z1 - 0.01),
            "anchors below": min(solid_fraction(part, h.STOP_X - 0.25, h.STOP_X - 0.05, *sorted((knee, inner - direction * 0.3)), z - 0.05, z + 0.05) for z in anchors),
            "gusset": interference_volume(part, h.box(h.STOP_X - h.END_STOP_GUSSET, h.STOP_X, *corner, z0, z1)) / (h.END_STOP_GUSSET**2 / 2 * (z1 - z0)),
        }
    card_gap = min(displayed.distance_to(Compound(part.intersect(h.box(h.STOP_X - h.END_STOP_GUSSET - 0.01, h.STOP_X - 0.001, y0, y1, h.DISPLAY_Z0, h.DISPLAY_Z1))))
                   for y0, y1 in ((h.DISPLAY_Y0 + 0.001, h.DISPLAY_Y0 + h.END_STOP_GUSSET), (h.DISPLAY_Y1 - h.END_STOP_GUSSET, h.DISPLAY_Y1 - 0.001)))
    results.append(check(
        "end-stop undersides: 45 deg corner gusset plus a short bridge anchored on both sides, flat stop faces unchanged",
        all(abs(v["gusset"] - 1) < 1e-3 and v["stop face clear"] < 1e-6 and abs(v["stop solid"] - 1) < 1e-6 and abs(v["anchors below"] - 1) < 1e-6
            and abs(v["flat mm2"] - (h.LIP_OVERHANG + h.LIP_CORNER_GUSSET - h.END_STOP_GUSSET) * v["span"]) < 1e-3 for v in stops.values())
        and card_gap >= h.CARD_CLEARANCE_EDGE - 0.05,
        "; ".join(f"{k}: flat underside {v['before mm2']:.2f} -> {v['flat mm2']:.2f} mm2, every bridge line {v['span']:.2f} mm long between lip and divider, both present in the layer below" for k, v in stops.items())
        + f"; the first {h.END_STOP_GUSSET} mm from each side wall now grows at 45 deg from that wall inside the card's {h.CARD_CORNER_RADIUS} mm corner radius (nearest card surface {card_gap:.2f} mm away); "
        f"the stop face at x {h.STOP_X:.2f} is empty in front and solid behind from the gusset to the stop's inner edge",
    ))

    tie = h.bed_tie()
    beds = {name: [f.area for f in section(shape, section_by=Plane.YZ.offset(h.X_MIN + LAYER_HEIGHT / 2)).faces()] for name, shape in (("functional", part), ("print", print_part))}
    restored = print_part.volume - (tie.volume - interference_volume(part, tie)) - part.volume
    extra = part.volume - interference_volume(print_part, part)
    necks = [f.area for f in section(Compound(print_part.intersect(tie)), section_by=Plane.XZ.offset(-(h.SCALLOP_Y + sign * (h.THUMB_NOTCH_DEPTH - h.BED_TIE_THICKNESS / 2)))).faces() for sign in (-1, 1)]
    print_support = layer_support(print_part)
    box_a, box_b = part.bounding_box(), print_part.bounding_box()
    results.append(check(
        "print variant joins the bed contact with a removable tie; removing it gives the functional part",
        len(beds["functional"]) == 2 and len(beds["print"]) == 1 and abs(restored) < 1e-3 and abs(extra) < 1e-3 and not print_support["islands"]
        and max(necks) <= 1.5 and (box_a.min - box_b.min).length < 1e-6 and (box_a.max - box_b.max).length < 1e-6,
        f"first-layer patches functional {[round(a) for a in beds['functional']]} mm2, print {[round(a) for a in beds['print']]} mm2; the tie is a {h.BED_TIE_THICKNESS} mm bed-side pad across the thumb notch, "
        f"inside the part envelope, touching nothing but the two notch flanks: {len(necks)} necks of {[round(a, 2) for a in necks]} mm2 (divider thickness {h.DIVIDER:.2f} mm); "
        f"cut both necks flush with the notch flanks and lift the pad out. Print minus tie differs from the functional part by {restored:.4f} mm3; {len(print_support['islands'])} mid-air regions",
    ))

    support = layer_support(part)
    mouths = {
        name: opening(part, h.X_MIN + 0.01, centre, z)
        for name, centre, z in (
            ("display", (h.DISPLAY_Y0 + h.DISPLAY_Y1) / 2, (h.DISPLAY_Z1 + h.THICKNESS) / 2),
            ("stored", (h.STORED_Y0 + h.STORED_Y1) / 2, h.STORED_Z0 / 2),
        )
    }
    relief = min(mouths.values()) - h.POCKET_HEIGHT
    results.append(check(
        "printable standing on the open-side edge (+X build) without supports",
        not support["islands"] and support["reach"] <= MAX_UNSUPPORTED_REACH and relief >= 2 * h.MOUTH_RELIEF - 0.05,
        f"{support['layers']} slices at {LAYER_HEIGHT} mm, rasterised at {LAYER_PIXEL} mm: {len(support['islands'])} regions start in mid-air {support['islands'][:5]}; "
        f"largest distance from any new material to the layer below {support['reach']:.2f} mm at (x, y, z) {support['reach_at']} "
        f"(limit {MAX_UNSUPPORTED_REACH}, i.e. a 45 deg overhang reads about {LAYER_HEIGHT + LAYER_PIXEL:.2f} and a flat bridge half its span); "
        f"card mouth at the bed {{{', '.join(f'{k}: {v:.2f}' for k, v in mouths.items())}}} mm wide for the {h.CARD_HEIGHT} mm card edge, against {h.POCKET_HEIGHT:.2f} mm in the pocket; "
        f"bed contact {sum(support['bed']):.0f} mm2 in {len(support['bed'])} patches {[round(a) for a in support['bed']]}",
    ))

    print(f"RESULT {sum(results)}/{len(results)} checks passed")
    assert all(results)


if __name__ == "__main__":
    run_checks(h.build_holder(), h.build_print_holder(), h.seated_cards(), h.seated_key())
