from math import radians, tan

from build123d import Align, Axis, Box, Cylinder, GeomType, Part, Plane, Polygon, Pos, chamfer, extrude

import reference as ref

CARD_WIDTH = ref.ID1_LENGTH_Y_MM
CARD_HEIGHT = ref.ID1_WIDTH_X_MM
CARD_THICKNESS = ref.ID1_THICKNESS_Z_MM
CARD_CORNER_RADIUS = ref.ID1_CORNER_RADIUS_MM
STORED_CARD_COUNT = 2
CARD_CLEARANCE_SLIDE_END = 0.3
CARD_CLEARANCE_EDGE = 0.3
CARD_CLEARANCE_Z = 0.4
CARD_ELASTIC_MODULUS_MPA = 3000.0
CARD_YIELD_STRAIN = 0.015

KEY_WIDTH = ref.YUBIKEY_OVERALL_WIDTH_X_MM
KEY_LENGTH = ref.YUBIKEY_OVERALL_LENGTH_Y_MM
KEY_THICKNESS = ref.YUBIKEY_OVERALL_THICKNESS_Z_MM
KEY_CLEARANCE_SIDE = 0.25
KEY_CLEARANCE_END = 0.3
KEY_CLEARANCE_Z = 0.35
KEY_PUSH_HOLE_DIAMETER = 10.0
KEY_PUSH_HOLE_FROM_FREE_END = 14.0
KEY_PUSH_HOLE_FROM_UPPER_EDGE = 6.5

BACK_SKIN = 1.0
LIP_THICKNESS = 1.2
LIP_OVERHANG = 1.5
LIP_CORNER_GUSSET = 3.0
END_STOP_WALL = 1.6
END_STOP_GUSSET = 2.0
BOTTOM_WALL = 1.6
FOOTER_DIVIDER_WALL = 1.2
TOP_WALL = 2.4
MOUTH_RELIEF = 0.6

DISPLAY_BUMP_HEIGHT = 0.9
DISPLAY_FREE_LENGTH = 22.0
STORED_BUMP_HEIGHT = 1.6
STORED_FREE_LENGTH = 25.0
MOUTH_SILL = 2.8
BUMP_LAND = 0.4
BUMP_ENTRY_START = 0.2
BUMP_EXIT_ANGLE_DEG = 60.0
BUMP_SPAN = 16.0
BUMP_FROM_POCKET_END = 5.0
THUMB_NOTCH_DEPTH = 12.0

RING_HOLE_DIAMETER = 4.0
RING_BORE_LENGTH = 6.0
RING_HOLE_MATERIAL_ABOVE = 3.0
RING_HOLE_ABOVE_BODY = 1.5
RING_HOLE_EDGE_CHAMFER = 0.5
LUG_LEAN_ABOVE_HOLE = 1.0
LUG_HANG_X = -0.4
RING_RIM_START = 2.0
PRINT_OVERHANG_ANGLE_DEG = 45.0

EDGE_CHAMFER = 2.0
BED_EDGE_CHAMFER = 0.5
BED_TIE_THICKNESS = 0.8
BED_TIE_INSET = 1.0

STORED_Z0 = LIP_THICKNESS
STORED_Z1 = STORED_Z0 + STORED_CARD_COUNT * CARD_THICKNESS + CARD_CLEARANCE_Z
KEY_Z0 = BACK_SKIN
DISPLAY_Z0 = KEY_Z0 + KEY_THICKNESS + KEY_CLEARANCE_Z
DISPLAY_Z1 = DISPLAY_Z0 + CARD_THICKNESS + CARD_CLEARANCE_Z
THICKNESS = DISPLAY_Z1 + LIP_THICKNESS
DIVIDER = DISPLAY_Z0 - STORED_Z1

POCKET_HALF = CARD_WIDTH / 2 + CARD_CLEARANCE_SLIDE_END
MOUTH_X = -POCKET_HALF
STOP_X = POCKET_HALF
X_MIN = MOUTH_X - MOUTH_SILL
X_MAX = STOP_X + END_STOP_WALL
WIDTH = X_MAX - X_MIN
X_CENTRE = (X_MIN + X_MAX) / 2
POCKET_HEIGHT = CARD_HEIGHT + 2 * CARD_CLEARANCE_EDGE

KEY_POCKET_Y0 = BOTTOM_WALL
KEY_POCKET_Y1 = KEY_POCKET_Y0 + KEY_WIDTH + 2 * KEY_CLEARANCE_SIDE
KEY_POCKET_HALF = KEY_LENGTH / 2 + KEY_CLEARANCE_END
DISPLAY_Y0 = BOTTOM_WALL
DISPLAY_Y1 = DISPLAY_Y0 + POCKET_HEIGHT
STORED_Y0 = KEY_POCKET_Y1 + FOOTER_DIVIDER_WALL
STORED_Y1 = STORED_Y0 + POCKET_HEIGHT
HEIGHT = STORED_Y1 + TOP_WALL
SCALLOP_Y = (STORED_Y0 + DISPLAY_Y1) / 2
KEY_PUSH_X = -KEY_POCKET_HALF + KEY_CLEARANCE_END + KEY_PUSH_HOLE_FROM_FREE_END
KEY_PUSH_Y = KEY_POCKET_Y1 - KEY_CLEARANCE_SIDE - KEY_PUSH_HOLE_FROM_UPPER_EDGE

LUG_HEIGHT = RING_HOLE_ABOVE_BODY + RING_HOLE_DIAMETER + RING_HOLE_MATERIAL_ABOVE
LUG_LEAN = tan(radians(PRINT_OVERHANG_ANGLE_DEG))
RING_HOLE_Y = HEIGHT + RING_HOLE_ABOVE_BODY + RING_HOLE_DIAMETER / 2
RING_HOLE_Z = THICKNESS / 2
RING_HOLE_FLOOR_Y = RING_HOLE_Y - RING_HOLE_DIAMETER / 2
RING_HOLE_CEILING_Y = RING_HOLE_Y + RING_HOLE_DIAMETER / 2
LUG_X0 = LUG_HANG_X - RING_BORE_LENGTH / 2 - (RING_HOLE_CEILING_Y - HEIGHT) * LUG_LEAN
LUG_NOSE_X = LUG_X0 + RING_BORE_LENGTH + (RING_HOLE_CEILING_Y + LUG_LEAN_ABOVE_HOLE - HEIGHT) * LUG_LEAN
LUG_TOP_WIDTH = LUG_NOSE_X - LUG_X0 - LUG_HEIGHT * LUG_LEAN
RING_RIM_START_X = LUG_X0 + (RING_HOLE_CEILING_Y - HEIGHT) * LUG_LEAN + RING_RIM_START
RING_HOLE_SIDE_MATERIAL = (THICKNESS - RING_HOLE_DIAMETER) / 2

BUMP_EXIT_RUN_PER_HEIGHT = 1 / tan(radians(BUMP_EXIT_ANGLE_DEG))
DISPLAY_BUMP_OVERLAP_MIN = DISPLAY_BUMP_HEIGHT - CARD_CLEARANCE_Z
STORED_BUMP_OVERLAP_MIN = STORED_BUMP_HEIGHT - (STORED_Z1 - STORED_Z0 - CARD_THICKNESS)


def box(x0, x1, y0, y1, z0, z1):
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=(Align.MIN,) * 3)


def prism(points, z0, z1):
    return Pos(0, 0, z0) * extrude(Polygon(*points, align=None), amount=z1 - z0, dir=(0, 0, 1))


def lip(wall_y, direction, free_length, z0, z1):
    start = MOUTH_X + free_length
    tip = wall_y + direction * LIP_OVERHANG
    corner = wall_y + direction * (LIP_OVERHANG + LIP_CORNER_GUSSET)
    points = [
        (start, wall_y),
        (start + LIP_OVERHANG, tip),
        (STOP_X - LIP_CORNER_GUSSET, tip),
        (STOP_X, corner),
        (X_MAX, corner),
        (X_MAX, wall_y),
    ]
    return prism(points, z0, z1)


def end_stop(wall_y, direction, z0, z1):
    corner = wall_y + direction * (LIP_OVERHANG + LIP_CORNER_GUSSET)
    gusset = prism([(STOP_X, wall_y), (STOP_X - END_STOP_GUSSET, wall_y), (STOP_X, wall_y + direction * END_STOP_GUSSET)], z0, z1)
    return box(STOP_X, X_MAX, min(wall_y, corner), max(wall_y, corner), z0, z1) + gusset


def xz_prism(points, y0, y1):
    return extrude(Polygon(*points, align=None), amount=y1 - y0, dir=(0, 0, 1)).rotate(Axis.X, 90).translate((0, y1, 0))


def bump(base_z, direction, height, y0, y1):
    top = base_z + direction * height
    crest_x = MOUTH_X - height * BUMP_EXIT_RUN_PER_HEIGHT
    points = [
        (X_MIN, base_z),
        (X_MIN, base_z + direction * BUMP_ENTRY_START),
        (crest_x - BUMP_LAND, top),
        (crest_x, top),
        (MOUTH_X, base_z),
    ]
    return xz_prism(points, y0, y1)


def key_pocket():
    ramp = (DISPLAY_Z0 - KEY_Z0) * tan(radians(PRINT_OVERHANG_ANGLE_DEG))
    pocket = box(-KEY_POCKET_HALF, KEY_POCKET_HALF, KEY_POCKET_Y0, KEY_POCKET_Y1, KEY_Z0, DISPLAY_Z0)
    points = [(KEY_POCKET_HALF, KEY_Z0), (KEY_POCKET_HALF + ramp, DISPLAY_Z0), (KEY_POCKET_HALF, DISPLAY_Z0)]
    return pocket + xz_prism(points, KEY_POCKET_Y0, KEY_POCKET_Y1)


def key_push_hole():
    r = KEY_PUSH_HOLE_DIAMETER / 2
    reach = r / 2**0.5
    roof = prism([(KEY_PUSH_X, KEY_PUSH_Y - r), (KEY_PUSH_X + reach, KEY_PUSH_Y - reach), (KEY_PUSH_X + 2 * reach, KEY_PUSH_Y), (KEY_PUSH_X + reach, KEY_PUSH_Y + reach), (KEY_PUSH_X, KEY_PUSH_Y + r)], 0, KEY_Z0)
    return Pos(KEY_PUSH_X, KEY_PUSH_Y, 0) * Cylinder(r, KEY_Z0, align=(Align.CENTER, Align.CENTER, Align.MIN)) + roof


def mouth_relief(wall_y, direction, z0, z1):
    r = MOUTH_RELIEF
    return prism([(X_MIN - 1, wall_y), (X_MIN - 1, wall_y - direction * (r + 1)), (X_MIN + r, wall_y)], z0, z1)


def mouth_reliefs():
    cuts = mouth_relief(DISPLAY_Y0, 1, DISPLAY_Z0, THICKNESS) + mouth_relief(DISPLAY_Y1, -1, DISPLAY_Z0, THICKNESS)
    return cuts + mouth_relief(STORED_Y0, 1, 0, STORED_Z1) + mouth_relief(STORED_Y1, -1, 0, STORED_Z1)


def bumps(base_z, direction, height, pocket_y0, pocket_y1):
    low = pocket_y0 + BUMP_FROM_POCKET_END
    high = pocket_y1 - BUMP_FROM_POCKET_END
    return bump(base_z, direction, height, low, low + BUMP_SPAN) + bump(base_z, direction, height, high - BUMP_SPAN, high)


def lug():
    points = [
        (LUG_X0, HEIGHT),
        (LUG_X0 + LUG_HEIGHT * LUG_LEAN, HEIGHT + LUG_HEIGHT),
        (LUG_NOSE_X, HEIGHT + LUG_HEIGHT),
        (LUG_NOSE_X, RING_HOLE_CEILING_Y + LUG_LEAN_ABOVE_HOLE),
        (LUG_X0 + RING_BORE_LENGTH, HEIGHT),
    ]
    return prism(points, 0, THICKNESS)


def lug_left_x(y):
    return LUG_X0 + (y - HEIGHT) * LUG_LEAN


def ring_hole():
    hole = Cylinder(RING_HOLE_DIAMETER / 2, WIDTH).rotate(Axis.Y, 90)
    return hole.translate((X_CENTRE, RING_HOLE_Y, RING_HOLE_Z))


def with_ring_hole(body):
    body -= ring_hole()
    bore = [
        face for face in body.faces()
        if face.geom_type == GeomType.CYLINDER and abs(face.radius - RING_HOLE_DIAMETER / 2) < 1e-6
    ]
    rims = [edge for face in bore for edge in face.edges() if edge.geom_type != GeomType.LINE]
    assert rims
    return chamfer(rims, RING_HOLE_EDGE_CHAMFER)


def ring_rim_relief():
    r = RING_HOLE_DIAMETER / 2
    reach = 2 * RING_RIM_START
    gable = Plane.YZ.offset(RING_RIM_START_X) * Polygon((RING_HOLE_Y, RING_HOLE_Z - r), (RING_HOLE_Y + r, RING_HOLE_Z), (RING_HOLE_Y, RING_HOLE_Z + r), align=None)
    sweep = extrude(gable, amount=reach * 2**0.5, dir=(-1, 1, 0))
    web = [(RING_RIM_START_X, RING_HOLE_Y), (RING_RIM_START_X - reach, RING_HOLE_Y + reach), (RING_RIM_START_X - reach, RING_HOLE_Y)]
    return sweep + prism(web, RING_HOLE_Z - r, RING_HOLE_Z + r)


def bed_tie():
    d = THUMB_NOTCH_DEPTH
    x1 = X_MIN + BED_TIE_THICKNESS
    pad = box(X_MIN, x1, SCALLOP_Y - d + BED_TIE_INSET, SCALLOP_Y + d - BED_TIE_INSET, 0, THICKNESS)
    return pad + box(X_MIN, x1, SCALLOP_Y - d, SCALLOP_Y + d, STORED_Z1, DISPLAY_Z0)


def thumb_notch():
    d = THUMB_NOTCH_DEPTH
    return prism([(X_MIN, SCALLOP_Y - d), (X_MIN + d, SCALLOP_Y), (X_MIN, SCALLOP_Y + d)], STORED_Z1, DISPLAY_Z0)


def corner_chamfers():
    cuts = []
    for x, sx, size in ((X_MIN, -1, BED_EDGE_CHAMFER), (X_MAX, 1, EDGE_CHAMFER)):
        for y, sy in ((0, 1), (HEIGHT, -1)):
            cuts.append(prism([(x, y), (x - sx * size, y), (x, y + sy * size)], 0, THICKNESS))
    return cuts[0] + cuts[1] + cuts[2] + cuts[3]


def build_holder() -> Part:
    body = box(X_MIN, X_MAX, 0, HEIGHT, STORED_Z1, DISPLAY_Z0)
    body += box(X_MIN, X_MAX, 0, STORED_Y0, 0, DISPLAY_Z0)
    body += box(X_MIN, X_MAX, 0, DISPLAY_Y0, DISPLAY_Z0, THICKNESS)
    body += box(X_MIN, X_MAX, DISPLAY_Y1, HEIGHT, DISPLAY_Z0, THICKNESS)
    body += box(X_MIN, X_MAX, STORED_Y1, HEIGHT, 0, STORED_Z1)
    body += lip(DISPLAY_Y0, 1, DISPLAY_FREE_LENGTH, DISPLAY_Z1, THICKNESS)
    body += lip(DISPLAY_Y1, -1, DISPLAY_FREE_LENGTH, DISPLAY_Z1, THICKNESS)
    body += lip(STORED_Y0, 1, STORED_FREE_LENGTH, 0, STORED_Z0)
    body += lip(STORED_Y1, -1, STORED_FREE_LENGTH, 0, STORED_Z0)
    body += end_stop(DISPLAY_Y0, 1, DISPLAY_Z0, THICKNESS) + end_stop(DISPLAY_Y1, -1, DISPLAY_Z0, THICKNESS)
    body += end_stop(STORED_Y0, 1, 0, STORED_Z1) + end_stop(STORED_Y1, -1, 0, STORED_Z1)
    body += bumps(DISPLAY_Z0, 1, DISPLAY_BUMP_HEIGHT, DISPLAY_Y0, DISPLAY_Y1)
    body += bumps(STORED_Z1, -1, STORED_BUMP_HEIGHT, STORED_Y0, STORED_Y1)
    body += lug()
    body -= corner_chamfers()
    body -= key_pocket()
    body -= mouth_reliefs()
    body -= key_push_hole()
    body -= thumb_notch()
    return with_ring_hole(body) - ring_rim_relief()


def build_print_holder() -> Part:
    return build_holder() + bed_tie()


def portrait_card() -> Part:
    return ref.id1_card_centered_xy_bottom_z0().rotate(Axis.Z, 90)


def displayed_card() -> Part:
    return portrait_card().translate((0, DISPLAY_Y0 + CARD_CLEARANCE_EDGE + CARD_HEIGHT / 2, DISPLAY_Z0))


def stored_cards() -> list[Part]:
    y = STORED_Y0 + CARD_CLEARANCE_EDGE + CARD_HEIGHT / 2
    return [
        portrait_card().translate((0, y, STORED_Z1 - (index + 1) * CARD_THICKNESS))
        for index in range(STORED_CARD_COUNT)
    ]


def seated_cards() -> list[Part]:
    return [*stored_cards(), displayed_card()]


def seated_key() -> Part:
    key = ref.yubikey_centered_xy_bottom_z0().rotate(Axis.Z, -90)
    return key.translate((0, (KEY_POCKET_Y0 + KEY_POCKET_Y1) / 2, KEY_Z0))
