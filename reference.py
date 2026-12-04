from enum import Enum

from build123d import Align, Box, Cylinder, Part, RectangleRounded, extrude


ID1_WIDTH_X_MM = 85.60
ID1_LENGTH_Y_MM = 53.98
ID1_THICKNESS_Z_MM = 0.76
ID1_CORNER_RADIUS_MM = 3.18

YUBIKEY_OVERALL_WIDTH_X_MM = 18.0
YUBIKEY_OVERALL_LENGTH_Y_MM = 45.0
YUBIKEY_OVERALL_THICKNESS_Z_MM = 3.3
YUBIKEY_IMAGE_DIMENSION_UNCERTAINTY_ESTIMATE_MM = 0.5
YUBIKEY_BODY_WIDTH_X_ESTIMATE_MM = 18.0
YUBIKEY_BODY_LENGTH_Y_ESTIMATE_MM = 33.4
YUBIKEY_BODY_THICKNESS_Z_ESTIMATE_MM = 3.3
YUBIKEY_BODY_CORNER_RADIUS_ESTIMATE_MM = 1.0
YUBIKEY_USB_WIDTH_X_ESTIMATE_MM = 11.8
YUBIKEY_USB_LENGTH_Y_ESTIMATE_MM = 11.6
YUBIKEY_USB_THICKNESS_Z_ESTIMATE_MM = 2.2
YUBIKEY_USB_STEP_ESTIMATE_MM = 1.1
YUBIKEY_KEYRING_HOLE_DIAMETER_ESTIMATE_MM = 4.0
YUBIKEY_KEYRING_HOLE_FROM_FREE_END_ESTIMATE_MM = 5.2
YUBIKEY_TOUCH_DISC_DIAMETER_ESTIMATE_MM = 9.4
YUBIKEY_TOUCH_DISC_FROM_FREE_END_ESTIMATE_MM = 18.8
YUBIKEY_FREE_END_Y_MM = -YUBIKEY_OVERALL_LENGTH_Y_MM / 2
YUBIKEY_TONGUE_END_Y_MM = YUBIKEY_OVERALL_LENGTH_Y_MM / 2
YUBIKEY_KEYRING_HOLE_CENTER_X_MM = 0.0
YUBIKEY_KEYRING_HOLE_CENTER_Y_ESTIMATE_MM = YUBIKEY_FREE_END_Y_MM + YUBIKEY_KEYRING_HOLE_FROM_FREE_END_ESTIMATE_MM
YUBIKEY_TOUCH_DISC_CENTER_X_MM = 0.0
YUBIKEY_TOUCH_DISC_CENTER_Y_ESTIMATE_MM = YUBIKEY_FREE_END_Y_MM + YUBIKEY_TOUCH_DISC_FROM_FREE_END_ESTIMATE_MM
YUBIKEY_TOUCH_DISC_FRONT_Z_MM = YUBIKEY_OVERALL_THICKNESS_Z_MM


class FlushFace(Enum):
    FRONT_Z_MAX = "front_z_max"
    BACK_Z_ZERO = "back_z_zero"


def id1_card_centered_xy_bottom_z0(
    *,
    width_x_mm: float = ID1_WIDTH_X_MM,
    length_y_mm: float = ID1_LENGTH_Y_MM,
    thickness_z_mm: float = ID1_THICKNESS_Z_MM,
    corner_radius_mm: float = ID1_CORNER_RADIUS_MM,
) -> Part:
    if min(width_x_mm, length_y_mm, thickness_z_mm, corner_radius_mm) <= 0:
        raise ValueError("Card dimensions must be positive")
    return extrude(RectangleRounded(width_x_mm, length_y_mm, corner_radius_mm), amount=thickness_z_mm)


def yubikey_centered_xy_bottom_z0(
    *,
    flush_face: FlushFace = FlushFace.BACK_Z_ZERO,
    body_width_x_mm: float = YUBIKEY_BODY_WIDTH_X_ESTIMATE_MM,
    body_length_y_mm: float = YUBIKEY_BODY_LENGTH_Y_ESTIMATE_MM,
    body_thickness_z_mm: float = YUBIKEY_BODY_THICKNESS_Z_ESTIMATE_MM,
    body_corner_radius_mm: float = YUBIKEY_BODY_CORNER_RADIUS_ESTIMATE_MM,
    usb_width_x_mm: float = YUBIKEY_USB_WIDTH_X_ESTIMATE_MM,
    usb_length_y_mm: float = YUBIKEY_USB_LENGTH_Y_ESTIMATE_MM,
    usb_thickness_z_mm: float = YUBIKEY_USB_THICKNESS_Z_ESTIMATE_MM,
    keyring_hole_diameter_mm: float = YUBIKEY_KEYRING_HOLE_DIAMETER_ESTIMATE_MM,
    keyring_hole_from_free_end_mm: float = YUBIKEY_KEYRING_HOLE_FROM_FREE_END_ESTIMATE_MM,
) -> Part:
    if not isinstance(flush_face, FlushFace):
        raise ValueError("flush_face must be a FlushFace enum value")
    if min(body_width_x_mm, body_length_y_mm, body_thickness_z_mm, body_corner_radius_mm, usb_width_x_mm, usb_length_y_mm, usb_thickness_z_mm, keyring_hole_diameter_mm, keyring_hole_from_free_end_mm) <= 0:
        raise ValueError("YubiKey dimensions must be positive")
    if usb_thickness_z_mm > body_thickness_z_mm or usb_width_x_mm > body_width_x_mm - 2 * body_corner_radius_mm:
        raise ValueError("USB tongue must fit the straight portion of the body's end")
    overall_length = body_length_y_mm + usb_length_y_mm
    free_end_y = -overall_length / 2
    body_center_y = free_end_y + body_length_y_mm / 2
    tongue_center_y = free_end_y + body_length_y_mm + usb_length_y_mm / 2
    tongue_bottom_z = body_thickness_z_mm - usb_thickness_z_mm if flush_face == FlushFace.FRONT_Z_MAX else 0
    body = extrude(RectangleRounded(body_width_x_mm, body_length_y_mm, body_corner_radius_mm), amount=body_thickness_z_mm).translate((0, body_center_y, 0))
    tongue = Box(usb_width_x_mm, usb_length_y_mm, usb_thickness_z_mm, align=(Align.CENTER, Align.CENTER, Align.MIN)).translate((0, tongue_center_y, tongue_bottom_z))
    hole = Cylinder(keyring_hole_diameter_mm / 2, body_thickness_z_mm, align=(Align.CENTER, Align.CENTER, Align.MIN)).translate((0, free_end_y + keyring_hole_from_free_end_mm, 0))
    return body + tongue - hole
