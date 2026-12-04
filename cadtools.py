from collections.abc import Mapping, Sequence
from math import ceil, isfinite
from pathlib import Path
from xml.etree.ElementTree import Element, SubElement, ElementTree

from build123d import GeomType, Plane, Shape, Vector, export_step, export_stl, section
from PIL import Image, ImageColor, ImageDraw, ImageFont


PLA_DENSITY_G_CM3 = 1.24
STANDARD_CAMERAS = {
    "front": ((0, -1, 0), (0, 0, 1)),
    "back": ((0, 1, 0), (0, 0, 1)),
    "side": ((1, 0, 0), (0, 0, 1)),
    "top": ((0, 0, 1), (0, 1, 0)),
    "isometric": ((1, -1, 1), (0, 0, 1)),
}
DEFAULT_COLOURS = ("#243c66", "#008878", "#c25718", "#933a92", "#555555")


def export_part(
    part: Shape, output_dir: str | Path = "output", name: str = "part"
) -> dict[str, Path]:
    if not name or Path(name).name != name or name in (".", ".."):
        raise ValueError("name must be a single filename stem")
    directory = Path(output_dir)
    directory.mkdir(parents=True, exist_ok=True)
    paths = {"stl": directory / f"{name}.stl", "step": directory / f"{name}.step"}
    if not export_stl(part, paths["stl"], tolerance=0.01, angular_tolerance=0.1):
        raise RuntimeError("STL export failed")
    if not export_step(part, paths["step"]):
        raise RuntimeError("STEP export failed")
    return paths


def validity_report(part: Shape, density_g_cm3: float = PLA_DENSITY_G_CM3) -> dict:
    if not isfinite(density_g_cm3) or density_g_cm3 < 0:
        raise ValueError("density_g_cm3 must be finite and nonnegative")
    solids = part.solids()
    volume = sum(solid.volume for solid in solids)
    return {
        "is_valid": bool(part.is_valid),
        "solid_count": len(solids),
        "volume_mm3": volume,
        "bounding_box_size_mm": tuple(part.bounding_box().size),
        "density_g_cm3": density_g_cm3,
        "mass_g": volume * density_g_cm3 / 1000,
    }


def interference_volume(part: Shape, other: Shape) -> float:
    intersection = part.intersect(other)
    if intersection is None:
        return 0.0
    return sum(solid.volume for result in intersection for solid in result.solids())


def _scene(shapes: Shape | Mapping[str, Shape], colours: Mapping[str, str] | None):
    items = list(shapes.items()) if isinstance(shapes, Mapping) else [("part", shapes)]
    if not items:
        raise ValueError("At least one shape is required")
    return [(name, shape, (colours or {}).get(name, DEFAULT_COLOURS[index % len(DEFAULT_COLOURS)])) for index, (name, shape) in enumerate(items)]


def _edge_points(edge):
    count = 1 if edge.geom_type == GeomType.LINE else max(12, ceil(edge.length / 0.25))
    return [(point.X, point.Y) for point in (edge.position_at(index / count) for index in range(count + 1))]


def _project(items, view, hidden):
    if view not in STANDARD_CAMERAS:
        raise ValueError(f"Unknown view {view!r}; choose from {tuple(STANDARD_CAMERAS)}")
    boxes = [shape.bounding_box() for _, shape, _ in items]
    low = Vector(*(min(tuple(box.min)[axis] for box in boxes) for axis in range(3)))
    high = Vector(*(max(tuple(box.max)[axis] for box in boxes) for axis in range(3)))
    target = (low + high) * 0.5
    direction, up = STANDARD_CAMERAS[view]
    camera = target + Vector(direction).normalized() * max((high - low).length * 4, 1)
    lines = []
    for _, shape, colour in items:
        visible_edges, hidden_edges = shape.project_to_viewport(camera, viewport_up=up, look_at=target)
        if hidden:
            lines.extend((_edge_points(edge), colour, True) for edge in hidden_edges)
        lines.extend((_edge_points(edge), colour, False) for edge in visible_edges)
    return lines


def _write_projection(lines, png_path, title, legend, long_side, line_width, svg):
    if long_side < 320 or line_width < 1:
        raise ValueError("long_side must be at least 320; line_width must be positive")
    points = [point for polyline, _, _ in lines for point in polyline]
    if not points:
        raise ValueError("Projection or section contains no edges")
    xmin, ymin = (min(point[axis] for point in points) for axis in range(2))
    xmax, ymax = (max(point[axis] for point in points) for axis in range(2))
    span_x, span_y = max(xmax - xmin, 0.001), max(ymax - ymin, 0.001)
    margin = 48
    header = 68
    footer = 36 * len(legend) + 20
    scale = min((long_side - 2 * margin) / span_x, (long_side - header - footer - 2 * margin) / span_y)
    width = max(320, ceil(span_x * scale + 2 * margin))
    height = max(320, ceil(span_y * scale + 2 * margin + header + footer))
    offset_x = (width - span_x * scale) / 2
    offset_y = header + (height - header - footer - span_y * scale) / 2
    transformed = [([(offset_x + (x - xmin) * scale, offset_y + (ymax - y) * scale) for x, y in polyline], colour, is_hidden) for polyline, colour, is_hidden in lines]
    transformed.sort(key=lambda line: not line[2])
    supersample = 2
    image = Image.new("RGB", (width * supersample, height * supersample), "white")
    draw = ImageDraw.Draw(image)
    font = ImageFont.load_default(size=22 * supersample)
    draw.text((margin * supersample, 20 * supersample), title, fill="#202a35", font=font)
    for polyline, colour, is_hidden in transformed:
        rgb = ImageColor.getrgb(colour)
        ink = tuple(round(channel * 0.25 + 255 * 0.75) for channel in rgb) if is_hidden else rgb
        stroke = max(1, round(line_width * supersample * (0.6 if is_hidden else 1)))
        draw.line([(x * supersample, y * supersample) for x, y in polyline], fill=ink, width=stroke, joint="curve")
    for index, (name, colour) in enumerate(legend):
        y = height - footer + index * 36
        draw.line(((margin * supersample, (y + 12) * supersample), ((margin + 30) * supersample, (y + 12) * supersample)), fill=colour, width=3 * supersample)
        draw.text(((margin + 42) * supersample, y * supersample), name, fill="#202a35", font=font)
    path = Path(png_path)
    path.parent.mkdir(parents=True, exist_ok=True)
    image.resize((width, height), Image.Resampling.LANCZOS).save(path)
    paths = {"png": path}
    if svg:
        root = Element("svg", xmlns="http://www.w3.org/2000/svg", width=str(width), height=str(height), viewBox=f"0 0 {width} {height}")
        SubElement(root, "rect", width="100%", height="100%", fill="white")
        SubElement(root, "text", x=str(margin), y="42", fill="#202a35", **{"font-family": "sans-serif", "font-size": "22"}).text = title
        for polyline, colour, is_hidden in transformed:
            SubElement(root, "polyline", points=" ".join(f"{x:.3f},{y:.3f}" for x, y in polyline), fill="none", stroke=colour, **{"stroke-width": str(line_width * (0.6 if is_hidden else 1)), "stroke-opacity": "0.25" if is_hidden else "1", "stroke-linejoin": "round"})
        for index, (name, colour) in enumerate(legend):
            y = height - footer + index * 36
            SubElement(root, "line", x1=str(margin), x2=str(margin + 30), y1=str(y + 12), y2=str(y + 12), stroke=colour, **{"stroke-width": "3"})
            SubElement(root, "text", x=str(margin + 42), y=str(y + 22), fill="#202a35", **{"font-family": "sans-serif", "font-size": "22"}).text = name
        svg_path = path.with_suffix(".svg")
        ElementTree(root).write(svg_path, encoding="utf-8", xml_declaration=True)
        paths["svg"] = svg_path
    return paths


def render_preview(
    shapes: Shape | Mapping[str, Shape],
    png_path: str | Path,
    *,
    view: str = "isometric",
    colours: Mapping[str, str] | None = None,
    hidden: bool = False,
    long_side: int = 1200,
    line_width: int = 3,
    svg: bool = False,
) -> dict[str, Path]:
    items = _scene(shapes, colours)
    return _write_projection(
        _project(items, view, hidden), png_path,
        f"{view} - coloured wireframe overlay",
        [(name, colour) for name, _, colour in items], long_side, line_width, svg,
    )


def render_views(
    shapes: Shape | Mapping[str, Shape],
    output_dir: str | Path = "output",
    name: str = "preview",
    *,
    views: Sequence[str] = tuple(STANDARD_CAMERAS),
    colours: Mapping[str, str] | None = None,
    hidden: bool = False,
    long_side: int = 1200,
    line_width: int = 3,
    svg: bool = True,
) -> dict[str, dict[str, Path]]:
    if not name or Path(name).name != name or name in (".", ".."):
        raise ValueError("name must be a single filename stem")
    return {
        view: render_preview(
            shapes, Path(output_dir) / f"{name}_{view}.png", view=view,
            colours=colours, hidden=hidden, long_side=long_side,
            line_width=line_width, svg=svg,
        )
        for view in views
    }


def render_section(
    part: Shape,
    plane: Plane,
    png_path: str | Path,
    *,
    colour: str = "#243c66",
    long_side: int = 1200,
    line_width: int = 3,
    svg: bool = False,
) -> dict[str, Path]:
    sliced = section(part, section_by=plane)
    local_section = plane.to_local_coords(sliced)
    lines = [(_edge_points(edge), colour, False) for edge in local_section.edges()]
    return _write_projection(
        lines, png_path, f"section - origin {tuple(plane.origin)} mm",
        [("section outline", colour)], long_side, line_width, svg,
    )
