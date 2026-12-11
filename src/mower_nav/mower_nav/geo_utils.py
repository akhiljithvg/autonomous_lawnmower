import json
import math


WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)


def latlon_to_enu(lat: float, lon: float, lat0: float, lon0: float) -> tuple[float, float]:
    """Convert WGS84 (lat, lon) in degrees to local ENU (east_x, north_y) meters."""
    lat0_r = math.radians(lat0)
    d_lat = math.radians(lat - lat0)
    d_lon = math.radians(lon - lon0)

    sin_lat = math.sin(lat0_r)
    denom = math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    r_n = WGS84_A / denom
    r_m = WGS84_A * (1.0 - WGS84_E2) / (denom ** 3)

    east_x = d_lon * r_n * math.cos(lat0_r)
    north_y = d_lat * r_m
    return (east_x, north_y)


def enu_to_latlon(east_x: float, north_y: float, lat0: float, lon0: float) -> tuple[float, float]:
    """Convert local ENU (east_x, north_y) meters back to WGS84 (lat, lon) degrees."""
    lat0_r = math.radians(lat0)
    sin_lat = math.sin(lat0_r)
    denom = math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    r_n = WGS84_A / denom
    r_m = WGS84_A * (1.0 - WGS84_E2) / (denom ** 3)

    lat = lat0 + math.degrees(north_y / r_m)
    lon = lon0 + math.degrees(east_x / (r_n * math.cos(lat0_r)))
    return (lat, lon)


def _strip_closing_vertex(ring: list[list[float]]) -> list[list[float]]:
    if len(ring) >= 2 and ring[0][0] == ring[-1][0] and ring[0][1] == ring[-1][1]:
        return ring[:-1]
    return ring


def parse_geojson_dict(
    data: dict, origin_lat: float, origin_lon: float
) -> tuple[list[tuple[float, float]], list[list[tuple[float, float]]]]:
    """Parse a GeoJSON dict into (outer_poly_xy, keepout_polys_xy) in local ENU meters."""
    features = []
    if data.get('type') == 'FeatureCollection':
        features = data.get('features', [])
    elif data.get('type') == 'Feature':
        features = [data]
    elif data.get('type') == 'Polygon':
        features = [{'type': 'Feature', 'properties': {}, 'geometry': data}]

    outer_poly: list[tuple[float, float]] = []
    keepout_polys: list[list[tuple[float, float]]] = []

    for feat in features:
        geom = feat.get('geometry', {})
        if geom.get('type') != 'Polygon':
            continue
        coords = geom.get('coordinates', [])
        if not coords:
            continue
        props = feat.get('properties') or {}
        role = str(props.get('role', '')).lower()

        ring = _strip_closing_vertex(coords[0])
        poly_xy = [latlon_to_enu(pt[1], pt[0], origin_lat, origin_lon) for pt in ring]

        if role == 'keepout':
            keepout_polys.append(poly_xy)
        elif not outer_poly:
            outer_poly = poly_xy
            for hole in coords[1:]:
                hole_ring = _strip_closing_vertex(hole)
                keepout_polys.append([latlon_to_enu(pt[1], pt[0], origin_lat, origin_lon) for pt in hole_ring])

    return outer_poly, keepout_polys


def load_geojson_polygons(
    geojson_path: str, origin_lat: float, origin_lon: float
) -> tuple[list[tuple[float, float]], list[list[tuple[float, float]]]]:
    """Load outer boundary polygon and optional keep-out polygons from a GeoJSON file."""
    with open(geojson_path, 'r', encoding='utf-8') as f:
        data = json.load(f)
    return parse_geojson_dict(data, origin_lat, origin_lon)


def point_in_polygon(x: float, y: float, poly: list[tuple[float, float]]) -> bool:
    """Ray-casting point-in-polygon test."""
    n = len(poly)
    if n < 3:
        return False
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / ((yj - yi) + 1e-12) + xi):
            inside = not inside
        j = i
    return inside


def _scanline_xs(y: float, poly: list[tuple[float, float]]) -> list[tuple[float, float]]:
    """Return sorted [x_start, x_end] intervals where horizontal line y intersects poly."""
    n = len(poly)
    xs: list[float] = []
    j = n - 1
    for i in range(n):
        x0, y0 = poly[i]
        x1, y1 = poly[j]
        if (y0 <= y < y1) or (y1 <= y < y0):
            x_int = x0 + (y - y0) * (x1 - x0) / (y1 - y0)
            xs.append(x_int)
        j = i
    xs.sort()
    return [(xs[k], xs[k + 1]) for k in range(0, len(xs) - 1, 2)]


def _subtract_intervals(
    base: list[tuple[float, float]], holes: list[tuple[float, float]]
) -> list[tuple[float, float]]:
    result = list(base)
    for hx0, hx1 in holes:
        updated: list[tuple[float, float]] = []
        for bx0, bx1 in result:
            if hx1 <= bx0 or hx0 >= bx1:
                updated.append((bx0, bx1))
            else:
                if bx0 < hx0:
                    updated.append((bx0, hx0))
                if hx1 < bx1:
                    updated.append((hx1, bx1))
        result = updated
    return result


def scanline_polygon_intervals(
    y: float,
    outer_poly: list[tuple[float, float]],
    keepout_polys: list[list[tuple[float, float]]],
    min_len: float = 0.3,
) -> list[tuple[float, float]]:
    """Intersect horizontal line y with outer_poly minus keepout_polys."""
    intervals = _scanline_xs(y, outer_poly)
    for ko in keepout_polys:
        intervals = _subtract_intervals(intervals, _scanline_xs(y, ko))
    return [(a, b) for (a, b) in intervals if (b - a) >= min_len]


def inset_polygon(poly: list[tuple[float, float]], inset_dist: float) -> list[tuple[float, float]]:
    """Offset polygon vertices inward toward centroid so perimeter pass stays inside boundary."""
    n = len(poly)
    if n < 3:
        return poly
    cx = sum(p[0] for p in poly) / n
    cy = sum(p[1] for p in poly) / n
    inset: list[tuple[float, float]] = []
    for x, y in poly:
        dx = cx - x
        dy = cy - y
        d = math.hypot(dx, dy)
        if d > inset_dist + 0.1:
            inset.append((x + inset_dist * dx / d, y + inset_dist * dy / d))
        else:
            inset.append((x, y))
    return inset
