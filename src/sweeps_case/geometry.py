"""Narrow shapely results to the shapes this code works with.

shapely types every operation as returning BaseGeometry. These check
what came back, so a surprise (a line left over from an intersection,
say) fails where it happens instead of further on.
"""

import shapely
from shapely.geometry import GeometryCollection, MultiPolygon, Polygon
from shapely.geometry.base import BaseGeometry

Area = Polygon | MultiPolygon


def as_area(geom: BaseGeometry) -> Area:
    """The polygons in geom. Points and lines touching them are dropped:
    an intersection or union can leave those where outlines just touch."""
    if isinstance(geom, (Polygon, MultiPolygon)):
        return geom
    if isinstance(geom, GeometryCollection):
        polygons = [g for g in geom.geoms if isinstance(g, (Polygon, MultiPolygon))]
        if not polygons:
            return Polygon()
        merged = shapely.union_all(polygons)
        if isinstance(merged, (Polygon, MultiPolygon)):
            return merged
    if geom.is_empty:
        return Polygon()
    raise TypeError(f"expected polygons, got a {geom.geom_type}")


def as_polygon(geom: BaseGeometry) -> Polygon:
    if not isinstance(geom, Polygon):
        raise TypeError(f"expected a single polygon, got a {geom.geom_type}")
    return geom
