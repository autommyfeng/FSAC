"""Geodetic and SE(2) helper functions matching Gazebo WGS84 ENU spherical coordinates."""

import math
from typing import Tuple

# WGS84 ellipsoid constants
WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)


def wrap_angle(angle: float) -> float:
    """Wrap angle in radians into [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    """Convert planar yaw (rad) to (x, y, z, w) quaternion."""
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Extract planar yaw (rad) from (x, y, z, w) quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def geodetic_to_ecef(lat_deg: float, lon_deg: float, alt_m: float) -> Tuple[float, float, float]:
    """Convert WGS84 geodetic coordinates to ECEF (meters)."""
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    sin_lat = math.sin(lat)
    cos_lat = math.cos(lat)
    sin_lon = math.sin(lon)
    cos_lon = math.cos(lon)

    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    x = (n + alt_m) * cos_lat * cos_lon
    y = (n + alt_m) * cos_lat * sin_lon
    z = (n * (1.0 - WGS84_E2) + alt_m) * sin_lat
    return (x, y, z)


class LocalENUConverter:
    """Exact WGS84 ECEF->ENU converter anchored at a reference origin."""

    def __init__(self, origin_lat_deg: float, origin_lon_deg: float, origin_alt_m: float = 0.0):
        self.origin_lat = math.radians(origin_lat_deg)
        self.origin_lon = math.radians(origin_lon_deg)
        self.ox, self.oy, self.oz = geodetic_to_ecef(origin_lat_deg, origin_lon_deg, origin_alt_m)
        self.sin_lat = math.sin(self.origin_lat)
        self.cos_lat = math.cos(self.origin_lat)
        self.sin_lon = math.sin(self.origin_lon)
        self.cos_lon = math.cos(self.origin_lon)

    def to_enu(self, lat_deg: float, lon_deg: float, alt_m: float = 0.0) -> Tuple[float, float, float]:
        """Convert WGS84 (lat, lon, alt) to local ENU (east, north, up) meters."""
        x, y, z = geodetic_to_ecef(lat_deg, lon_deg, alt_m)
        dx = x - self.ox
        dy = y - self.oy
        dz = z - self.oz

        east = -self.sin_lon * dx + self.cos_lon * dy
        north = (
            -self.sin_lat * self.cos_lon * dx
            - self.sin_lat * self.sin_lon * dy
            + self.cos_lat * dz
        )
        up = (
            self.cos_lat * self.cos_lon * dx
            + self.cos_lat * self.sin_lon * dy
            + self.sin_lat * dz
        )
        return (east, north, up)
