"""Simple geometric collision and proximity checks for simulation."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable

import numpy as np

from src.utils.math_utils import distance_point_to_aabb


@dataclass(frozen=True)
class SphereZone:
    name: str
    center: np.ndarray
    radius: float
    warning_margin: float = 0.05


@dataclass(frozen=True)
class BoxZone:
    name: str
    minimum: np.ndarray
    maximum: np.ndarray
    warning_margin: float = 0.05


@dataclass(frozen=True)
class CollisionReport:
    collision: bool
    warning: bool
    nearest_distance: float
    messages: list[str]


def load_zones(config: dict) -> tuple[list[SphereZone], list[BoxZone]]:
    spheres = [
        SphereZone(
            name=item["name"],
            center=np.asarray(item["center"], dtype=float),
            radius=float(item["radius"]),
            warning_margin=float(item.get("warning_margin", 0.05)),
        )
        for item in config.get("sphere_zones", [])
    ]
    boxes = [
        BoxZone(
            name=item["name"],
            minimum=np.asarray(item["min"], dtype=float),
            maximum=np.asarray(item["max"], dtype=float),
            warning_margin=float(item.get("warning_margin", 0.05)),
        )
        for item in config.get("box_zones", [])
    ]
    return spheres, boxes


class CollisionChecker:
    def __init__(self, sphere_zones: Iterable[SphereZone] = (), box_zones: Iterable[BoxZone] = ()) -> None:
        self.sphere_zones = list(sphere_zones)
        self.box_zones = list(box_zones)

    def check_points(self, points: Iterable[Iterable[float]]) -> CollisionReport:
        messages: list[str] = []
        collision = False
        warning = False
        nearest = float("inf")

        for raw_point in points:
            point = np.asarray(raw_point, dtype=float)
            for zone in self.sphere_zones:
                distance = float(np.linalg.norm(point - zone.center) - zone.radius)
                nearest = min(nearest, distance)
                if distance <= 0:
                    collision = True
                    messages.append(f"Collision with forbidden sphere zone: {zone.name}")
                elif distance <= zone.warning_margin:
                    warning = True
                    messages.append(f"Near forbidden sphere zone: {zone.name}")
            for zone in self.box_zones:
                distance = distance_point_to_aabb(point, zone.minimum, zone.maximum)
                inside = bool(np.all(point >= zone.minimum) and np.all(point <= zone.maximum))
                nearest = min(nearest, -distance if inside else distance)
                if inside:
                    collision = True
                    messages.append(f"Collision with forbidden box zone: {zone.name}")
                elif distance <= zone.warning_margin:
                    warning = True
                    messages.append(f"Near forbidden box zone: {zone.name}")

        if nearest == float("inf"):
            nearest = 999.0
        return CollisionReport(collision=collision, warning=warning, nearest_distance=nearest, messages=messages)

