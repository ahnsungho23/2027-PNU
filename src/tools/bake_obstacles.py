#!/usr/bin/env python3
"""Bake square static obstacles into a ROS occupancy-map image."""

from __future__ import annotations

import argparse
import bisect
import json
import math
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import yaml


SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parents[1]
DEFAULT_CONFIG = SCRIPT_DIR / "obstacles.yaml"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Frenet (s, d) positions from a raceline into a copied ROS map as "
            "square static obstacles."
        )
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=DEFAULT_CONFIG,
        help=f"Obstacle configuration YAML (default: {DEFAULT_CONFIG})",
    )
    parser.add_argument("--map-yaml", type=Path, help="Override the input ROS map YAML")
    parser.add_argument(
        "--raceline-json", type=Path, help="Override the input global_waypoints.json"
    )
    parser.add_argument(
        "--output-prefix",
        type=Path,
        help="Override the output path without extension (writes .png and .yaml)",
    )
    parser.add_argument(
        "--force",
        action="store_true",
        help="Replace existing output files; the source map is never overwritten",
    )
    return parser.parse_args()


def resolve_repo_path(value: str | Path) -> Path:
    path = Path(value).expanduser()
    return path.resolve() if path.is_absolute() else (REPO_ROOT / path).resolve()


def configured_path(
    cli_value: Path | None,
    config: dict[str, Any],
    key: str,
) -> Path:
    value = cli_value if cli_value is not None else config.get(key)
    if not isinstance(value, (str, Path)) or not str(value).strip():
        raise RuntimeError(f"Missing required path setting: {key}")
    return resolve_repo_path(value)


def load_yaml(path: Path) -> dict[str, Any]:
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
    except FileNotFoundError as exc:
        raise RuntimeError(f"YAML file not found: {path}") from exc
    except yaml.YAMLError as exc:
        raise RuntimeError(f"Invalid YAML: {path}: {exc}") from exc
    if not isinstance(data, dict):
        raise RuntimeError(f"YAML root must be a mapping: {path}")
    return data


def require_finite(value: Any, name: str) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise RuntimeError(f"{name} must be a number, got {value!r}") from exc
    if not math.isfinite(number):
        raise RuntimeError(f"{name} must be finite, got {value!r}")
    return number


def load_waypoints(path: Path, key: str) -> list[dict[str, float]]:
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError as exc:
        raise RuntimeError(f"Raceline JSON not found: {path}") from exc
    except json.JSONDecodeError as exc:
        raise RuntimeError(f"Invalid raceline JSON: {path}: {exc}") from exc

    bundle = payload.get(key)
    waypoints = bundle.get("wpnts") if isinstance(bundle, dict) else None
    if not isinstance(waypoints, list) or len(waypoints) < 2:
        raise RuntimeError(f"{path} has no usable {key}.wpnts array")

    required = ("s_m", "x_m", "y_m", "psi_rad", "d_left", "d_right")
    parsed: list[dict[str, float]] = []
    for index, waypoint in enumerate(waypoints):
        if not isinstance(waypoint, dict):
            raise RuntimeError(f"Waypoint {index} is not a mapping")
        parsed.append(
            {
                field: require_finite(waypoint.get(field), f"waypoint[{index}].{field}")
                for field in required
            }
        )

    if any(parsed[index]["s_m"] <= parsed[index - 1]["s_m"] for index in range(1, len(parsed))):
        raise RuntimeError("Waypoint s_m values must be strictly increasing")
    return parsed


class Raceline:
    def __init__(self, waypoints: list[dict[str, float]]) -> None:
        self._waypoints = waypoints
        self._s_values = [waypoint["s_m"] for waypoint in waypoints]
        closing_length = math.hypot(
            waypoints[0]["x_m"] - waypoints[-1]["x_m"],
            waypoints[0]["y_m"] - waypoints[-1]["y_m"],
        )
        self.length = waypoints[-1]["s_m"] + closing_length
        if self.length <= 0.0:
            raise RuntimeError("Raceline length must be positive")

    @property
    def waypoints(self) -> list[dict[str, float]]:
        return self._waypoints

    def at(self, s_value: float) -> dict[str, float]:
        s_value %= self.length
        index = bisect.bisect_right(self._s_values, s_value) - 1
        index = max(index, 0)
        first = self._waypoints[index]

        if index + 1 < len(self._waypoints):
            second = self._waypoints[index + 1]
            second_s = second["s_m"]
        else:
            second = self._waypoints[0]
            second_s = self.length

        span = max(second_s - first["s_m"], 1e-9)
        ratio = (s_value - first["s_m"]) / span
        yaw_delta = math.atan2(
            math.sin(second["psi_rad"] - first["psi_rad"]),
            math.cos(second["psi_rad"] - first["psi_rad"]),
        )
        return {
            "x": first["x_m"] + ratio * (second["x_m"] - first["x_m"]),
            "y": first["y_m"] + ratio * (second["y_m"] - first["y_m"]),
            "yaw": first["psi_rad"] + ratio * yaw_delta,
            "d_left": first["d_left"] + ratio * (second["d_left"] - first["d_left"]),
            "d_right": first["d_right"] + ratio * (second["d_right"] - first["d_right"]),
        }

    def project(self, x: float, y: float) -> dict[str, float]:
        best_distance_squared = math.inf
        best_s = 0.0

        for index, first in enumerate(self._waypoints):
            if index + 1 < len(self._waypoints):
                second = self._waypoints[index + 1]
                second_s = second["s_m"]
            else:
                second = self._waypoints[0]
                second_s = self.length

            segment_x = second["x_m"] - first["x_m"]
            segment_y = second["y_m"] - first["y_m"]
            segment_norm = segment_x * segment_x + segment_y * segment_y
            if segment_norm <= 1e-12:
                continue
            ratio = max(
                0.0,
                min(
                    1.0,
                    ((x - first["x_m"]) * segment_x +
                     (y - first["y_m"]) * segment_y) / segment_norm,
                ),
            )
            projected_x = first["x_m"] + ratio * segment_x
            projected_y = first["y_m"] + ratio * segment_y
            distance_squared = (x - projected_x) ** 2 + (y - projected_y) ** 2
            if distance_squared < best_distance_squared:
                best_distance_squared = distance_squared
                best_s = first["s_m"] + ratio * (second_s - first["s_m"])

        if not math.isfinite(best_distance_squared):
            raise RuntimeError("Could not project the cursor onto the raceline")

        pose = self.at(best_s)
        offset_x = x - pose["x"]
        offset_y = y - pose["y"]
        d_value = -offset_x * math.sin(pose["yaw"]) + offset_y * math.cos(pose["yaw"])
        return {
            "s": best_s % self.length,
            "d": d_value,
            "distance": math.sqrt(best_distance_squared),
        }


def world_to_pixel(
    x: float,
    y: float,
    resolution: float,
    origin: tuple[float, float, float],
    height: int,
) -> tuple[int, int]:
    dx = x - origin[0]
    dy = y - origin[1]
    cosine = math.cos(origin[2])
    sine = math.sin(origin[2])
    local_x = cosine * dx + sine * dy
    local_y = -sine * dx + cosine * dy
    column = int(round(local_x / resolution))
    row = height - 1 - int(round(local_y / resolution))
    return column, row


def pixel_to_world(
    column: float,
    row: float,
    resolution: float,
    origin: tuple[float, float, float],
    height: int,
) -> tuple[float, float]:
    local_x = column * resolution
    local_y = (height - 1 - row) * resolution
    cosine = math.cos(origin[2])
    sine = math.sin(origin[2])
    x = origin[0] + cosine * local_x - sine * local_y
    y = origin[1] + sine * local_x + cosine * local_y
    return x, y


def obstacle_polygon(
    center_x: float,
    center_y: float,
    size: float,
    resolution: float,
    origin: tuple[float, float, float],
    height: int,
) -> np.ndarray:
    half = size / 2.0
    corners = (
        (center_x - half, center_y - half),
        (center_x + half, center_y - half),
        (center_x + half, center_y + half),
        (center_x - half, center_y + half),
    )
    return np.asarray(
        [world_to_pixel(x, y, resolution, origin, height) for x, y in corners],
        dtype=np.int32,
    )


def main() -> int:
    args = parse_args()
    config_path = args.config.expanduser().resolve()
    config = load_yaml(config_path)

    map_yaml_path = configured_path(args.map_yaml, config, "map_yaml")
    raceline_path = configured_path(args.raceline_json, config, "raceline_json")
    output_prefix = configured_path(args.output_prefix, config, "output_prefix")
    waypoint_key = str(config.get("waypoint_key", "global_traj_wpnts_iqp"))

    map_yaml = load_yaml(map_yaml_path)
    image_value = map_yaml.get("image")
    if not isinstance(image_value, str) or not image_value:
        raise RuntimeError(f"Map YAML has no image path: {map_yaml_path}")
    image_path = Path(image_value).expanduser()
    if not image_path.is_absolute():
        image_path = map_yaml_path.parent / image_path
    image_path = image_path.resolve()

    resolution = require_finite(map_yaml.get("resolution"), "map resolution")
    if resolution <= 0.0:
        raise RuntimeError("Map resolution must be positive")
    origin_value = map_yaml.get("origin")
    if not isinstance(origin_value, list) or len(origin_value) < 3:
        raise RuntimeError("Map origin must contain [x, y, yaw]")
    origin = tuple(require_finite(origin_value[index], f"map origin[{index}]") for index in range(3))

    image = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise RuntimeError(f"Could not read map image: {image_path}")
    height, width = image.shape

    output_image = Path(f"{output_prefix}.png")
    output_yaml = Path(f"{output_prefix}.yaml")
    if output_image.resolve() == image_path or output_yaml.resolve() == map_yaml_path:
        raise RuntimeError("Output must not overwrite the source map")
    if not args.force:
        existing = [path for path in (output_image, output_yaml) if path.exists()]
        if existing:
            names = ", ".join(str(path) for path in existing)
            raise RuntimeError(f"Output already exists: {names}; use --force to replace it")

    obstacles = config.get("obstacles")
    if not isinstance(obstacles, list) or not obstacles:
        raise RuntimeError(f"No obstacles configured in {config_path}")

    raceline = Raceline(load_waypoints(raceline_path, waypoint_key))
    occupied_value = 255 if int(map_yaml.get("negate", 0)) else 0

    print(f"map:       {map_yaml_path} ({width}x{height}, {resolution:.4f} m/px)")
    print(f"raceline:  {raceline_path} ({raceline.length:.2f} m)")
    print(f"{'s':>7} {'d':>7} {'size':>7} {'left gap':>10} {'right gap':>10}  label")

    painted_count = 0
    for index, obstacle in enumerate(obstacles):
        if not isinstance(obstacle, dict):
            raise RuntimeError(f"obstacles[{index}] must be a mapping")
        if obstacle.get("enabled", True) is False:
            continue
        s_value = require_finite(obstacle.get("s"), f"obstacles[{index}].s")
        d_value = require_finite(obstacle.get("d"), f"obstacles[{index}].d")
        size = require_finite(obstacle.get("size"), f"obstacles[{index}].size")
        if size <= 0.0:
            raise RuntimeError(f"obstacles[{index}].size must be positive")
        label = str(obstacle.get("label", f"obstacle_{index + 1}"))

        pose = raceline.at(s_value)
        center_x = pose["x"] - d_value * math.sin(pose["yaw"])
        center_y = pose["y"] + d_value * math.cos(pose["yaw"])
        half = size / 2.0
        left_gap = pose["d_left"] - (d_value + half)
        right_gap = pose["d_right"] + d_value - half
        suffix = "  [WARNING: outside track]" if min(left_gap, right_gap) < 0.0 else ""
        print(
            f"{s_value:7.2f} {d_value:7.2f} {size:7.2f} "
            f"{left_gap:10.2f} {right_gap:10.2f}  {label}{suffix}"
        )

        polygon = obstacle_polygon(
            center_x, center_y, size, resolution, origin, height
        )
        if (
            polygon[:, 0].max() < 0
            or polygon[:, 1].max() < 0
            or polygon[:, 0].min() >= width
            or polygon[:, 1].min() >= height
        ):
            raise RuntimeError(f"{label} is completely outside the map image")
        cv2.fillConvexPoly(image, polygon, int(occupied_value), lineType=cv2.LINE_8)
        painted_count += 1

    if painted_count == 0:
        raise RuntimeError("No enabled obstacles configured")

    output_image.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(output_image), image):
        raise RuntimeError(f"Could not write map image: {output_image}")
    output_map_yaml = dict(map_yaml)
    output_map_yaml["image"] = output_image.name
    output_yaml.write_text(
        yaml.safe_dump(output_map_yaml, sort_keys=False, allow_unicode=True),
        encoding="utf-8",
    )

    print(f"\nwritten: {output_image}")
    print(f"written: {output_yaml}")
    start_s = config.get("start_s")
    if start_s is not None:
        start_pose = raceline.at(require_finite(start_s, "start_s"))
        print(
            "suggested start: "
            f"s={float(start_s):.2f}, x={start_pose['x']:.6f}, "
            f"y={start_pose['y']:.6f}, yaw={start_pose['yaw']:.6f}"
        )
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except RuntimeError as error:
        raise SystemExit(f"error: {error}") from error
