#!/usr/bin/env python3
"""Interactive map editor for Frenet static-obstacle placement."""

from __future__ import annotations

import argparse
import copy
import math
from pathlib import Path
import subprocess
import sys
from typing import Any

import cv2
import numpy as np
import yaml

import bake_obstacles as baker


WINDOW_NAME = "IFAC obstacle map editor"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Click a map to place static obstacles and generate an obstacle map."
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=baker.DEFAULT_CONFIG,
        help=f"Obstacle configuration YAML (default: {baker.DEFAULT_CONFIG})",
    )
    return parser.parse_args()


class ObstacleMapEditor:
    def __init__(self, config_path: Path) -> None:
        self.config_path = config_path.expanduser().resolve()
        self.config = baker.load_yaml(self.config_path)
        self.map_yaml_path = baker.configured_path(None, self.config, "map_yaml")
        self.raceline_path = baker.configured_path(None, self.config, "raceline_json")
        self.waypoint_key = str(
            self.config.get("waypoint_key", "global_traj_wpnts_iqp")
        )
        self.raceline = baker.Raceline(
            baker.load_waypoints(self.raceline_path, self.waypoint_key)
        )

        self.map_yaml = baker.load_yaml(self.map_yaml_path)
        self.resolution = baker.require_finite(
            self.map_yaml.get("resolution"), "map resolution"
        )
        origin_value = self.map_yaml.get("origin")
        if not isinstance(origin_value, list) or len(origin_value) < 3:
            raise RuntimeError("Map origin must contain [x, y, yaw]")
        self.origin = tuple(
            baker.require_finite(origin_value[index], f"map origin[{index}]")
            for index in range(3)
        )

        image_value = self.map_yaml.get("image")
        if not isinstance(image_value, str) or not image_value:
            raise RuntimeError(f"Map YAML has no image path: {self.map_yaml_path}")
        image_path = Path(image_value).expanduser()
        if not image_path.is_absolute():
            image_path = self.map_yaml_path.parent / image_path
        self.image = cv2.imread(str(image_path.resolve()), cv2.IMREAD_GRAYSCALE)
        if self.image is None:
            raise RuntimeError(f"Could not read map image: {image_path}")
        self.height, self.width = self.image.shape

        gui = self.config.get("gui", {})
        if not isinstance(gui, dict):
            raise RuntimeError("gui configuration must be a mapping")
        self.current_size = baker.require_finite(
            gui.get("default_size", 0.25), "gui.default_size"
        )
        self.size_step = baker.require_finite(
            gui.get("size_step", 0.05), "gui.size_step"
        )
        self.minimum_size = baker.require_finite(
            gui.get("minimum_size", 0.05), "gui.minimum_size"
        )
        max_width = int(gui.get("max_window_width", 1400))
        max_height = int(gui.get("max_window_height", 900))
        self.delete_radius = baker.require_finite(
            gui.get("delete_radius_px", 30), "gui.delete_radius_px"
        )
        if min(self.current_size, self.size_step, self.minimum_size) <= 0.0:
            raise RuntimeError("GUI obstacle sizes must be positive")
        if min(max_width, max_height) <= 0:
            raise RuntimeError("GUI window dimensions must be positive")

        self.scale = min(1.0, max_width / self.width, max_height / self.height)
        self.display_width = max(1, int(round(self.width * self.scale)))
        self.display_height = max(1, int(round(self.height * self.scale)))
        raw_obstacles = self.config.get("obstacles", [])
        if not isinstance(raw_obstacles, list):
            raise RuntimeError("obstacles configuration must be a list")
        self.obstacles = [copy.deepcopy(item) for item in raw_obstacles]
        self.history: list[list[dict[str, Any]]] = []
        self.status = "Ready"

    def obstacle_center(self, obstacle: dict[str, Any]) -> tuple[float, float]:
        s_value = baker.require_finite(obstacle.get("s"), "obstacle.s")
        d_value = baker.require_finite(obstacle.get("d"), "obstacle.d")
        pose = self.raceline.at(s_value)
        return (
            pose["x"] - d_value * math.sin(pose["yaw"]),
            pose["y"] + d_value * math.cos(pose["yaw"]),
        )

    def render(self) -> np.ndarray:
        canvas = cv2.cvtColor(self.image, cv2.COLOR_GRAY2BGR)
        self._draw_track(canvas)

        overlay = canvas.copy()
        for obstacle in self.obstacles:
            center_x, center_y = self.obstacle_center(obstacle)
            size = baker.require_finite(obstacle.get("size"), "obstacle.size")
            polygon = baker.obstacle_polygon(
                center_x,
                center_y,
                size,
                self.resolution,
                self.origin,
                self.height,
            )
            enabled = obstacle.get("enabled", True) is not False
            color = (0, 0, 255) if enabled else (120, 120, 120)
            cv2.fillConvexPoly(overlay, polygon, color, lineType=cv2.LINE_8)
            cv2.polylines(canvas, [polygon], True, color, 2, cv2.LINE_AA)
        canvas = cv2.addWeighted(overlay, 0.35, canvas, 0.65, 0.0)

        display = cv2.resize(
            canvas,
            (self.display_width, self.display_height),
            interpolation=cv2.INTER_NEAREST,
        )
        cv2.rectangle(display, (0, 0), (self.display_width, 58), (24, 24, 24), -1)
        cv2.putText(
            display,
            "L-click add | R-click delete | [ ] size | U undo | C clear | S save+bake | Q quit",
            (12, 23),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
        cv2.putText(
            display,
            f"size={self.current_size:.2f} m | obstacles={len(self.obstacles)} | {self.status}",
            (12, 47),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (80, 230, 255),
            1,
            cv2.LINE_AA,
        )
        return display

    def _draw_track(self, canvas: np.ndarray) -> None:
        center_points = []
        left_points = []
        right_points = []
        for waypoint in self.raceline.waypoints:
            x = waypoint["x_m"]
            y = waypoint["y_m"]
            yaw = waypoint["psi_rad"]
            center_points.append(
                baker.world_to_pixel(
                    x, y, self.resolution, self.origin, self.height
                )
            )
            left_points.append(
                baker.world_to_pixel(
                    x - waypoint["d_left"] * math.sin(yaw),
                    y + waypoint["d_left"] * math.cos(yaw),
                    self.resolution,
                    self.origin,
                    self.height,
                )
            )
            right_points.append(
                baker.world_to_pixel(
                    x + waypoint["d_right"] * math.sin(yaw),
                    y - waypoint["d_right"] * math.cos(yaw),
                    self.resolution,
                    self.origin,
                    self.height,
                )
            )
        maximum_gap_px = max(6.0, 0.60 / self.resolution)
        self._draw_closed_segments(
            canvas, left_points, (255, 120, 0), maximum_gap_px
        )
        self._draw_closed_segments(
            canvas, right_points, (255, 120, 0), maximum_gap_px
        )
        cv2.polylines(
            canvas,
            [np.asarray(center_points, dtype=np.int32)],
            True,
            (0, 220, 0),
            2,
            cv2.LINE_AA,
        )

    @staticmethod
    def _draw_closed_segments(
        canvas: np.ndarray,
        points: list[tuple[int, int]],
        color: tuple[int, int, int],
        maximum_gap_px: float,
    ) -> None:
        for index, first in enumerate(points):
            second = points[(index + 1) % len(points)]
            if math.hypot(second[0] - first[0], second[1] - first[1]) > maximum_gap_px:
                continue
            cv2.line(canvas, first, second, color, 1, cv2.LINE_AA)

    def on_mouse(self, event: int, x: int, y: int, _flags: int, _param: Any) -> None:
        if y < 58 or x < 0 or y < 0:
            return
        column = x / self.scale
        row = y / self.scale
        if event == cv2.EVENT_LBUTTONDOWN:
            self._add(column, row)
        elif event == cv2.EVENT_RBUTTONDOWN:
            self._delete_nearest(column, row)

    def _add(self, column: float, row: float) -> None:
        world_x, world_y = baker.pixel_to_world(
            column,
            row,
            self.resolution,
            self.origin,
            self.height,
        )
        projection = self.raceline.project(world_x, world_y)
        pose = self.raceline.at(projection["s"])
        if projection["d"] > pose["d_left"] or projection["d"] < -pose["d_right"]:
            self.status = "Ignored: click is outside the track boundaries"
            return

        self._remember()
        labels = {str(obstacle.get("label", "")) for obstacle in self.obstacles}
        number = 1
        while f"gui_{number}" in labels:
            number += 1
        self.obstacles.append(
            {
                "s": round(projection["s"], 3),
                "d": round(projection["d"], 3),
                "size": round(self.current_size, 3),
                "label": f"gui_{number}",
            }
        )
        half = self.current_size / 2.0
        left_gap = pose["d_left"] - projection["d"] - half
        right_gap = pose["d_right"] + projection["d"] - half
        warning = " (touches boundary)" if min(left_gap, right_gap) < 0.0 else ""
        self.status = (
            f"Added s={projection['s']:.2f}, d={projection['d']:.2f}{warning}"
        )

    def _delete_nearest(self, column: float, row: float) -> None:
        nearest_index = None
        nearest_distance = math.inf
        for index, obstacle in enumerate(self.obstacles):
            center_x, center_y = self.obstacle_center(obstacle)
            center_column, center_row = baker.world_to_pixel(
                center_x,
                center_y,
                self.resolution,
                self.origin,
                self.height,
            )
            distance = math.hypot(
                (center_column - column) * self.scale,
                (center_row - row) * self.scale,
            )
            if distance < nearest_distance:
                nearest_index = index
                nearest_distance = distance

        if nearest_index is None or nearest_distance > self.delete_radius:
            self.status = "No obstacle close enough to delete"
            return
        self._remember()
        removed = self.obstacles.pop(nearest_index)
        self.status = f"Deleted {removed.get('label', 'obstacle')}"

    def _remember(self) -> None:
        self.history.append(copy.deepcopy(self.obstacles))
        if len(self.history) > 50:
            self.history.pop(0)

    def undo(self) -> None:
        if not self.history:
            self.status = "Nothing to undo"
            return
        self.obstacles = self.history.pop()
        self.status = "Undid last edit"

    def clear(self) -> None:
        if not self.obstacles:
            self.status = "No obstacles to clear"
            return
        self._remember()
        self.obstacles = []
        self.status = "Cleared all obstacles; U restores them"

    def change_size(self, delta: float) -> None:
        self.current_size = max(
            self.minimum_size,
            round(self.current_size + delta, 3),
        )
        self.status = f"Obstacle size: {self.current_size:.2f} m"

    def save_and_bake(self) -> None:
        if not any(item.get("enabled", True) is not False for item in self.obstacles):
            self.status = "Nothing saved: at least one enabled obstacle is required"
            return
        self.config["obstacles"] = self.obstacles
        self.config_path.write_text(
            yaml.safe_dump(self.config, sort_keys=False, allow_unicode=True),
            encoding="utf-8",
        )
        command = [
            sys.executable,
            str(baker.SCRIPT_DIR / "bake_obstacles.py"),
            "--config",
            str(self.config_path),
            "--force",
        ]
        try:
            subprocess.run(command, check=True)
        except subprocess.CalledProcessError as error:
            self.status = f"Config saved, but map generation failed ({error.returncode})"
            return
        self.status = "Saved config and generated obstacle map"

    def run(self) -> None:
        try:
            cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(WINDOW_NAME, self.display_width, self.display_height)
            cv2.setMouseCallback(WINDOW_NAME, self.on_mouse)
            while True:
                cv2.imshow(WINDOW_NAME, self.render())
                key = cv2.waitKey(20) & 0xFF
                if key in (27, ord("q"), ord("Q")):
                    break
                if key in (ord("s"), ord("S")):
                    self.save_and_bake()
                elif key in (ord("u"), ord("U")):
                    self.undo()
                elif key in (ord("c"), ord("C")):
                    self.clear()
                elif key in (ord("["), ord("-")):
                    self.change_size(-self.size_step)
                elif key in (ord("]"), ord("+"), ord("=")):
                    self.change_size(self.size_step)
        except cv2.error as error:
            raise RuntimeError(
                "Could not open the editor window. Run it from a graphical desktop "
                "with DISPLAY available."
            ) from error
        finally:
            cv2.destroyAllWindows()


def main() -> int:
    args = parse_args()
    editor = ObstacleMapEditor(args.config)
    editor.run()
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except RuntimeError as error:
        raise SystemExit(f"error: {error}") from error
