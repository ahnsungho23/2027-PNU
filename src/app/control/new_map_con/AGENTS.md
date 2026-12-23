# AGENTS.md

This package owns the ROS 2 `new_map_con` controller.

Rules:
- Runtime nodes in this package must be C++/rclcpp.
- Keep parameter defaults declared in the node and operational values in `config/config.yaml`.
- Add or update launch files under `launch/` whenever node parameters are required.
- Launch files must load installed package-share resources so source and install layouts behave alike.
- Install `config/`, `launch/`, and `docs/` from the package and install owned maps from
  `resources/maps/new_map_con/`.
- Prefer `f110_msgs/WpntArray` for waypoint topics.
- Keep standalone/offline trajectory generation outside this package; the planning tool under
  `src/app/planning/offline_trajectory_generator` owns generation.
- Keep the packaged default waypoint CSV aligned with the simulator map used by `f1sim`; if `global_waypoints_csv` changes to a different map, update docs and any simulator run instructions in the same change.
- User-facing package documentation must be written in Korean under `docs/`.
