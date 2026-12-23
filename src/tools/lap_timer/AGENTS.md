# lap_timer package rules

- This auxiliary ROS 2 Humble tool displays lap timing; application packages must not depend on it.
- Keep runtime behavior in the existing `lap_timer_node` entry point.
- Parameters belong in `config/params.yaml` and launch wiring belongs in `launch/`.
- Use existing `f110_msgs` or ROS standard messages; do not add package-local interfaces.
- Update the package README when topics, parameters, or launch usage change.
