# f110_msgs package rules

- This package is the shared ROS 2 Humble interface layer under `src/rte`.
- Prefer an existing message or a ROS standard message before adding a new definition.
- Message changes must be coordinated with every publisher and subscriber in the same change.
- Keep this package free of application-node dependencies and runtime executables.
- Build downstream packages after changing any `.msg` file.
