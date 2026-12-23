# Bringup

- `sim/`: Terminator 기반 시뮬레이션 실행기
- `real/`: SSH와 Terminator를 사용하는 실차 실행기

ROS 패키지 기반 통합 실행은 `src/ifac_bringup/launch/simulation_stack.launch.py`를 사용한다.
외부 `f1tenth_gym_ros` 시뮬레이터는 별도 워크스페이스에서 먼저 실행해야 한다.
