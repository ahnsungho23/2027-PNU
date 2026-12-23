# ifac_bringup

외부 gym 브리지를 제외한 IFAC 자율주행 스택을 순서대로 시작하는 통합 launch 패키지다.

## 실행 순서

1. 별도 워크스페이스에서 `f1tenth_gym_ros`를 실행한다.
2. 이 워크스페이스를 빌드하고 source한다.
3. 맵과 `resources/raceline/<map_name>/global_waypoints.json`이 준비됐는지 확인한다.
4. 아래 명령으로 위치추정 → 글로벌 → 로컬·인지 → 상태 머신 → 제어를 시작한다.

```bash
source /opt/ros/humble/setup.zsh
source install/setup.zsh
ros2 launch ifac_bringup simulation_stack.launch.py map_name:=map
```

주요 인자는 `map_name`, `use_sim_time`, `start_obstacle_detector`, `start_control`,
`with_opponent`이다. 현재 gym 브리지는 `/clock`을 발행하지 않으므로 기본값은
`use_sim_time:=false`다. 위치추정에는 시뮬레이터 인터페이스인
`/ego_racecar/odom`, `ego_racecar/base_link`가 자동으로 적용된다. 제어 없이 토픽만
확인하려면 `start_control:=false`를 사용한다.

이 패키지는 토픽을 직접 구독하거나 발행하지 않는다. 실제 메시지 타입과 파라미터는 포함된 각
패키지의 문서를 따른다.
