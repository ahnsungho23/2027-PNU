# 2026 IFAC F1TENTH

F1TENTH 차량의 위치추정, 전역·로컬 계획, 장애물 인지, 상태 판단, 제어를 포함하는 ROS 2
자율주행 스택이다.

- 대상 환경: ROS 2 Humble
- 런타임 노드: C++
- 시뮬레이터: 별도 워크스페이스의 `f1tenth_gym_ros`
- 공용 메시지: `f110_msgs`와 ROS 2 표준 메시지

## 구조

```text
2026_IFAC/
├── bringup/
│   ├── sim/                       # 시뮬레이션 실행 스크립트와 Terminator 레이아웃
│   └── real/                      # 실차 SSH 실행 스크립트와 운영 설정
├── resources/
│   ├── maps/                      # 패키지와 분리한 원본 맵
│   └── raceline/                  # 생성된 전역 경로 번들(Git 제외)
├── src/
│   ├── ifac_bringup/              # 통합 launch 패키지
│   ├── app/
│   │   ├── localization/          # kinematic_localization
│   │   ├── perception/            # obstacle_detector
│   │   ├── planning/              # global/local planning, state machine, 경로 생성기
│   │   └── control/               # f1tenth_control, new_map_con
│   ├── rte/                       # f110_msgs 공용 인터페이스
│   └── tools/                     # lap_referee, lap_timer
├── third_party/                   # 외부 소스·라이브러리
├── install_scripts/               # Humble 개발 환경 설치 도구
└── docs/                          # 가이드·보고서·연구 결과
```

세부 소유권과 의존 방향은 [구조 가이드](docs/guide/structure.md)를 참고한다.

## 주요 패키지

| 패키지 | 위치 | 역할 |
|---|---|---|
| `kinematic_localization` | `src/app/localization/` | Kinematic-ICP 위치추정, `/pf/pose/odom`, TF, `/map` |
| `obstacle_detector` | `src/app/perception/` | 정적 장애물·상대차 검출 |
| `global_planning` | `src/app/planning/` | `/global_waypoints`, Frenet odometry |
| `local_planning` | `src/app/planning/` | 정적 장애물 회피 경로 |
| `state_machine` | `src/app/planning/` | 주행 상태와 `/local_waypoints` 선택 |
| `f1tenth_control` | `src/app/control/` | 조향·속도 제어와 `/drive` 전달 |
| `new_map_con` | `src/app/control/` | 시뮬레이션 상대차와 레거시 컨트롤러 |
| `f110_msgs` | `src/rte/` | 공용 메시지 정의 |
| `lap_referee`, `lap_timer` | `src/tools/` | 랩 판정과 계측 |

## 빌드

의존성 설치가 필요하면 먼저 다음 스크립트를 실행한다.

```bash
./install_scripts/install_humble_dependencies.sh
```

ROS 워크스페이스는 Humble에서 빌드한다.

```bash
cd ~/2026_IFAC
source /opt/ros/humble/setup.zsh
colcon build --symlink-install
source install/setup.zsh
```

오프라인 경로 생성기는 ROS 패키지가 아니므로 별도로 빌드한다.

```bash
cmake -S src/app/planning/offline_trajectory_generator \
  -B src/app/planning/offline_trajectory_generator/build \
  -DCMAKE_BUILD_TYPE=Release
cmake --build src/app/planning/offline_trajectory_generator/build
```

## 전역 경로 생성

전역 경로는 런타임 노드가 즉석에서 만들지 않는다. 오프라인 생성기가 맵을 읽어
`resources/raceline/<map_name>/global_waypoints.json`을 만들고, `global_planning`이 시작할 때
그 파일을 한 번 읽는다.

```bash
src/app/planning/offline_trajectory_generator/bin/generate_global_trajectory \
  --map-yaml resources/maps/kinematic_localization/map.yaml \
  --output-dir resources/raceline/map \
  --velocity-limits-csv \
    src/app/planning/offline_trajectory_generator/config/velocity_limits.csv
```

맵을 바꾸거나 경로 파일을 교체한 뒤에는 `global_planning`을 재시작한다.

## 시뮬레이션 실행

먼저 별도 워크스페이스에서 `f1tenth_gym_ros`를 실행하고 맵을 같은 트랙으로 맞춘다. 이후 둘 중
한 방법을 사용한다.

```bash
# Terminator 6분할 기본 스택
./bringup/sim/open_sim.sh

# 상대차 포함 8분할
./bringup/sim/open_sim.sh --opp
```

또는 외부 gym 브리지를 띄운 뒤 통합 launch를 사용한다.

```bash
source /opt/ros/humble/setup.zsh
source install/setup.zsh
ros2 launch ifac_bringup simulation_stack.launch.py map_name:=map
```

제어 없이 토픽만 검증하려면 `start_control:=false`를 추가한다. 자세한 수동 실행 순서는
[시뮬레이션 가이드](bringup/sim/README.md), 실차 실행은 [실차 가이드](bringup/real/README.md)를
참고한다.

## 데이터 규칙

- 위치추정 원본 맵: `resources/maps/kinematic_localization/`
- `new_map_con` 원본 맵·CSV: `resources/maps/new_map_con/`
- 생성된 전역 경로: `resources/raceline/<map_name>/`
- `third_party/`: 여러 패키지가 사용하거나 외부 프로젝트에서 들여온 소스
- 패키지 하나에서만 쓰는 외부 코드는 해당 패키지의 `vendor/` 또는 `third_party/`

과거 Jazzy 포팅 결과는 현재 실행 지침이 아니라 역사 기록으로
[별도 보존](docs/reports/jazzy_port_validation.md)한다.
