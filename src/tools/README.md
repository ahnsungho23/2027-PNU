# Tools

핵심 주행 루프 밖의 계측·운영 보조 패키지를 둔다.

- `lap_referee`: 랩 판정
- `lap_timer`: 랩타임 표시
- `bake_obstacles.py`: Frenet `(s, d)` 위치의 정적 장애물을 ROS map 사본에 굽는 오프라인 도구

앱 패키지는 이 디렉터리의 패키지에 의존하지 않는다.

## 정적 장애물 맵 생성

장애물 위치와 입력·출력 경로는 `obstacles.yaml`에서 수정한다. 저장소 루트에서 실행한다.
기본 6개 배치는 과거 규정 검증 배치를 보존한 것이므로 raceline을 다시 생성했다면 RViz에서
위치를 다시 확인한다.

### 화면에서 클릭해 배치

```bash
cd ~/2026_IFAC
python3 src/tools/obstacle_map_gui.py
```

GUI 조작법은 다음과 같다.

- 마우스 왼쪽 클릭: 클릭 위치를 가장 가까운 raceline의 `(s, d)`로 변환해 장애물 추가
- 마우스 오른쪽 클릭: 커서에서 가장 가까운 장애물 삭제
- `[` / `]` 또는 `-` / `+`: 새로 추가할 장애물 크기 조절
- `U`: 마지막 추가·삭제 취소
- `C`: 장애물 전체 삭제 (`U`로 즉시 복구 가능, `S` 전에는 파일에 반영되지 않음)
- `S`: `obstacles.yaml` 저장 후 `map_obstacles.png/.yaml` 생성
- `Q` 또는 `Esc`: 종료

초록색은 raceline, 파란색은 좌우 트랙 경계, 빨간 사각형은 활성 장애물이다. 트랙 경계 밖을
클릭하면 추가하지 않으며, 장애물 크기 때문에 경계에 걸치는 경우 화면 상태줄에 경고한다.

GUI 설정은 `obstacles.yaml`의 `gui` 블록에서 조정한다.

```bash
python3 src/tools/bake_obstacles.py
```

기본 출력은 다음 두 파일이다. 원본 `map.png`와 `map.yaml`은 수정하지 않는다.

```text
resources/maps/kinematic_localization/map_obstacles.png
resources/maps/kinematic_localization/map_obstacles.yaml
```

기존 출력 파일을 다시 만들 때만 `--force`를 사용한다.

```bash
python3 src/tools/bake_obstacles.py --force
```

다른 파일로 시험하려면 YAML을 수정하지 않고 경로를 덮어쓸 수 있다.

```bash
python3 src/tools/bake_obstacles.py \
  --output-prefix /tmp/map_obstacles
```

생성한 맵을 gym simulator에서 사용하려면
`~/sim_ws/src/f1tenth_gym_ros/config/sim.yaml`의 `map_path`를 확장자 없이 다음처럼 지정하고
gym bridge를 재시작한다.

```yaml
map_path: /home/sungho/2026_IFAC/resources/maps/kinematic_localization/map_obstacles
```

위치추정용 `map.kissmap`과 obstacle detector의 벽 필터 기준맵은 장애물이 없는 원본을 계속
사용한다. 그래야 새 장애물이 정적 벽으로 미리 제거되지 않고 LiDAR 검출 대상으로 남는다.
