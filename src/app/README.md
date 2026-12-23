# Application packages

차량의 주행 기능을 역할별로 묶는다.

- `localization/`: 차량 위치와 TF
- `perception/`: 센서 기반 장애물 검출
- `planning/`: 전역 경로, Frenet 상태, 회피 경로, 상태 선택
- `control/`: 최종 조향·속도 명령과 시뮬레이션 상대차 제어

디렉터리는 소유 영역만 나타낸다. ROS 패키지 이름과 토픽 이름은 기존 값을 유지한다.
