# Raceline bundles

`offline_trajectory_generator`가 다음 위치에 맵별 결과를 만든다.

```text
resources/raceline/<map_name>/
├── global_waypoints.json
├── global_waypoints.csv
├── centerline.csv
└── metadata.json
```

`global_planning`은 기동할 때 같은 디렉터리의 `global_waypoints.json`을 읽는다. 생성물은 크기가
커지고 맵마다 달라질 수 있어 Git에서 제외하며 이 README만 추적한다.
