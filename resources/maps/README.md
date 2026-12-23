# Maps

원본 맵을 소유 패키지별 디렉터리에 보관한다.

- `kinematic_localization/`: `.kissmap`, 점유격자 YAML·이미지, 벽 필터용 렌더
- `new_map_con/`: 레거시 컨트롤러와 상대차 도구용 CSV·점유격자
- `monte_carlo_localization/`: 제거된 MCL 패키지에서 보존한 과거 맵

`kinematic_localization`과 `new_map_con`은 필요한 파일을 빌드 시 자신의 package share에 설치한다.
