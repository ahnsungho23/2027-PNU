# 저장소 구조

이 저장소는 A1 Challenge 저장소의 계층을 참고하되, 현재 IFAC 스택에 필요한 영역만 둔다.
패키지 이름과 ROS 토픽은 디렉터리 이동과 무관하게 유지한다.

```text
2026_IFAC/
├── bringup/                 # 시뮬레이션·실차 실행 스크립트
├── resources/               # 맵과 생성된 레이스라인
├── src/
│   ├── ifac_bringup/        # 여러 패키지를 묶는 launch 패키지
│   ├── app/                 # localization/perception/planning/control
│   ├── rte/                 # 패키지 사이 공용 메시지
│   └── tools/               # 주행 필수 경로 밖의 계측·보조 도구
├── third_party/             # 외부 소스와 vendored 라이브러리
├── install_scripts/         # 개발 환경 설치 도구
└── docs/                    # 공통 가이드·보고서·연구 결과
```

## 의존 방향

- `src/app`의 런타임 패키지는 `src/rte/f110_msgs`와 ROS 표준 메시지를 사용한다.
- `src/tools`는 앱 패키지를 사용할 수 있지만 앱 패키지는 도구에 의존하지 않는다.
- 한 패키지에서만 쓰는 외부 코드는 그 패키지 안의 `vendor/` 또는 `third_party/`에 둔다.
- 여러 패키지가 함께 쓰는 외부 소스는 저장소 루트 `third_party/`에 둔다.
- 맵과 생성 경로는 소스 코드와 분리해 각각 `resources/maps`, `resources/raceline`에 둔다.

## 변경 원칙

새 기능은 역할에 맞는 기존 영역에 넣는다. 빈 계층을 미리 만들거나 패키지 이름을 디렉터리
이름에 맞춰 바꾸지 않는다. 구조 변경과 ROS 인터페이스 변경은 서로 다른 작업으로 진행한다.
