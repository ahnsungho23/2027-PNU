# Perception

`obstacle_detector`가 LiDAR 입력을 정적 장애물과 상대차로 분류한다. 검출 결과는
`f110_msgs/ObstacleArray`로 발행하며 planning 계층이 소비한다.
