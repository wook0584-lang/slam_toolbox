# Quick Start Guide - SLAM Test

ROS2 Humble 환경에서 5분 안에 SLAM 테스트를 시작하는 가이드입니다.

## 빠른 시작 (3단계)

### 1단계: 환경 변수 설정

```bash
export TURTLEBOT3_MODEL=waffle
```

### 2단계: SLAM 테스트 실행

```bash
ros2 launch slam_test test_slam.launch.py
```

### 3단계: 로봇 조종 (새 터미널)

```bash
export TURTLEBOT3_MODEL=waffle
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## 실행 결과

- **터미널 1**: Gazebo, SLAM Toolbox, RViz가 자동으로 시작됩니다
- **터미널 2**: 키보드로 로봇을 조종할 수 있습니다
- **RViz 창**: 실시간으로 맵이 생성되는 것을 볼 수 있습니다

## 조종 키

| 키 | 동작 |
|----|------|
| `i` | 전진 |
| `k` | 정지 |
| `,` | 후진 |
| `j` | 좌회전 |
| `l` | 우회전 |
| `u` | 좌측 대각선 전진 |
| `o` | 우측 대각선 전진 |
| `m` | 좌측 대각선 후진 |
| `.` | 우측 대각선 후진 |
| `q/z` | 속도 증가/감소 |
| `w/x` | 회전 속도 증가/감소 |

## 팁

### 좋은 맵을 만들려면

1. **천천히 움직이기**: 갑작스러운 움직임은 피하세요
2. **완전한 회전**: 로봇을 천천히 360도 회전시켜 주변을 스캔하세요
3. **모든 영역 탐색**: 모든 복도와 공간을 방문하세요
4. **겹치는 경로**: 같은 장소를 여러 각도에서 방문하면 루프 클로징이 잘 됩니다

### 맵 저장하기

완성된 맵을 저장하려면 (새 터미널):

```bash
ros2 run nav2_map_server map_saver_cli -f ~/factory_map
```

## 다른 실행 옵션

### Gazebo GUI 보기

```bash
ros2 launch slam_test test_slam.launch.py headless:=false
```

### RViz 없이 실행 (서버 환경)

```bash
ros2 launch slam_test test_slam.launch.py start_rviz:=false
```

### 다른 시작 위치

```bash
ros2 launch slam_test test_slam.launch.py x_pose:=5.0 y_pose:=-3.0
```

## 문제 해결

### "TURTLEBOT3_MODEL is not set" 에러

```bash
export TURTLEBOT3_MODEL=waffle
```

### Gazebo가 느리게 시작됨

정상입니다. 첫 실행 시 최대 10초 정도 걸릴 수 있습니다.

### RViz에 맵이 안 보임

로봇을 움직여야 맵이 생성됩니다. 텔레옵을 실행하고 로봇을 조종하세요.

## 다음 단계

자세한 설정과 옵션은 [README.md](README.md)를 참고하세요.

---

즐거운 SLAM 테스트 되세요! 🚀
