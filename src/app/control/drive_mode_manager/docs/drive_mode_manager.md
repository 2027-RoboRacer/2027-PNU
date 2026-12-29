# drive_mode_manager

## 1. 목적

순정 `f1tenth_stack`에 없는 A(자율) / B(비상정지) / X(수동) 전환을 추가합니다.

## 2. 동작 원리

- 시작하면 `estop`입니다. **X → `manual` → A → `autonomous`** 순서로만 자율에 들어갑니다.
- 어느 상태에서든 B를 누르면 `estop`입니다. X를 눌러야 풀립니다.
- `/joy`가 `joy_timeout_sec` 넘게 끊기면 `estop`이 되고, 다시 연결돼도 저절로 풀리지 않습니다.
- 선택된 명령이 `command_timeout_sec` 넘게 끊기면 속도 0을 보냅니다.
- `estop` 중에는 속도 명령을 끊고 제동 전류만 보냅니다.

⚠️ 무선 수신기는 꽂혀 있고 패드만 꺼진 경우 `/joy`가 계속 나올 수 있어 감지하지 못할 수 있습니다.

## 3. 토픽

| 방향 | 토픽 | 타입 |
|---|---|---|
| 구독 | `/joy` | `sensor_msgs/Joy` |
| 구독 | `/teleop`, `/drive` | `ackermann_msgs/AckermannDriveStamped` |
| 발행 | `/drive_gated` | `ackermann_msgs/AckermannDriveStamped` |
| 발행 | `/commands/motor/brake` | `std_msgs/Float64` |
| 발행 | `/drive_mode` | `std_msgs/String` |

## 4. 파라미터

`config/drive_mode_manager.yaml`에 있습니다. 버튼 번호는 `/joy`로 확인한 값으로 맞추십시오.
`config/mux.yaml`은 순정 mux 입력을 `/drive_gated` 하나로 바꿉니다.

## 5. 실행

`f110`을 끄고 대신 실행합니다. 둘을 같이 켜지 마십시오.

```bash
ros2 launch drive_mode_manager bringup_with_modes.launch.py
```
