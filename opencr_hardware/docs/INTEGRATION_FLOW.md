# OpenCR ↔ ros2_control 연동 흐름

이 문서는 `opencr_hardware`(SBC 측 ros2_control 하드웨어 인터페이스)와 OpenCR 펌웨어(`opencr_tb3_fw_v6`)의 연동 구조를 정리한다.

## 1. 구성 요소

```
[조이스틱] ──▶ custom_joy_teleop_v2.py
                 │  /diff_drive_controller/cmd_vel  (TwistStamped, 50Hz)
                 │  /opencr/estop                    (Bool, 상태 변경 시)
                 │  /opencr/buzzer                   (UInt16MultiArray [Hz, ms])
                 ▼
[controller_manager] (ros2_control_node, update_rate 100Hz)
   ├─ diff_drive_controller  : TwistStamped → 좌/우 바퀴 속도 [rad/s]
   ├─ joint_state_broadcaster: 바퀴 position/velocity → /joint_states
   └─ OpenCRHardwareInterface (opencr_hardware 플러그인)
        read()  : 상태 패킷 수신 → 조인트 상태 + 토픽 발행
        write() : 명령 패킷 송신 ← 조인트 명령 + 플래그
          │  USB CDC 시리얼 (/dev/ttyOpenCR, 1 Mbps 표기, 실제 속도는 USB)
          ▼
[OpenCR MCU] 펌웨어 (5단계 FSM: BOOT → IDLE → RUN → STOP / FAULT)
   └─ RS-485 (Dynamixel Protocol 2.0, 1 Mbps)
        └─ 모터 ID 1(좌), 2(우)  — velocity mode
```

## 2. 토픽 · 서비스 · 파라미터

| 방향 | 이름 | 타입 | 설명 |
|---|---|---|---|
| 입력 | `/diff_drive_controller/cmd_vel` | `geometry_msgs/TwistStamped` | 조이스틱 속도 명령 (컨트롤러가 구독) |
| 입력 | `/opencr/estop` | `std_msgs/Bool` | 비상 정지. true이면 STOP 전이 |
| 입력 | `/opencr/buzzer` | `std_msgs/UInt16MultiArray` | `[주파수 Hz, 지속 ms]` |
| 입력 | `/opencr/calibrate_imu` | `std_srvs/Trigger` | IMU 영점 재보정 (정지 시에만 성공) |
| 입력 | `/opencr/clear_fault` | `std_srvs/Trigger` | FAULT 해제 요청 |
| 출력 | `/joint_states` | `sensor_msgs/JointState` | joint_state_broadcaster |
| 출력 | `/diff_drive_controller/odom` | `nav_msgs/Odometry` | 바퀴 오도메트리 |
| 출력 | `/imu/data_raw` | `sensor_msgs/Imu` | frame `imu_link` |
| 출력 | `/battery_status` | `sensor_msgs/BatteryState` | 3S LiPo 11.0~12.6 V 기준 잔량 |
| 출력 | `/opencr/state_flags` | `std_msgs/UInt32` | 펌웨어 상태 비트 (`STATE_FLAG_*`) |
| 출력 | `/opencr/motor_temperature` | `std_msgs/UInt8MultiArray` | `[좌, 우]` °C |
| 출력 | `/opencr/motor_error` | `std_msgs/UInt8MultiArray` | `[좌, 우]` HW 에러 레지스터 |
| 출력 | `/opencr/loop_time_us` | `std_msgs/UInt16` | 펌웨어 루프 소요 시간 |
| 출력 | `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 종합 진단 |

URDF 파라미터 (`tb3_description/urdf/ros2_control.xacro`)
- `usb_port` = `/dev/ttyOpenCR` (udev 심볼릭 링크)
- 두 바퀴 `command_interface velocity` `max = 6.0` → 명령 상한으로 사용

## 3. 패킷 규격 (SBC ↔ OpenCR)

모든 멀티바이트 필드는 리틀엔디언, `#pragma pack(1)`, CRC16-CCITT(초기값 0xFFFF)는 버전 바이트부터 CRC 직전까지 계산한다.

**명령 패킷 SBC → OpenCR (21 B)**

| 오프셋 | 필드 | 타입 | 비고 |
|---|---|---|---|
| 0–1 | header | `FF FE` | 동기화 |
| 2 | version | u8 | `0x05` |
| 3 | type | u8 | `0x01` |
| 4–5 | sequence | u16 | 송신 카운터 (펌웨어는 int16 차이로 역전 판정) |
| 6–9 | left_vel_cmd | f32 | rad/s |
| 10–13 | right_vel_cmd | f32 | rad/s |
| 14 | flags | u8 | 아래 표 |
| 15–16 | buzzer_freq | u16 | 0이면 무음 |
| 17–18 | buzzer_ms | u16 | |
| 19–20 | crc16 | u16 | |

플래그 비트: `0x01` ENABLE_MOTION · `0x02` EMERGENCY_STOP · `0x04` CLEAR_FAULT · `0x08` CALIB_IMU

**상태 패킷 OpenCR → SBC (95 B)** — 주의: 예전 주석의 97 B는 잘못된 값이다. `sizeof` 기준 95 B.

| 필드 | 타입 | 단위 / 비고 |
|---|---|---|
| header, version, type, sequence | 2+1+1+2 | type = `0x02` |
| stamp_ms | u32 | 펌웨어 부팅 후 ms (재부팅 감지에 사용) |
| left_pos, right_pos | f32 | rad, 누적값 |
| left_vel, right_vel | f32 | rad/s |
| imu_quat[4] | f32 | `{x, y, z, w}` (펌웨어에서 재정렬) |
| imu_gyro[3], imu_accel[3], imu_gyro_bias[3] | f32 | rad/s, m/s², rad/s |
| imu_valid | u8 | IMU 연결 여부 |
| battery_voltage | f32 | V |
| state_flags | u32 | 아래 표 |
| left_temp, right_temp, left_error, right_error | u8 | |
| loop_time_us | u16 | |
| crc16 | u16 | |

상태 플래그 (`state_flags`): FSM 상태 비트 BOOT(0) IDLE(1) RUN(2) STOP(3) FAULT(4), 진단 비트 CALIBRATING(5) COMM_TIMEOUT(6) IMU_FAULT(7) POWER_FAULT(8, <11.0V) POWER_WARN(9, <11.5V) MOTOR_FAULT(10) DXL_COMM_FAULT(11) DXL_READY(12) IMU_VALID(13) MOTION_ENABLED(14) OVERHEAT(15, 현재 미사용).

## 4. 펌웨어 FSM과 호스트 플래그의 대응

| 상태 | 진입 조건 (대표) | 모터 | 호스트 측 의미 |
|---|---|---|---|
| BOOT | 부팅, 또는 IDLE에서 CALIB / 버튼 | 토크 OFF | IMU 영점 2초 수집 후 IDLE |
| IDLE | BOOT 완료, RUN에서 ENABLE 해제, STOP 종료 | 토크 OFF | ENABLE이 오면 RUN |
| RUN | IDLE에서 ENABLE_MOTION | 토크 ON, 속도 명령 적용 | 정상 주행 |
| STOP | RUN/IDLE에서 E-STOP 플래그 | 0 rad/s 목표로 0.3 s 제동 후 IDLE | 토픽 `/opencr/estop` 해제 전까지 반복 |
| FAULT | 저전압, 모터 HW 에러, DXL 워치독, 통신 두절(RUN 중 500 ms) | 토크 OFF(coast) | CLEAR_FAULT 또는 조건 해소 후 IDLE |

## 5. 시퀀스

### 5.1 기동
1. `ros2_control_node` 시작 → `OpenCRHardwareInterface::on_init` : 포트 이름, 관절 2개 검증, 바퀴 속도 상한 읽기
2. `on_configure` : `/dev/ttyOpenCR` 오픈, 서비스/구독/퍼블리셔 생성
3. spawner가 `joint_state_broadcaster` → `diff_drive_controller` 순으로 활성화
4. `on_activate` : 승인 플래그 무장(`enabled_`), 시작 부저 트리거, CLEAR_FAULT 1회 요청
5. 첫 `read()` : 유효 상태 패킷을 받으면 엔코더 영점 오프셋 설정
6. 펌웨어 BOOT → (자이로 EEPROM 유효 시) 1초 부저 후 IDLE. 무효면 2초 보정 후 IDLE

### 5.2 정상 주행 (100 Hz 루프)
```
cmd_vel(TwistStamped) → diff_drive → command[v_L, v_R]
  ↓ write()
  sanitize(NaN→0, clamp ±max) → flags = ENABLE_MOTION (+부저)
  ↓ 명령 패킷 21 B
  OpenCR: seq 검사 → current_cmd 갱신 → RUN → Dynamixel SyncWrite(주소 104, 목표 속도)
  ↓ 상태 패킷 95 B (100 Hz)
read() ← SyncRead(주소 128/132: 속도, 위치)
  → left_pos/vel, right_pos/vel → joint state → diff_drive 오도메트리
```

### 5.3 비상 정지
- 조이스틱 RB 토글 → `/opencr/estop` true → `write()`가 ESTOP 플래그 송신 (ENABLE 미송신)
- 펌웨어: RUN/IDLE → STOP (0.3 s 제동) → IDLE. 해제 후 ENABLE이 오면 다시 RUN

### 5.4 통신 두절 / 종료
- 종료(`on_deactivate`): `enabled_=false` → 0 rad/s, 플래그 NONE 송신 → 포트 닫기. 펌웨어는 IDLE로 복귀
- SBC 단절 시: 펌웨어가 500 ms 후 RUN → FAULT, 토크 OFF
- 시리얼 끊김: `read()`가 1초 간격으로 재오픈 시도. 200 ms 이상 상태 패킷이 없으면 경고 로그

### 5.5 IMU 영점 재보정
- `/opencr/calibrate_imu` → 주행 중이면 `success=false`로 거부, 정지 상태면 다음 `write()`에 CALIB 플래그
- 펌웨어 IDLE → BOOT → 2초 수집 → EEPROM 저장 → IDLE

## 6. 이번 수정으로 바뀐 점 (SBC 측)

| 항목 | 이전 | 현재 |
|---|---|---|
| ENABLE_MOTION | 속도 명령이 0이 아닐 때만 송신 → 정지할 때마다 토크가 끊김 | 컨트롤러 활성 동안 계속 송신 |
| CLEAR_FAULT | 0→이동 엣지마다 자동 송신 (모터 HW 오류까지 지워짐) | 활성화 시 1회 + `/opencr/clear_fault` 서비스만 |
| 속도 명령 | NaN/Inf/상한 초과를 그대로 송신 | NaN→0, URDF max로 clamp |
| 캘리브레이션 서비스 | 주행 중에도 성공 응답 후 무시 | 주행 중이면 실패 응답 |
| 엔코더 영점 | 컨트롤러 재활성화마다 0으로 재설정 → 오도메트리 점프 | 최초 수신 및 펌웨어 재부팅(stamp_ms 역행) 시에만 설정 |
| IMU 공분산 | 0 (EKF가 완벽한 측정으로 취급) | 방향 unknown(-1), 자이로/가속도 대각 추정치 |
| 상태 패킷 두절 | 로그 없음 | 200 ms 이상 두절 시 경고 |
| 쓰기 실패 | 조용히 포트 닫기 | 로그 출력 후 포트 닫기 |
| 빌드 | Boost 미선언 | `find_package(Boost)`, `<depend>boost</depend>` |
| 문서 | 상태 패킷 97 B | 95 B |

## 7. 펌웨어 쪽에 남은 항목 (SBC에서 해결 불가)

1. **시퀀스 리셋 문제**: 펌웨어는 `last_cmd_sequence`보다 작은 시퀀스를 버린다. SBC 재시작 또는 컨트롤러 재활성화로 송신 시퀀스가 0부터 시작하면, 펌웨어가 다시 큰 값을 받을 때까지 주행 명령이 무시된다.
   - 권장: `comm_timeout` 상태에서는 시퀀스 검사 생략, 또는 큰 역행을 리셋으로 판정.
2. **DXL 미연결 부팅 시 IDLE 고착**: `dxl_ready=false`이면 ENABLE이 무시되고 복구 경로가 없다. IDLE에서도 `recover_dynamixel()` 호출 필요.
3. **통신 두절 시 coast**: RUN → FAULT에서 바로 토크가 꺼져 자유 회전한다. STOP 경유 제동을 고려.
4. **가속 프로파일 미설정**: Profile Acceleration(주소 108)을 설정하지 않아 목표 속도가 계단으로 바뀐다. "0.3 s 완충 감속" 주석과 실제 동작이 다르다.
5. **속도 명령 검증 부재**: 펌웨어도 NaN/상한 검사가 없다(SBC에서 보정하지만 방어 중복 필요).
6. **Serial.write 블로킹**: USB CDC가 막히면 메인 루프 전체가 멈춘다.
7. **IMU 단위 검증**: 가속도 스케일 `1/16384 g` 가정, 자이로 단위(deg/s) 가정을 IMU 라이브러리 기준으로 확인해야 한다.
8. **상태 플래그**: `DXL_COMM_FAULT`는 FAULT에서만 세팅된다. IDLE에서 원인 표시가 안 된다.
9. **프로토콜 중복 관리**: `tb3_protocol_v6.hpp`가 펌웨어와 ROS 패키지에 복사되어 있다. 코드 동일, 주석만 다르다. 한쪽을 수정할 때 반드시 다른 쪽도 맞출 것.

## 8. 검증 방법

```bash
# 빌드 (ROS 2 Jazzy)
cd ~/MyWorkspace/200_Development/210_ROS2JAZZY/tb3_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select opencr_hardware tb3_control

# 실행
ros2 launch tb3_control tb3_control.launch.py use_rviz:=false

# 상태 확인
ros2 control list_hardware_interfaces
ros2 topic echo /opencr/state_flags
ros2 service call /opencr/clear_fault std_srvs/srv/Trigger
```
