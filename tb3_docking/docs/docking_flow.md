# V-마크 도킹 흐름 (현재 구현 기준)

```mermaid
flowchart TD
  subgraph NAV2["Nav2 opennav_docking (docking_server)"]
    A["1. 도킹 요청 수신<br/>DockRobot 액션"] --> B["2. 대기점 이동<br/>테스트 시 생략 navigate_to_staging_pose false"]
    B --> C["3. 도크 pose 보정<br/>getRefinedPose"]
    C --> D["4. 접근 주행<br/>/cmd_vel 출력, max_retries 3회까지 재시도"]
    D --> E["5. 도킹 완료 판정<br/>isDocked / isCharging"]
    E -- 실패 --> B
  end

  subgraph PLUGIN["SimpleChargingDock - Nav2 기본 플러그인"]
    P1["getStagingPose"]
    P2["getRefinedPose"]
    P3["isDocked / isCharging"]
  end

  subgraph MINE["직접 작성한 부분"]
    M1["v_mark_detector_node.py<br/>/v_mark/pose 발행"]
    M2["docking_server.yaml<br/>staging_x_offset, external_detection_*"]
  end

  B -.-> P1
  C -.-> P2
  E -.-> P3
  M1 -.-> P2
  M2 -.-> P1
  M2 -.-> P2
```

- 플러그인: `opennav_docking::SimpleChargingDock` (설치본 `/opt/ros/jazzy/include/opennav_docking/`)
- V-마크 검출 포즈는 `/v_mark/pose`를 launch에서 `/detected_dock_pose`로 리매핑해 받음
- `use_battery_status: false`, `use_stall_detection: false` 설정
