#!/usr/bin/env bash
# 시뮬레이션 관련 프로세스를 모두 정리한다.
# `pkill -f "ros2 launch"` 만으로는 자식(gz, bridge, relay, RSP)이 고아로 남아 중복 스택이 쌓이므로 이 스크립트를 사용한다.
for pat in "[r]os2 launch tb3_gazebo" "[p]arameter_bridge" "[c]md_vel_stamper" "[r]obot_state_publisher" \
           "[g]z sim" "[c]reate" "[s]pawner" "[r]os2_control_node" "[r]viz2/rviz2"; do
  pkill -f "$pat" 2>/dev/null
done
sleep 3
for pat in "[p]arameter_bridge" "[c]md_vel_stamper" "[g]z sim" "[r]obot_state_publisher" "[r]viz2/rviz2"; do
  pkill -9 -f "$pat" 2>/dev/null
done
left=$(ps -eo args | grep -cE "[p]arameter_bridge|[c]md_vel_stamper|[g]z sim|[r]obot_state_publisher|[r]viz2/rviz2")
echo "remaining simulation processes: ${left}"
