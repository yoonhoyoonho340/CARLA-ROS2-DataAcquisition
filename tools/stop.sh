#!/bin/bash
pkill -9 -f CarlaUE4; pkill -f ros2; pkill -f rviz2; pkill -f carla_ros; pkill -f traffic_autopilot
sleep 3
echo "=== 전부 정리 완료 ==="
