#!/bin/bash
~/carla_project/stop.sh
gnome-terminal --title=CARLA -- bash -c "~/carla_project/CARLA_0.9.16/CarlaUE4.sh -prefernvidia; exec bash"
echo "CARLA 켜는 중... 25초 대기"; sleep 25
gnome-terminal --title=STACK -- bash -c "source ~/carla_project/carla_env.sh && ros2 launch task_launch master_launch.py; exec bash"
echo "스택 켜는 중... 20초 대기"; sleep 20
gnome-terminal --title=RVIZ -- bash -c "source ~/carla_project/carla_env.sh && rviz2 -d ~/carla_project/carla_ros2_ws/src/CARLA-ROS2-DataAcquisition/carla_selfdrive.rviz; exec bash"
echo "=== 실행 완료. 이 창은 작업용 ==="
