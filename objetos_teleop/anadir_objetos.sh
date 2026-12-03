#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
source /teleoperacion/control/install/setup.bash
D="$(cd "$(dirname "$0")" && pwd)"
if ros2 pkg prefix ros_gz_sim >/dev/null 2>&1; then
  ros2 run ros_gz_sim create -world default -name cubo_teleop -file "$D/cubo.sdf" -x 0.52 -y 0.16 -z 0.06
  ros2 run ros_gz_sim create -world default -name esfera_teleop -file "$D/esfera.sdf" -x 0.54 -y -0.16 -z 0.075
elif ros2 pkg prefix gazebo_ros >/dev/null 2>&1; then
  ros2 run gazebo_ros spawn_entity.py -entity cubo_teleop -file "$D/cubo.sdf" -x 0.52 -y 0.16 -z 0.06
  ros2 run gazebo_ros spawn_entity.py -entity esfera_teleop -file "$D/esfera.sdf" -x 0.54 -y -0.16 -z 0.075
else
  echo 'No se encuentra ros_gz_sim ni gazebo_ros. El paquete gen3_ft_sim puede usar una interfaz de spawn propia.' >&2
  exit 2
fi
