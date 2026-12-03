source /opt/ros/jazzy/setup.bash; source /teleoperacion/kinova/install/setup.bash; source /teleoperacion/control/install/setup.bash
L=$(ros2 pkg prefix gen3_ft_sim)/share/gen3_ft_sim/launch/gen3_ft_sim.launch.py
sed 's/"gz_args": f"-r {world}"/"gz_args": f"-s -r {world}"/' $L > /tmp/headless.launch.py
ros2 launch /tmp/headless.launch.py robot_type:=gen3 dof:=7 gripper:=robotiq_2f_140 use_force_torque:=true > /tmp/sim.log 2>&1
