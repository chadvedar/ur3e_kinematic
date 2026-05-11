start ur driver

roslaunch ur_robot_driver ur3e_bringup.launch robot_ip:=192.168.3.213 kinematics_config:=/home/fibo/catkin_ws/src/ur3e_kinematic/ur3e_calib.yaml

run gui controller

rosrun rqt_joint_trajectory_controller rqt_joint_trajectory_controller

switch controller

rosservice call /controller_manager/switch_controller "start_controllers: ['joint_group_vel_controller']
stop_controllers: ['scaled_pos_joint_traj_controller']
strictness: 0
start_asap: true
timeout: 0.0"

run moveit path planning

roslaunch ur3e_moveit_config moveit_planning_execution.launch

run moveit rviz

roslaunch ur3e_moveit_config moveit_rviz.launch

home position
elbow_joint : pi/2 (1.570794)
shoulder_lift_joint : -pi/2 (-1.570794)
shoulder_pan_joint : pi/2 (1.570794)
wrist_1_joint : -pi (-3.1415926)
wrist_2_joint : -pi/2 (-1.570794)
wrist_3_joint : 0 