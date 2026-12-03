# Source this in any terminal that talks to the MuJoCo sim:  source sim_env.sh
# Sets up ROS Jazzy + this workspace, and the DDS settings the sim launch uses.
WS="$HOME/g1-mujoco-ros2-nav-sim-G1-MuJoCo-ROS2-"

source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"

export ROS_DOMAIN_ID=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$WS/src/mujuco_sim/config/cyclonedds_lo.xml"
