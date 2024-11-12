#!/bin/bash

PACKAGE_NAME="tiago_manipulation"

MODEL_RELATIVE_PATH="/models/green_ball/model.sdf"

PACKAGE_PATH=$(rospack find $PACKAGE_NAME)

MODEL_FILE="${PACKAGE_PATH}${MODEL_RELATIVE_PATH}"

echo " "
echo "Starting set up procedure ..."
echo " "

x=0.7
y=-0.2
z=0.6
roll=1.57 # na boki
pitch=0 # gora dol (plus od siebie pilka)
yaw=0 # rotacja

sleep 2

rosrun tiago_manipulation plan_arm_ik $x $y $z $roll $pitch $yaw

echo "Waiting for setting up to end"

while rosnode list | grep plan_arm_ik; 
do
    echo "Waiting for set up end..."
done
echo "Homing over ... launching playing sequence"

# sleep 3

# rosrun tiago_manipulation control_node &

# until rosnode list | grep -q control_node
# do
#   echo "Waiting for control_node to run ..."
#   sleep 1
# done

# sleep 1

# # rosrun tiago_manipulation look_at &

# # until rosnode list | grep -q look_at
# # do
# #   echo "Waiting for look_at to run ..."
# # done

# # sleep 1

# # rosrun tiago_manipulation track_sequential &

# # until rosnode list | grep -q track_sequential
# # do
# #   echo "Waiting for track_sequential to run ..."
# # done

# # sleep 1

# echo "Control node running ... launching estimation sequence"

# rosrun tiago_manipulation kalman_estimation &

# sleep 1

# echo "Control_node running ..."
# rosrun gazebo_ros spawn_model -file $MODEL_FILE -sdf -model ball -x 0.9 -y -0.2 -z 0.95
# echo "Added ball model ..."

# # rosrun tiago_manipulation robot_recorder &
# # rosrun tiago_manipulation ball_recorder &

# #rosrun tiago_manipulation look_at &

