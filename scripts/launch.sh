#!/usr/bin/env bash

PROJECT="$HOME/Desktop/ws/drone_landing_sim"
WORLD="$PROJECT/worlds/landing_world.sdf"
IMAGE_TOPIC="/world/landing_world/model/iris_landing/link/camera_link/sensor/camera/image"
ROS="source /opt/ros/jazzy/setup.bash"
VENV="source $HOME/venv-landing/bin/activate"
SESSION="landing"

tmux kill-session -t $SESSION 2>/dev/null
tmux new-session -d -s $SESSION -n gazebo

#gazebo
tmux send-keys -t $SESSION:gazebo "$ROS; gz sim -v4 -r $WORLD" C-m

# ardupilot sitl
tmux new-window -t $SESSION -n sitl
tmux send-keys -t $SESSION:sitl "sleep 12; cd $HOME/Desktop/ws/ardupilot/ArduCopter && sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console --map \
--out=udp:127.0.0.1:14551 --out=udp:127.0.0.1:14552 --out=udp:127.0.0.1:14553" C-m

# ros gazebo bridge for image
tmux new-window -t $SESSION -n bridge
tmux send-keys -t $SESSION:bridge "$ROS; ros2 run ros_gz_bridge parameter_bridge \"$IMAGE_TOPIC@sensor_msgs/msg/Image[gz.msgs.Image\"" C-m

# marker detector
tmux new-window -t $SESSION -n detector
tmux send-keys -t $SESSION:detector "$ROS; $VENV; cd $PROJECT;  python3 src/detect_marker.py" C-m


# landing controller
tmux new-window -t $SESSION -n controller
tmux send-keys -t $SESSION:controller "$ROS; $VENV; cd $PROJECT" C-m
tmux send-keys -t $SESSION:controller "python3 src/landing_controller.py"   

# landingroller
tmux new-window -t $SESSION -n landing_logger
tmux send-keys -t $SESSION:landing_logger "$ROS; $VENV; cd $PROJECT; python3 src/landing_logger.py" C-m

tmux select-window -t $SESSION:sitl
tmux attach -t $SESSION