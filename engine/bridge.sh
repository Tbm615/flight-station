#!/bin/bash
# Send the drone's camera, depth and lidar from Gazebo to ROS 2. Run while ~/sim.sh is up.
source /opt/ros/jazzy/setup.bash
ALL=$(gz topic -l); A=("/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"); R=()
add() { local t=$1; [ -z "$t" ] && return; A+=("$t@$2[$3"); [ "$t" != "$4" ] && R+=(-r "$t:=$4"); echo "  $4   <- $t"; }
one() { grep -m1 -E "$1" <<<"$ALL"; }
echo "ROS 2 topics:"
add "$(one '^/world/.*/model/x500.*/image$')"       sensor_msgs/msg/Image       gz.msgs.Image            /camera/image_raw
add "$(one '^/world/.*/model/x500.*/camera_info$')" sensor_msgs/msg/CameraInfo  gz.msgs.CameraInfo       /camera/camera_info
add "$(one '^/depth_camera$')"                      sensor_msgs/msg/Image       gz.msgs.Image            /depth/image_raw
add "$(one '^/depth_camera/points$')"               sensor_msgs/msg/PointCloud2 gz.msgs.PointCloudPacked /depth/points
add "$(one '^/world/.*/model/x500.*/scan$')"        sensor_msgs/msg/LaserScan   gz.msgs.LaserScan        /scan
add "$(one '^/world/.*/model/x500.*/scan/points$')" sensor_msgs/msg/PointCloud2 gz.msgs.PointCloudPacked /scan/points
[ ${#A[@]} = 1 ] && echo "  (none: this drone has no camera or lidar, try gz_x500_depth or gz_x500_lidar_2d)"
exec ros2 run ros_gz_bridge parameter_bridge "${A[@]}" --ros-args "${R[@]}"
