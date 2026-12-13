colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source /opt/ros/humble/setup.bash
source install/setup.bash
clion . &
