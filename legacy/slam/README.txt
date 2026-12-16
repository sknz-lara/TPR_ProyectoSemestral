##Instalar dependencias##

bash
sudo apt install ros-$ROS_DISTRO-slam-toolbox \
                 ros-$ROS_DISTRO-nav2-map-server \
                 ros-$ROS_DISTRO-turtlebot3*



##Compilar y ejecutar##

cd ~/ros2_ws
colcon build --packages-select tb_control --symlink-install
source install/setup.bash
export TURTLEBOT3_MODEL=burger

# Terminal 1: simulación (o bringup del robot real)
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

# Terminal 2: SLAM + tu nodo
ros2 launch tb_control slam.launch.py

# Terminal 3: visualizar (Fixed Frame = map, añade el display "Map")
rviz2

##Guardar el mapa##
ros2 run nav2_map_server map_saver_cli -f ~/mapa