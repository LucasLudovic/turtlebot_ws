set shell := ["bash", "-c"]

own_pkgs := "turtlebot_bringup turtlebot_description turtlebot_grasp turtlebot_planner"

default:
    @just --list

build *pkgs:
    source ~/ros2_ws/install/setup.bash && colcon build --symlink-install \
        {{ if pkgs == "" { "" } else { "--packages-select " + pkgs } }} \
        --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
    @ln -sf build/compile_commands.json .

build-own: (build own_pkgs)

clean:
    rm -rf build install log compile_commands.json

clean-own:
    for p in {{own_pkgs}}; do rm -rf build/$p install/$p; done

run pkg exe *args:
    source install/setup.bash && ros2 run {{pkg}} {{exe}} {{args}}

sim:
    source install/setup.bash && ros2 launch turtlebot_bringup simulation.launch.py

robot x y:
    source install/setup.bash && FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ros2 launch turtlebot_bringup robot.launch.py search_x:={{x}} search_y:={{y}}
