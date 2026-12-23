FROM ros:jazzy
SHELL ["/bin/bash", "-c"]
WORKDIR /ws

COPY . src/ros2-manipulation-cell

# Install only what is needed to build and run, not the test tools.
RUN apt-get update \
  && rosdep update \
  && rosdep install --from-paths src --ignore-src -y \
    -t buildtool -t build -t build_export -t exec \
  && rm -rf /var/lib/apt/lists/*

RUN source /opt/ros/jazzy/setup.bash \
  && colcon build --cmake-args -DBUILD_TESTING=OFF

# Load the workspace before every command. "exec" hands over the process, so
# that "docker stop" reaches the command and not only the shell.
ENTRYPOINT ["/bin/bash", "-c", "source /ws/install/setup.bash && exec \"$@\"", "--"]
CMD ["ros2", "launch", "manip_cell_bringup", "cell.launch.py", "headless:=true", "rviz:=false"]
