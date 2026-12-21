FROM isaac-go2-mppi:v5
COPY critic /tmp/go2_goal_motion
RUN . /opt/ros/jazzy/setup.sh && cmake -S /tmp/go2_goal_motion -B /tmp/go2_build -DCMAKE_INSTALL_PREFIX=/opt/go2_goal_motion && cmake --build /tmp/go2_build -j2 && cmake --install /tmp/go2_build
