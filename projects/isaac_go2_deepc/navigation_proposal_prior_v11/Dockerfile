FROM isaac-go2-command:v10
COPY instrumented /tmp/go2_sync/instrumented
COPY CMakeLists.txt /tmp/go2_sync/CMakeLists.txt
RUN . /opt/ros/jazzy/setup.sh && cmake -S /tmp/go2_sync -B /tmp/go2_sync_build -DCMAKE_INSTALL_PREFIX=/opt/go2_mppi_sync && cmake --build /tmp/go2_sync_build -j2 && cmake --install /tmp/go2_sync_build && cp /opt/go2_mppi_sync/lib/libmppi_controller.so /opt/ros/jazzy/lib/libmppi_controller.so
