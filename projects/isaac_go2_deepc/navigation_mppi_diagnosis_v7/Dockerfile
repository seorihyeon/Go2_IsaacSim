FROM isaac-go2-reverse:v6
COPY instrumented /tmp/go2_trace/instrumented
COPY CMakeLists.txt /tmp/go2_trace/CMakeLists.txt
RUN . /opt/ros/jazzy/setup.sh && cmake -S /tmp/go2_trace -B /tmp/go2_trace_build -DCMAKE_INSTALL_PREFIX=/opt/go2_mppi_trace && cmake --build /tmp/go2_trace_build -j2 && cmake --install /tmp/go2_trace_build && cp /opt/go2_mppi_trace/lib/libmppi_controller.so /opt/ros/jazzy/lib/libmppi_controller.so
