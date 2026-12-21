FROM ros:jazzy-ros-base-noble
RUN apt-get update -qq && DEBIAN_FRONTEND=noninteractive apt-get install -y -qq --no-install-recommends \
    -o Dpkg::Options::=--force-unsafe-io \
    ros-jazzy-nav2-planner ros-jazzy-nav2-navfn-planner \
    ros-jazzy-nav2-controller ros-jazzy-nav2-regulated-pure-pursuit-controller \
    ros-jazzy-nav2-bt-navigator ros-jazzy-nav2-lifecycle-manager \
    ros-jazzy-tf2-ros-py ros-jazzy-rosgraph-msgs python3-numpy python3-yaml \
    && rm -rf /var/lib/apt/lists/*
ENV ROS_DOMAIN_ID=73 ROS_LOCALHOST_ONLY=1
WORKDIR /workspace
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash", "/workspace/start_nav.sh"]
