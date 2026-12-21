FROM isaac-go2-navigation:v1
RUN apt-get update -qq && DEBIAN_FRONTEND=noninteractive apt-get install -y -qq --no-install-recommends ros-jazzy-nav2-smac-planner && rm -rf /var/lib/apt/lists/*
ENV ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1
WORKDIR /workspace
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash", "/workspace/start_nav.sh"]
