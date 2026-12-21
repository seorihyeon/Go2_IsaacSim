import os
LANE=int(os.environ.get('GO2_LANE','0'))
assert 0<=LANE<3
BRIDGE_PORT=8914+LANE
ROS_DOMAIN_ID=90+LANE
