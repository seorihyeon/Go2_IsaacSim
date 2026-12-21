"""Protocol-only first-step probe; no native physics or robot commands."""
import json,socket,time
from pathlib import Path
from settings import BRIDGE_PORT
for _ in range(40):
    try:transport=socket.create_connection(('127.0.0.1',BRIDGE_PORT),timeout=1);break
    except OSError:time.sleep(.25)
transport.settimeout(20)
message=dict(type='step',t=.1,observation_id=1,applied=[0.,0.,0.],pose=[1.5,0.,0.],velocity=[0.,0.,0.],scan=[12.]*721,angle_min=-3.141592653589793)
stream=transport.makefile('rwb');stream.write((json.dumps(message)+'\n').encode());stream.flush()
result=stream.readline().decode();print('FIRST_STEP_REPLY',result)
Path('work/wire_probe_reply.txt').write_text(result,encoding='utf-8')
