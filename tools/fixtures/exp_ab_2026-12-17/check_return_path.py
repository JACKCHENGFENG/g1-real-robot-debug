import json, math, time
import numpy as np
import rclpy
from rclpy.node import Node
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetStateValidity
from g1_moveit.trajectory import URDF_JOINT_NAMES

cur=np.array([-0.24146,-0.67544,0.56770,0.41336,0.74487,0.38346,-0.86911])
rest=np.array([0.29013,-0.20965,0.03082,0.98375,-0.10617,0.04828,-0.00131])
pose=json.load(open('tools/fixtures/current_pose.json'))['q']
hands=json.load(open('tools/fixtures/current_hands.json'))
hand_names=['thumb_0','thumb_1','thumb_2','middle_0','middle_1','index_0','index_1']
names=list(URDF_JOINT_NAMES)+[f'{side}_hand_{f}_joint' for side in ('left','right') for f in hand_names]
vals=list(pose)+[float(v) for side in ('left','right') for v in hands[side]]
rclpy.init()
node=Node('check_return_path')
client=node.create_client(GetStateValidity,'/check_state_validity')
if not client.wait_for_service(timeout_sec=10):
    raise SystemExit('validity service unavailable')
bad=[]
for i,t in enumerate(np.linspace(0,1,41)):
    arm=cur*(1-t)+rest*t
    positions=vals.copy()
    for name,value in zip(URDF_JOINT_NAMES[22:29],arm):
        positions[names.index(name)]=float(value)
    req=GetStateValidity.Request(); rs=RobotState(); rs.is_diff=False
    rs.joint_state.name=names; rs.joint_state.position=positions
    req.robot_state=rs
    fut=client.call_async(req); rclpy.spin_until_future_complete(node,fut,timeout_sec=10)
    res=fut.result()
    if res is None:
        print(i,round(float(t),2),'NO RESULT'); bad.append(i); continue
    if not res.valid:
        c=[f'{x.contact_body_1}x{x.contact_body_2} {x.depth*1000:.1f}mm' for x in res.contacts]
        print(i,round(float(t),2),'INVALID',c); bad.append(i)
print('checked 41; invalid', bad)
node.destroy_node(); rclpy.try_shutdown()
