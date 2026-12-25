"""G1 reach-to-table: extend along +X first, then slide in Y over the table."""
import sys, math
from pathlib import Path
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'tools'))
sys.path.insert(0, str(ROOT / 'src'))
import numpy as np, mujoco
from PIL import Image
import mujoco_bottle as mb, ik

OUT=Path('/tmp/g1_mujoco/frames4'); OUT.mkdir(parents=True, exist_ok=True)
m,d,sd,base,quat=mb.build_scene()
pose=ik.load_pose(); mb.reset(m,d,pose,base,quat)
target,R=mb.grasp_pose(sd,base)
ARM=list(ik.ARM_JOINTS['right'])
q_rest=np.array([pose[a] for a in ARM],float)
RIGHT_REST=np.array(mb.load_hands()['right'],float)

# 路径点：先沿 +X 前伸(y 保持身体右侧 -0.223)，到桌子上方后再横移 y 到瓶子
WPS=[
 ('lift',     np.array([0.12, -0.223, 0.06])),
 ('reach_x1', np.array([0.24, -0.223, 0.10])),
 ('reach_x2', np.array([0.38, -0.223, 0.11])),
 ('slide_y1', np.array([0.405,-0.15,  0.11])),
 ('slide_y2', np.array([0.405,-0.055, 0.11])),
 ('descend',  np.array([0.405,-0.055, 0.095])),
]
seed=dict(pose); QS=[q_rest]
for name,p in WPS:
    q,pe,re=ik.multi_start(m,d,p,R,'right',seeds=16,seed_pose=seed)
    if pe>1e-3: raise SystemExit(f'IK fail {name}: {pe*1000:.1f}mm')
    QS.append(q); seed={n:float(v) for n,v in zip(ARM,q)}

def smooth(u):
    u=min(1.0,max(0.0,u)); return u*u*(3-2*u)
def lerp(a,b,u): return a+(b-a)*u

# 时间轴：rest(0.8) 抬(0.8) 前伸X(1.4) 横移Y(1.2) 下降(1.0) 停留(1.2) 原路收回(2.6)
stages=[
 (0.0,0.8,0,0),(0.8,1.6,0,1),(1.6,3.0,1,3),(3.0,4.2,3,5),
 (4.2,5.2,5,6),(5.2,6.4,6,6),(6.4,9.0,6,0)
]
T_END=9.0; FPS=20; N=int(T_END*FPS)
cam=mujoco.MjvCamera(); mujoco.mjv_defaultCamera(cam)
cam.type=mujoco.mjtCamera.mjCAMERA_FREE
cam.azimuth=112.0; cam.elevation=-5.0; cam.distance=1.5
cam.lookat[:]=[0.28,-0.03,-0.08]
r=mujoco.Renderer(m,height=700,width=760)

def pose_at(t):
    for t0,t1,i0,i1 in stages:
        if t<t1: return lerp(QS[i0],QS[i1],smooth((t-t0)/(t1-t0)))
    return q_rest

def bg_swap(px):
    arr=np.asarray(px).copy(); lum=arr.max(axis=2)
    arr[lum<8]=[242,244,248]
    return Image.fromarray(arr)

print(f'frames={N}')
for i in range(N):
    t=i/FPS; q=pose_at(t)
    # 张手：前伸开始张开，触桌保持，收回时闭合
    if t<0.8: hu=0.0
    elif t<1.8: hu=(t-0.8)/1.0
    elif t<6.0: hu=1.0
    elif t<7.6: hu=1.0-(t-6.0)/1.6
    else: hu=0.0
    hands=RIGHT_REST*(1.0-smooth(hu))
    for j,n in enumerate(ARM):
        d.qpos[m.jnt_qposadr[m.joint(n).id]]=q[j]
    for f,v in zip(mb.FINGERS,hands):
        d.qpos[m.jnt_qposadr[m.joint(f'right_hand_{f}_joint').id]]=v
    mujoco.mj_forward(m,d)
    r.update_scene(d,camera=cam)
    bg_swap(r.render()).save(OUT/f'f{i:04d}.png')
print('DONE ->',OUT)
