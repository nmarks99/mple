from mple import MpleClient, Pose
from epics import caget, caput
import numpy as np
import time
import sys

PREFIX = "ur:"

mple = MpleClient(f"{PREFIX}mple:")

a = np.radians([-90, -90, -90, -90, 90, 0])
b = np.array([-1.36791207, -1.48039799, -1.53870574, -1.57116209,  1.56734209, 0.02813187])
c = np.array([-1.13612455, -1.48243398, -1.6891447 , -1.42271022,  1.53944874, 0.2582714 ])

PLANNER = "AITstar"
PLANNING_TIME=1.0
SPEED = 1.0
ACC = 5.0
plan_result = mple.plan(c, planner=PLANNER, planning_time=PLANNING_TIME)

def get_preview_pvs():
    q = []
    for i in range(1, 7):
        q.append(caget(f"{PREFIX}PreviewJoint{i}"))
    return np.array(q)

def set_preview_pvs(q):
    q = np.round(q, 4)
    for i in range(1, 7):
        caput(f"{PREFIX}PreviewJoint{i}", q[i-1])

q_now = np.degrees(caget(f"{PREFIX}Receive:Joints"))
set_preview_pvs(q_now)

if (plan_result.valid):
    preview_start = get_preview_pvs()
    caput(f"{PREFIX}ShowPathPreviewModel", 1)
    traj = plan_result.trajectory.reshape(-1, 6)
    for q in traj:
        q_deg = np.degrees(q)
        set_preview_pvs(q_deg)
        time.sleep(0.1)
    time.sleep(1.0)
    caput(f"{PREFIX}ShowPathPreviewModel", 0)
    set_preview_pvs(preview_start)
else:
    print("Failed to find a path")
