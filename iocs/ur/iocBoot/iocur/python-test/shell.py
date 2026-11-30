import threading
import time

from mple import MpleClient, Pose
from epics import caget, caput
import numpy as np
from numpy import cos, sin, pi
from tqdm.auto import tqdm

PREFIX = "ur:"

mple = MpleClient(f"{PREFIX}mple:")

def _with_bar(desc, total, fn, *args, **kwargs):
    result = {}

    def run():
        try:
            result["value"] = fn(*args, **kwargs)
        except BaseException as e:
            result["error"] = e

    thread = threading.Thread(target=run, daemon=True)
    thread.start()
    t0 = time.monotonic()
    with tqdm(total=total, desc=desc, bar_format="{l_bar}{bar}| {n:.1f}/{total:.1f} s") as bar:
        while thread.is_alive():
            thread.join(0.1)
            bar.n = min(time.monotonic() - t0, total)
            bar.refresh()
    if "error" in result:
        raise result["error"]
    return result["value"]

def plan(goal, planning_time=1.0, **kwargs):
    result = _with_bar("Planning", planning_time, mple.plan, goal, planning_time=planning_time, **kwargs)
    if result["valid"]:
        print("Success")
    else:
        print(f"Failed: {result["description"]}")
    return result

def joints(rad=True):
    if rad:
        return np.radians(caget(f"{PREFIX}Receive:Joints"))
    else:
        return caget(f"{PREFIX}Receive:Joints")

def pose():
    pose = caget(f"{PREFIX}Receive:Pose")
    pose[0:3] /= 1000.0
    return np.round(pose, 4)

def move(goal, speed=0.1, accel=1.0):
    result = plan(goal)
    if (result["valid"]):
        mple.execute(result.trajectory, speed, accel)

def set_ball_pos(pos):
    scene = mple.get_scene()
    scene["Ball1"].pose = Pose(pos, scene["Ball1"].pose.orientation)
    mple.set_scene(scene)

def get_ball_pos():
    scene = mple.get_scene()
    return np.round(scene["Ball1"].pose.position, 4)

def get_ball_size():
    scene = mple.get_scene()
    return float(scene["Ball1"].shapes[0].dimensions[0])

def set_ball_size(radius):
    scene = mple.get_scene()
    scene["Ball1"].shapes[0].dimensions = np.array([radius,])
    mple.set_scene(scene)
