"""Interactive IPython shell for mple."""

import argparse
import sys
import threading
import time

import numpy as np

from mple.mple import MpleClient
from mple.scene_objects import Display, Pose, SceneObject, SceneObjects, SceneShape, ShapeType, Vector3

def _with_bar(desc, total, fn, *args, **kwargs):
    from tqdm.auto import tqdm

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


def make_plan(client: MpleClient, plan_params: dict):
    """Return a plan function that shows a progress bar and prints the result."""

    def plan(goal, **kwargs):
        """Plan to goal with a progress bar. Other arguments are passed to MpleClient.plan."""
        kwargs.setdefault("planner", plan_params["planner"])
        kwargs.setdefault("safety_margin", plan_params["safety_margin"])
        planning_time = kwargs.setdefault("planning_time", plan_params["planning_time"])
        result = _with_bar("Planning", planning_time, client.plan, goal, **kwargs)
        if result["valid"]:
            print("Success")
        else:
            print(result["description"])
        return result

    return plan


def make_set_plan_params(plan_params: dict):
    """Return a function that sets the default planner, planning time, and safety margin used by plan."""

    def set_plan_params(
        planner: str | None = None,
        planning_time: float | None = None,
        safety_margin: float | None = None,
    ):
        """Set the default planner, planning time, and/or safety margin for plan() in this session."""
        if planner is not None:
            plan_params["planner"] = planner
        if planning_time is not None:
            plan_params["planning_time"] = planning_time
        if safety_margin is not None:
            plan_params["safety_margin"] = safety_margin

    return set_plan_params


def make_execute(client: MpleClient):
    """Return an execute function which executes a given plan's trajectory."""

    def execute(plan_result, speed, accel, timeout=300.0):
        """Execute the trajectory of a valid plan result. Returns immediately."""
        if not plan_result["valid"]:
            print("Plan is invalid")
            return None
        result = client.execute(np.ravel(plan_result.trajectory), speed, accel, timeout=timeout)
        if result["error_code"] == 0:
            print("Started")
        else:
            print(result["description"])
        return result

    return execute


def make_preview(client: MpleClient):
    """Return a preview function that previews a path and raises on an invalid reply."""

    def preview(plan):
        """Animate a plan result or its states on the preview PVs. Returns immediately."""
        result = client.preview(plan)
        if not result["valid"]:
            raise RuntimeError(f"Preview failed: {result['description']}")

    return preview


def make_get_state(client: MpleClient):
    """Return a get_state function that returns only the state array."""

    def get_state(timeout=5.0):
        """Return the current state array. Raises RuntimeError if the reply is invalid."""
        result = client.get_state(timeout=timeout)
        if not result["valid"]:
            raise RuntimeError(f"GetState failed: {result['description']}")
        return result["state"]

    return get_state


def _flat_rpc(fn, name, values, out_field):
    values = np.asarray(values, dtype=float)
    if values.ndim not in (1, 2):
        raise ValueError(f"{name}: expected a 1D or 2D array, got shape {values.shape}")
    result = fn(values.ravel())
    if not result["valid"]:
        raise RuntimeError(f"{name} failed: {result['description']}")
    out = np.asarray(result[out_field]).reshape(len(np.atleast_2d(values)), -1)
    return out[0] if values.ndim == 1 else out


def make_fk(client: MpleClient):
    """Return an fk function that returns only the pose array."""

    def fk(state):
        """Return pose [x, y, z, rx, ry, rz] for state. A 2D input of N states returns N poses."""
        return _flat_rpc(client.compute_fk, "ComputeFK", state, "poses")

    return fk


def make_ik(client: MpleClient):
    """Return an ik function that returns only the state array."""

    def ik(pose):
        """Return state for pose [x, y, z, rx, ry, rz]. A 2D input of N poses returns N states."""
        return _flat_rpc(client.compute_ik, "ComputeIK", pose, "states")

    return ik


def main():
    parser = argparse.ArgumentParser(prog="mple-shell", description="Interactive IPython shell for mple.")
    parser.add_argument("prefix", help="mple PVA prefix, for example ur:mple:")
    args = parser.parse_args()

    try:
        import IPython
        from traitlets.config import Config
        import tqdm  # noqa: F401
    except ImportError as e:
        sys.exit(f"mple-shell: {e.name} is missing. Install mple[shell].")

    mple = MpleClient(args.prefix)
    plan_params = {"planner": None, "planning_time": 1.0, "safety_margin": None}
    namespace = {
        "mple": mple,
        "plan": make_plan(mple, plan_params),
        "set_plan_params": make_set_plan_params(plan_params),
        "get_state": make_get_state(mple),
        "execute": make_execute(mple),
        "preview": make_preview(mple),
        "fk": make_fk(mple),
        "ik": make_ik(mple),
        "np": np,
        "Display": Display,
        "Pose": Pose,
        "SceneObject": SceneObject,
        "SceneObjects": SceneObjects,
        "SceneShape": SceneShape,
        "ShapeType": ShapeType,
        "Vector3": Vector3,
    }

    config = Config()
    config.TerminalInteractiveShell.banner2 = (
        f"mple-shell connected to {args.prefix}\n"
        f"  mple: MpleClient\n"
        f"  plan(goal, planning_time=1.0, ...): mple.plan with progress bar\n"
        f"  set_plan_params(planner=None, planning_time=None, safety_margin=None): defaults for plan()\n"
        f"  execute(plan_result, speed, accel, timeout=300.0): run a valid plan\n"
        f"  preview(plan): preview a plan result or its trajectory\n"
        f"  get_state(): current state\n"
        f"  fk(state): pose [x, y, z, rx, ry, rz]\n"
        f"  ik(pose): state\n"
        f"  {', '.join(name for name in namespace if name not in ('mple', 'plan', 'set_plan_params', 'execute', 'preview', 'get_state', 'fk', 'ik'))}\n"
    )
    IPython.start_ipython(argv=[], user_ns=namespace, config=config)


if __name__ == "__main__":
    main()
