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


def make_plan(client: MpleClient):
    """Return a plan function that shows a progress bar and prints the result."""

    def plan(goal, planning_time=1.0, **kwargs):
        """Plan to goal with a progress bar. Other arguments are passed to MpleClient.plan."""
        result = _with_bar("Planning", planning_time, client.plan, goal, planning_time=planning_time, **kwargs)
        if result["valid"]:
            print("Success")
        else:
            print(result["description"])
        return result

    return plan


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


def make_get_state(client: MpleClient):
    """Return a get_state function that returns only the state array."""

    def get_state(timeout=5.0):
        """Return the current state array. Raises RuntimeError if the reply is invalid."""
        result = client.get_state(timeout=timeout)
        if not result["valid"]:
            raise RuntimeError(f"GetState failed: {result['description']}")
        return result["state"]

    return get_state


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
    namespace = {
        "mple": mple,
        "plan": make_plan(mple),
        "get_state": make_get_state(mple),
        "execute": make_execute(mple),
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
        f"  execute(plan_result, speed, accel, timeout=300.0): run a valid plan\n"
        f"  get_state(): current joint state\n"
        f"  {', '.join(name for name in namespace if name not in ('mple', 'plan', 'execute', 'get_state'))}\n"
    )
    IPython.start_ipython(argv=[], user_ns=namespace, config=config)


if __name__ == "__main__":
    main()
