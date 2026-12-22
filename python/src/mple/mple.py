#!/usr/bin/env python3
from p4p.client.thread import Context
from p4p import Value, Type
from math import pi
import numpy as np
from numpy.typing import ArrayLike

from mple.scene_objects import Display, Pose, SceneObject, SceneObjects, SceneShape


class MpleClient:
    def __init__(self, prefix: str, connection_timeout: float = 1.0):
        self.prefix = prefix
        self.ctxt = Context("pva")
        try:
            self.ctxt.get(f"{prefix}Status", timeout=connection_timeout)
        except TimeoutError:
            print("Timed out waiting to connect. Is an IOC with MPLE running?")

    def get_scene(self, timeout: float = 5.0) -> SceneObjects:
        value = self.ctxt.get(f"{self.prefix}SceneObjects", timeout=timeout)
        objects = [
            SceneObject(
                name=obj["name"],
                pose=Pose(
                    position=tuple(obj["position"]),
                    orientation=tuple(obj["orientation"]),
                ),
                shapes=[
                    SceneShape(
                        shape_type=shape["type"],
                        pose=Pose(
                            position=tuple(shape["position"]),
                            orientation=tuple(shape["orientation"]),
                        ),
                        dimensions=tuple(shape["dimensions"]),
                    )
                    for shape in obj["shapes"]
                ],
                display=Display(
                    hidden=obj["display"]["hidden"],
                    color=tuple(obj["display"]["color"]) or None,
                ),
            )
            for obj in value["objects"]
        ]
        return SceneObjects(objects=objects, revision=value["revision"])

    def set_scene(self, scene: SceneObjects, timeout: float = 5.0):
        """Replace the complete planning scene.

        scene.revision must match the IOC's current revision, otherwise the
        put is rejected with p4p.client.thread.RemoteError.
        """
        value = {
            "objects": [
                {
                    "name": obj.name,
                    "position": list(obj.pose.position),
                    "orientation": list(obj.pose.orientation),
                    "shapes": [
                        {
                            "type": shape.shape_type,
                            "position": list(shape.pose.position),
                            "orientation": list(shape.pose.orientation),
                            "dimensions": list(shape.dimensions),
                        }
                        for shape in obj.shapes
                    ],
                    "display": {
                        "hidden": obj.display.hidden,
                        "color": list(obj.display.color or []),
                    },
                }
                for obj in scene.objects
            ],
            "revision": scene.revision,
        }
        self.ctxt.put(f"{self.prefix}SceneObjects", value, timeout=timeout)

    def get_state(self, timeout: float = 5.0):
        return self.ctxt.rpc(f"{self.prefix}GetState", Value(Type([])), timeout=timeout)

    def validate(self, states=None, poses=None, resolution=None, safety_margin=None) -> bool:
        """Check states or poses for collisions. Give exactly one of states and poses."""
        fields = [('states', 'ad'), ('poses', 'ad')]
        values = {}
        if states is not None:
            values['states'] = states
        if poses is not None:
            values['poses'] = poses
        if resolution is not None:
            fields.append(('resolution', 'd'))
            values['resolution'] = resolution
        if safety_margin is not None:
            fields.append(('safety_margin', 'd'))
            values['safety_margin'] = safety_margin
        ValidateMsg = Value(Type(fields), values)

        result = self.ctxt.rpc(f"{self.prefix}Validate", ValidateMsg)
        return result

    def execute(self, waypoints, speed, acceleration, timeout=300.0):
        ExecuteMsg = Value(Type([
            ('waypoints', 'ad'),
            ('speed', 'd'),
            ('acceleration', 'd'),
            ('timeout', 'd')
        ]), {
            'waypoints': waypoints,
            'speed': speed,
            'acceleration': acceleration,
            'timeout': timeout,
        })
        result = self.ctxt.rpc(f"{self.prefix}Execute", ExecuteMsg)
        return result

    def validate_and_execute(self, states, speed, acceleration):
        if (self.validate(states)["valid"]):
            self.execute(states, speed, acceleration)
        else:
            print("Validation failed. Aborting.")

    def plan(self, goal, start=[], planner=None, planning_time=None, resolution=None, safety_margin=None):
        fields = [('start', 'ad'), ('goal', 'ad')]
        values = {'start': start, 'goal': goal}
        if planner is not None:
            fields.append(('planner', 's'))
            values['planner'] = planner
        if planning_time is not None:
            fields.append(('planning_time', 'd'))
            values['planning_time'] = planning_time
            rpc_timeout = planning_time + 1.0
        else:
            rpc_timeout = 5.0
        if resolution is not None:
            fields.append(('resolution', 'd'))
            values['resolution'] = resolution
        if safety_margin is not None:
            fields.append(('safety_margin', 'd'))
            values['safety_margin'] = safety_margin
        PlanMsg = Value(Type(fields), values)

        result = self.ctxt.rpc(f"{self.prefix}Plan", PlanMsg, timeout=rpc_timeout)
        return result

    def preview(self, plan: Value | ArrayLike):
        """Animate a plan result or its states (size nv each) on the PlanPreviewState and PlanPreviewActive PVs."""
        states = plan.trajectory if isinstance(plan, Value) else plan
        RunPlanPreviewMsg = Value(Type([
            ('states', 'ad'),
        ]), {
            'states': np.ravel(states),
        })

        result = self.ctxt.rpc(f"{self.prefix}RunPlanPreview", RunPlanPreviewMsg)
        return result

    def compute_fk(self, states):
        ValidateMsg = Value(Type([
            ('states', 'ad'),
        ]), {
            'states': states,
        })

        result = self.ctxt.rpc(f"{self.prefix}ComputeFK", ValidateMsg)
        return result

    def compute_ik(self, poses):
        ValidateMsg = Value(Type([
            ('poses', 'ad'),
        ]), {
            'poses': poses,
        })

        result = self.ctxt.rpc(f"{self.prefix}ComputeIK", ValidateMsg)
        return result

