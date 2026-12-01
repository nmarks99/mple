+++
title = 'Overview'
description = 'What mple is, how it is built, and how its parts fit together.'
weight = 10
+++

> [!WARNING]
> mple is a work in progress. Expect breaking changes at any time.

mple is an EPICS support module for robot motion planning. It loads a robot
model from a URDF, keeps a scene of collision objects, and plans, validates,
and executes collision-free motions. Clients use it through PV Access.

mple is not specific to one robot. Robot-specific behavior is in an
[adapter](#adapters).

## Features {#features}

- Robot model and collision geometry from a URDF, with optional
  self-collision from an SRDF (Pinocchio and coal).
- Motion planning with OMPL. Planners: RRTConnect (default), RRTstar, BITstar,
  ABITstar, EITstar, AITstar, BLITstar, AORRTC, and AnytimePathShortening.
- Time parameterization of planned paths with TOPP-RA.
- Forward kinematics (adapter or Pinocchio) and inverse kinematics (adapter).
- A scene of collision objects that clients can read and replace at run time.
- A PVA RPC interface and a Python client.

## Repository layout {#layout}

| Path | Contents |
| --- | --- |
| `mpleApp/src` | The C++17 `mple` IOC library |
| `mpleApp/src/mple-python` | The Python client package `mple` |
| `iocs/rr` | Simulated planar 2-joint robot IOC on motorSim motors |
| `iocs/ur` | IOC for Universal Robots arms, using the UR support module |
| `description/` | Robot URDFs, the UR SRDF, and UR meshes |
| `tests/` | EPICS unit tests |
| `docs/` | This documentation site |

## Dependencies {#dependencies}

EPICS dependencies: EPICS base, asyn, lua, and PVXS. The IOCs need more
modules (motor for `rr`; URRobot, calc, std, and busy for `ur`).

Non-EPICS dependencies (Eigen, nlohmann/json, OMPL, TOPP-RA, Pinocchio, coal,
and others) are built by the separate
[mple-support](https://github.com/nmarks99/mple-support) project. Build it
first. The master branch of mple builds with the master branch of
mple-support.

## Build {#build}

```bash
git clone --recurse-submodules https://github.com/nmarks99/mple.git
cd mple
```

1. Put `EPICS_BASE`, `ASYN`, `LUA`, and `PVXS` in `configure/RELEASE.local`.
1. Set `MPLE_SUPPORT` to the top-level mple-support directory in
   `configure/CONFIG_SITE.local`.
1. Run `make`. This builds the library and the unit tests.
1. To build the IOCs, run `make BUILD_IOCS=YES`, or set `BUILD_IOCS=YES` in
   `configure/CONFIG_SITE.local`. Each IOC also needs its own
   `iocs/<ioc>/configure/RELEASE.local`.
{.steps}

Run the unit tests with `make runtests`.

## How it works {#architecture}

### Adapters {#adapters}

An adapter connects mple to one robot. It gives the robot configuration (URDF,
base and end-effector frames, optional SRDF), reads the robot state, and moves
the robot. The IOCs use Lua adapters, registered in `st.cmd` with
`LuaMpleAdapterConfig` before `MpleConfig`.

An adapter moves the robot in one of two modes:

- `move`: mple sends one time-parameterized trajectory.
- `move_step`: mple sends one synchronized point-to-point move per path
  segment and waits for each move to finish.

### The robot model {#model}

`MpleConfig(adapter, prefix, scene_json)` builds the model from the adapter's
URDF. The base frame must be fixed to the URDF root. All moving joints must
have one degree of freedom (revolute, prismatic, or continuous). The mple
state has one value per joint.

All lengths are in meters and all angles are in radians. All poses are in the
adapter's base frame.

### PV Access interface {#pva}

mple serves these PVs below its prefix:

| PV | Purpose |
| --- | --- |
| `SceneObjects` | The collision scene. Clients can read and replace it |
| `Markers` | Scene markers for visualization |
| `Status` | Execution status |
| `Stop` | Stops a motion |
| `GetState` | Reads the robot state from the adapter |
| `Validate` | Checks states or poses for collisions |
| `Plan` | Plans a path to a goal |
| `Execute` | Executes a path |
| `ComputeFK` | Converts states to poses |
| `ComputeIK` | Converts poses to states |
{.wide}

### Python client {#python}

The `mple` Python package (Python 3.13 or newer) wraps the RPCs in the
`MpleClient` class. The optional `shell` extra adds the `mple-shell <prefix>`
command, an IPython session connected to an IOC.

```python
from mple import MpleClient
```
