+++
title = 'Overview'
description = 'mple - **M**otion **P**lanning **L**ibrary for **E**PICS'
weight = 10
+++

## Features {#features}
- Check for self collisions and collisions with workspace obstacles
- Obstacles/collision geometry in runtime editable pvAccess structure
- Plan collision free paths with several path planning algorithms with [OMPL](https://github.com/ompl/ompl)
including: RRT Connect, RRT*, BIT*, ABIT*, EIT*, AIT*, BLIT*, Asymptotically Optimal RRT Connect, Anytime Path Shortening
- Compute forward and inverse kinematics
- Easy to use Python client library with IPython shell


## Motivation {#motivation}

Although the EPICS control system framework supports a wide range of motion controllers and
some level of coordinated motion support
(see: [epics-modules/motor](https://github.com/epics-modules/motor)), there is not a standard
solution for more complex systems, such as robotic arms, which could benefit from some of the
motion planning algorithms and collision detection tools commonly available
in other robotics libraries and frameworks such as [ROS](https://www.ros.org/).
Besides robotic arms, other multi-axis systems which desire coordinated motion in limited workspaces
could could also benefit greatly from mple.

At a high level, like EPICS, [ROS](https://www.ros.org/) is middleware that defines a
hardware abstraction which provides control of a system/robot over the network.
In ROS, the [MoveIt](https://github.com/moveit/moveit2) package running server side
provides motion planning and collision detection. mple aims to be
the EPICS equivalent to MoveIt, though with a somewhat smaller scope.


## Architecture {#architecture}
**--------- TODO ---------**

