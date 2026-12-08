+++
title = 'API'
description = 'C++ API reference'
weight = 30
+++

Generated with Doxygen from the headers in `mpleApp/src`. Only documented items are listed.

## `mple::Adapter`

```cpp
class mple::Adapter
```

Abstract base class for implementing a system specific adapter for MPLE.

Header: `adapter.hpp`

### `config`

```cpp
virtual ModelConfig config()=0
```

Gets all the needed information about the system.

### `get_state`

```cpp
virtual std::vector< double > get_state() const =0
```

Gets the current system state (one value per state dimension)

### `stop`

```cpp
virtual void stop() const =0
```

Stops all active motion of the system.

### `moving`

```cpp
virtual bool moving() const =0
```

Tells if the system is currenty in motion or not.

### `supports_trajectory`

```cpp
virtual bool supports_trajectory() const =0
```

True if the system executes trajectories with move, false if it uses move_step.

### `move`

```cpp
virtual bool move(const Trajectory &trajectory) const
```

Starts execution of a time-scaled state trajectory.

### `move_step`

```cpp
virtual bool move_step(const TrajectoryPoint &target) const
```

Starts synchronized motion to a single target configuration.

time is the segment duration, velocity is the peak speed of each state dimension and acceleration is the acceleration of each state dimension.

### `fk`

```cpp
virtual std::optional< std::vector< double > > fk(const std::vector< double > &state) const
```

Computes forward kinematics for the system.

Computes the forward kinematics from the given state vector. If this method is not overriden but the derived class, higher layers (Driver) must provide FK

### `ik`

```cpp
virtual std::optional< std::vector< double > > ik(const std::vector< double > &pose) const
```

Computes inverse kinematics for the system.

Computes the inverse kinematics from the given pose. If this method is not overriden but the derived class, higher layers (Driver) must provide IK

## `mple::Driver`

```cpp
class mple::Driver
```

Driver class which creates PVs and their callbacks for mple.

Header: `driver.hpp`

### `Driver`

```cpp
Driver(const std::string &adapter_name, const std::string &prefix, const std::string &scene_objects_file)
```

Constructs a mple Driver instance.

**Parameters**

- `adapter_name`: name of the adapter created earlier
- `prefix`: prefix to give mple PVs
- `scene_objects_file`: json filename defining scene objects

## `mple::LuaAdapter`

```cpp
class mple::LuaAdapter
```

Adapter whose methods are implemented in a user provided lua script.

Header: `lua_adapter.hpp`

### `config`

```cpp
virtual ModelConfig config() override
```

Gets all the needed information about the system.

### `get_state`

```cpp
virtual std::vector< double > get_state() const override
```

Gets the current system state (one value per state dimension)

### `stop`

```cpp
virtual void stop() const override
```

Stops all active motion of the system.

### `moving`

```cpp
virtual bool moving() const override
```

Tells if the system is currenty in motion or not.

### `supports_trajectory`

```cpp
virtual bool supports_trajectory() const override
```

True if the system executes trajectories with move, false if it uses move_step.

### `move`

```cpp
virtual bool move(const Trajectory &trajectory) const override
```

Starts execution of a time-scaled state trajectory.

### `move_step`

```cpp
virtual bool move_step(const TrajectoryPoint &target) const override
```

Starts synchronized motion to a single target configuration.

time is the segment duration, velocity is the peak speed of each state dimension and acceleration is the acceleration of each state dimension.

### `fk`

```cpp
virtual std::optional< std::vector< double > > fk(const std::vector< double > &state) const override
```

Computes forward kinematics for the system.

Computes the forward kinematics from the given state vector. If this method is not overriden but the derived class, higher layers (Driver) must provide FK

### `ik`

```cpp
virtual std::optional< std::vector< double > > ik(const std::vector< double > &tcp_pose) const override
```

Computes inverse kinematics for the system.

Computes the inverse kinematics from the given pose. If this method is not overriden but the derived class, higher layers (Driver) must provide IK

## `mple::ModelConfig`

```cpp
struct mple::ModelConfig
```

Stores configuration information needed to build the MPLE system model.

Header: `adapter.hpp`

