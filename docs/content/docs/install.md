+++
title = 'Installation'
description = 'Building mple from source'
weight = 20
+++

This page gives instructions on how to build and install mple.

A primary goal of mple is for it to be easy to build from source without
administrator privledges (i.e. without `sudo`), so no pre-built
binaries are provided and you must compile it yourself.

## Dependencies {#dependencies}

mple is only *officially* supported on Linux.

### System and build tools
- CMake
- C++17 compatible compiler
- Boost 1.75+ (e.g. `boost-devel` on RHEL)

### EPICS
- [EPICS base](https://github.com/epics-base/epics-base) 7+
- [pvxs](https://github.com/epics-base/pvxs)
- [lua](https://github.com/epics-modules/lua)
- [asyn](https://github.com/epics-modules/asyn) (dependency of lua)

### Non-EPICS
All non-EPICS dependencies are packaged together in a single repository: [mple-support](https://github.com/nmarks99/mple-support), which is provided as a CMake "superbuild" to make building the many dependencies of mple simple.

## Building

1. **Build [mple-support](https://github.com/nmarks99/mple-support)**

   Clone the repository:
    ```sh
    git clone https://github.com/nmarks99/mple-support
    cd mple-support
    ```

    Build and install:
    ```sh
    cmake --preset release
    cmake --build build/${EPICS_HOST_ARCH}/ -j4
    cmake --install build/${EPICS_HOST_ARCH}/
    ```
2. **Build [mple](https://github.com/nmarks99/mple)**

   Clone the repository:

   ```sh
   git clone https://github.com/nmarks99/mple.git
   cd mple
   ```

   Set `MPLE_SUPPORT` to the top-level `mple-support` directory (not its `install` prefix) in `configure/CONFIG_SITE.local`:

   ```sh
   echo MPLE_SUPPORT=/path/to/mple-support >> configure/CONFIG_SITE.local
   ```

   Set the paths to `EPICS_BASE`, `ASYN`, `LUA` and `PVXS` in `configure/RELEASE.local`:

   ```make
   EPICS_BASE=/path/to/epics-base
   ASYN=/path/to/asyn
   LUA=/path/to/lua
   PVXS=/path/to/pvxs
   ```

   Build:

   ```sh
   make
   ```
{.steps}
