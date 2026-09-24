# Local modifications to upstream clones

`centaurus.repos` pins the commits the spring 2026 team built against. The
clones in the handover VM also carried local, uncommitted changes. They were
inspected on 2026-09-24 with `git -c core.fileMode=false status` in each clone.
File-mode-only changes (left over from a blanket `chmod -R 777`, recovery log
§3.4) are ignored; two content changes remain.

## 1. `moveit2/moveit_ros/tests/COLCON_IGNORE`

An empty file (dated 2026-06-02) that excludes the `moveit_ros_tests` package
from the colcon build. It is **reproduced** by `setup.sh`, so the rebuilt
workspace contains the same package set as the VM. Why the spring team added it
is not documented.

## 2. `moveit2_tutorials-quickstart-real-kinova.patch`

Changes `doc/tutorials/quickstart_in_rviz/launch/demo.launch.py` from fake
hardware to the **real** Kinova Gen3:

```diff
-        "robot_ip": "xxx.yyy.zzz.www",
-        "use_fake_hardware": "true",
+        "robot_ip": "192.168.1.10",
+        "use_fake_hardware": "false",
```

This means the spring team apparently drove the physical arm through the MoveIt
tutorial quickstart launch file. That is not stated in any handover document.

It is **archived only and deliberately not applied** by `setup.sh`:

* the rebuild targets simulation-only hosts, which cannot reach `192.168.1.10`;
* a tutorial launch file that silently commands real hardware is a safety
  hazard. The Kinova Gen3 has no mechanical brakes.

Apply it only on a machine on the lab network, and only under the Operation &
Safety Guidelines:

```bash
git -C ~/clearpath_ws/src/moveit2_tutorials apply \
  ~/centaurus-env/patches/moveit2_tutorials-quickstart-real-kinova.patch
```

## 3. `moveit_task_constructor-158908ab-pybind11-order.patch` (applied)

Not a local change from the VM, but an **upstream** fix that the pinned
commit needs on today's package versions. Applied by `setup.sh`.

**Symptom** (first `setup.sh` run, 2026-09-24):

```
CMake Error at python/pybind11/CMakeLists.txt:236 (add_library):
  add_library cannot create ALIAS target "pybind11::pybind11_headers" because
  another target with the same name already exists.
```

**Cause:** version drift in an apt package. The VM built against
`ros-jazzy-py-binding-tools` **2.0.1** (see the VM's colcon logs); apt now
ships **2.1.4**, whose CMake config calls `find_package(pybind11)` and finds the
system `pybind11-dev` 2.11. `moveit_task_constructor_core` then adds its
vendored pybind11 submodule, and the two collide. `pybind11-dev` itself cannot
be avoided: the Gazebo vendor packages depend on it.

**Fix:** upstream commit
[`158908ab`](https://github.com/moveit/moveit_task_constructor/commit/158908aba9156afb3cd58aa2a8afbb8f9ffc2f13)
("Fix ordering of pybind11 and py-binding-tools", 2026-09-03, still with
Jazzy support), unchanged. It moves `find_package(py_binding_tools)` after the
vendored pybind11 and deletes an unused template.

Alternative considered: building `py_binding_tools` 2.0.1 from source to
match the VM exactly. Rejected because it would shadow a system library that
binary packages link against.

**Lesson for ENV-01:** `centaurus.repos` pins source, but apt packages are
not pinned. packages.ros.org keeps only the latest version, so the June 2026
apt state cannot be reproduced from it.
