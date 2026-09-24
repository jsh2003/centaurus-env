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
