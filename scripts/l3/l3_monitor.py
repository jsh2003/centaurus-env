#!/usr/bin/env python3
# Copyright 2026 CENTAURUS team, ENIT Tarbes (EPS Autumn 2026)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
L3 helper: wait until the Digital Twin is ready, and record the real-time factor (VR-1, NFR-2).

Owner role: verification (Rico), Digital Twin (Lartey).

How it is used (by scripts/l3/run_l3.sh, inside the isolated L3 ROS domain):
    l3_monitor.py ready --timeout 900     exit 0 when ready, 1 on timeout (prints what is missing)
    l3_monitor.py rtf --out rtf.csv       append "wall_s,sim_s" every 5 s until SIGINT/SIGTERM

Ready means (all names from the INSTALLED centaurus_bringup sim.yaml / common.yaml, never typed here):
    /clock ticks; the controllers of the sim controller manager are active; the arm trajectory action
    server exists; twist_mux subscribes our own base input; the MoveIt IK service exists; task_server
    publishes TaskStatus and arm_interface publishes ArmStatus.

Deliberately NOT done here: no publisher, no service call that changes state (list_controllers only),
no action goal. Simulation only: refuses to run when the namespace in sim.yaml is not /r100_0000.
"""

import argparse
import os
import signal
import sys
import time

from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
import yaml

SIM_NAMESPACE = '/r100_0000'
# Controllers of the sim controller manager, verified 5 Nov / 12 Nov (CLAUDE.md §4, inventory).
CONTROLLER_MANAGER = SIM_NAMESPACE + '/controller_manager'
CONTROLLERS = ('arm_0_joint_trajectory_controller', 'platform_velocity_controller',
               'joint_state_broadcaster')


def load_names() -> dict:
    """Return the flat parameters of the installed common.yaml + sim.yaml (sim wins)."""
    share = os.path.join(get_package_share_directory('centaurus_bringup'), 'config')
    flat = {}
    for name in ('common.yaml', 'sim.yaml'):
        with open(os.path.join(share, name), encoding='utf-8') as handle:
            params = yaml.safe_load(handle)['/**']['ros__parameters']
        for section, values in params.items():
            if isinstance(values, dict):
                for key, value in values.items():
                    flat[f'{section}.{key}'] = value
    return flat


class Monitor(Node):
    """Read-only observer of the L3 Digital Twin."""

    def __init__(self) -> None:
        super().__init__('l3_monitor')
        self.names = load_names()
        if not str(self.names['arm.trajectory_action']).startswith(SIM_NAMESPACE + '/'):
            raise SystemExit('L3 refuses: sim.yaml does not point to the simulation namespace')
        self.last_clock = None      # (wall monotonic, sim seconds)
        self.status_seen = {}
        self.create_subscription(Clock, '/clock', self._on_clock, qos_profile_sensor_data)
        self._controllers = self.create_client(ListControllers,
                                               CONTROLLER_MANAGER + '/list_controllers')
        self._status_subs = []
        for key in ('centaurus.task_status_topic', 'centaurus.arm_status_topic'):
            topic = self.names[key]
            msg_type = self._status_type(key)
            self._status_subs.append(self.create_subscription(
                msg_type, topic, lambda _msg, t=topic: self.status_seen.__setitem__(t, time.monotonic()),
                10))

    @staticmethod
    def _status_type(key: str):
        from centaurus_interfaces.msg import ArmStatus, TaskStatus
        return TaskStatus if key == 'centaurus.task_status_topic' else ArmStatus

    def _on_clock(self, msg: Clock) -> None:
        self.last_clock = (time.monotonic(), msg.clock.sec + msg.clock.nanosec * 1e-9)

    def missing(self) -> list[str]:
        """Return what is not ready yet (empty list = ready)."""
        out = []
        now = time.monotonic()
        if self.last_clock is None or now - self.last_clock[0] > 2.0:
            out.append('/clock')
        topics = dict(self.get_topic_names_and_types())
        action = self.names['arm.trajectory_action']
        if action + '/_action/status' not in topics:
            out.append(f'action {action}')
        cmd_vel = self.names['base.cmd_vel_topic']
        if self.count_subscribers(cmd_vel) < 1:
            out.append(f'twist_mux subscriber on {cmd_vel}')
        services = {name for name, _ in self.get_service_names_and_types()}
        ik = self.names['arm.ik_service']
        if ik and ik not in services:
            out.append(f'service {ik}')
        for key in ('centaurus.task_status_topic', 'centaurus.arm_status_topic'):
            topic = self.names[key]
            seen = self.status_seen.get(topic)
            if seen is None or now - seen > 2.0:
                out.append(f'messages on {topic}')
        out.extend(self._controller_problems())
        return out

    def _controller_problems(self) -> list[str]:
        if not self._controllers.service_is_ready():
            return [f'service {CONTROLLER_MANAGER}/list_controllers']
        future = self._controllers.call_async(ListControllers.Request())
        deadline = time.monotonic() + 3.0
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not future.done():
            return ['list_controllers did not answer']
        states = {c.name: c.state for c in future.result().controller}
        return [f'controller {name} ({states.get(name, "missing")})' for name in CONTROLLERS
                if states.get(name) != 'active']


def wait_ready(timeout_s: float) -> int:
    """Spin until everything is ready; return 0, or 1 after the timeout."""
    node = Monitor()
    deadline = time.monotonic() + timeout_s
    last_report = 0.0
    missing = ['nothing checked yet']
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.5)
        if time.monotonic() - last_report < 5.0:
            continue
        last_report = time.monotonic()
        missing = node.missing()
        if not missing:
            # Stable for a few seconds, not just one lucky sample.
            settle = time.monotonic() + 5.0
            while time.monotonic() < settle:
                rclpy.spin_once(node, timeout_sec=0.2)
            missing = node.missing()
            if not missing:
                print('L3 ready', flush=True)
                return 0
        print('waiting for: ' + '; '.join(missing), flush=True)
    print('L3 NOT ready after %.0f s, missing: %s' % (timeout_s, '; '.join(missing)), flush=True)
    return 1


def record_rtf(out_path: str, period_s: float = 5.0) -> int:
    """Append 'wall_s,sim_s' every period_s until SIGINT or SIGTERM."""
    node = Monitor()
    running = [True]

    def stop(*_args):
        running[0] = False
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    new = not os.path.exists(out_path)
    with open(out_path, 'a', encoding='utf-8') as handle:
        if new:
            handle.write('wall_s,sim_s\n')
        next_sample = time.monotonic()
        while running[0]:
            rclpy.spin_once(node, timeout_sec=0.2)
            if time.monotonic() >= next_sample and node.last_clock is not None:
                handle.write(f'{time.time():.3f},{node.last_clock[1]:.3f}\n')
                handle.flush()
                next_sample += period_s
    return 0


def main(argv=None) -> int:
    """Entry point: 'ready' or 'rtf'."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    sub = parser.add_subparsers(dest='mode', required=True)
    ready = sub.add_parser('ready')
    ready.add_argument('--timeout', type=float, default=900.0)
    rtf = sub.add_parser('rtf')
    rtf.add_argument('--out', required=True)
    args = parser.parse_args(argv)
    rclpy.init()
    try:
        return wait_ready(args.timeout) if args.mode == 'ready' else record_rtf(args.out)
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
