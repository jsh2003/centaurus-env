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
Sysid: generate and record the S1-S5 command profiles in sim and on R100-0135 (SD5.3).

Owner role: base motion layer (SD5.3) with Hof (real Ridgeback).

What it does:
    Builds the same velocity command profiles for sim and hardware (CLAUDE.md §6):
    S1 steps per axis (0.05 / 0.1 m/s in x and y, 0.05 / 0.089 rad/s yaw), S2 cross-coupling
    (pure x, y, yaw), S3 drift vs external reference, S4 latency, S5 arm commanded vs reached.
    Publishes them on the twist_mux input <base.cmd_vel_topic> while `ros2 bag record` runs.

Called by: a human, `ros2 run centaurus_tests record_profiles --target sim --profile S1`.
Calls: rclpy publisher on base.cmd_vel_topic (geometry_msgs/msg/TwistStamped); never
    platform/cmd_vel.

Units: m/s, rad/s, s.

Deliberately NOT done here:
    No analysis (analyse_steps.py), no speeds above 0.1 m/s / 0.089 rad/s (SR-3, refused with a
    reason).
"""

import argparse
import csv
from dataclasses import dataclass
import math
from pathlib import Path
import threading
import time

from centaurus_interfaces.msg import ArmStatus
from centaurus_tests.scenarios.client import load_config, matrix, yaw_of
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

HARD_MAX_LINEAR_MPS = 0.1   # SR-3 hard limit, given
HARD_MAX_ANGULAR_RADPS = 0.089  # SR-3: arm tip <= 0.1 m/s, arm 0.215 m forward (common.yaml)


@dataclass(frozen=True)
class ProfileSegment:
    """
    One constant-velocity segment.

    Attributes
    ----------
    duration_s
        Segment length [s].
    vx
        Forward velocity [m/s] (body frame).
    vy
        Left velocity [m/s] (body frame).
    wz
        Yaw rate [rad/s].

    """

    duration_s: float
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0


def step_profile(axis: str, amplitude: float, hold_s: float = 5.0,
                 rest_s: float = 3.0) -> list[ProfileSegment]:
    """
    Return rest - step - rest segments for one axis (S1/S2).

    Parameters
    ----------
    axis
        'x', 'y' or 'yaw'.
    amplitude
        Step height [m/s] or [rad/s]; must not exceed the hard limits.
    hold_s
        Step duration [s].
    rest_s
        Zero-velocity time before and after [s].

    Returns
    -------
        Three ProfileSegments.

    Raises
    ------
    ValueError
        Unknown axis, or amplitude above the limit (refused with reason, SR-3).

    """
    limits = {'x': HARD_MAX_LINEAR_MPS, 'y': HARD_MAX_LINEAR_MPS, 'yaw': HARD_MAX_ANGULAR_RADPS}
    if axis not in limits:
        raise ValueError(f"unknown axis '{axis}' (expected x, y or yaw)")
    if not math.isfinite(amplitude) or abs(amplitude) > limits[axis] + 1e-12:
        raise ValueError(f'step {amplitude} on {axis} above the hard limit {limits[axis]} (SR-3)')
    if hold_s <= 0.0 or rest_s < 0.0:
        raise ValueError('hold_s must be > 0 and rest_s >= 0')
    field = {'x': 'vx', 'y': 'vy', 'yaw': 'wz'}[axis]
    return [ProfileSegment(rest_s), ProfileSegment(hold_s, **{field: amplitude}),
            ProfileSegment(rest_s)]


def profile_set(name: str) -> list[ProfileSegment]:
    """
    Return the complete segment list for 'S1', 'S2' or 'S4' (S3/S5 are manual procedures).

    Parameters
    ----------
    name
        'S1', 'S2' or 'S4'.

    Returns
    -------
    list[ProfileSegment]
        Segments of the profile in order.

    Raises
    ------
    ValueError
        For an unknown profile name.

    """
    if name == 'S1':
        segments = []
        for axis, amplitudes in (('x', (0.05, 0.1)), ('y', (0.05, 0.1)),
                                 ('yaw', (0.05, HARD_MAX_ANGULAR_RADPS))):
            for amplitude in amplitudes:
                segments += step_profile(axis, amplitude) + step_profile(axis, -amplitude)
        return segments
    if name == 'S2':  # each pure step followed by its inverse, so the base ends where it started
        segments = []
        for axis, amplitude in (('x', 0.1), ('y', 0.1), ('yaw', HARD_MAX_ANGULAR_RADPS)):
            segments += (step_profile(axis, amplitude, hold_s=8.0)
                         + step_profile(axis, -amplitude, hold_s=8.0))
        return segments
    if name == 'S4':
        segments = []
        for _ in range(5):
            segments += step_profile('x', 0.05, hold_s=1.0, rest_s=2.0)
        return segments
    raise ValueError(f"unknown profile '{name}' (expected S1, S2 or S4; S3 and S5 are manual)")


RATE_HZ = 50.0       # command and sample rate [Hz]
ZERO_HOLD_S = 1.0    # explicit zeros at the end (the sim base does not stop by itself, ADR-012)
ARM_STATUS_MAX_AGE_S = 1.0


class ProfileRecorder(Node):
    """Publish a profile on the twist_mux input and sample odometry (and Gazebo) at 50 Hz."""

    def __init__(self, target: str) -> None:
        """
        Create the publisher and subscriptions from the bringup configuration.

        Parameters
        ----------
        target
            'sim' or 'real'.

        """
        super().__init__('centaurus_sysid')
        cfg = load_config(target)
        self.cmd_topic = cfg['base.cmd_vel_topic']
        self.odom_topic = cfg['base.odom_topic']
        self.raw_odom_topic = cfg['tests.raw_odom_topic']
        self.frame_id = cfg['base.cmd_frame_id']
        self._lock = threading.Lock()
        self._latest = {}
        self._arm = None
        self._pub = self.create_publisher(TwistStamped, self.cmd_topic, 10)
        self.create_subscription(Odometry, self.odom_topic, lambda m: self._odom('filt', m), 10)
        self.create_subscription(Odometry, self.raw_odom_topic, lambda m: self._odom('odom', m),
                                 10)
        self.create_subscription(ArmStatus, cfg['centaurus.arm_status_topic'], self._on_arm, 10)
        self._model = cfg.get('tests.ground_truth_model', '')
        if cfg.get('tests.ground_truth_topic'):
            self.create_subscription(TFMessage, cfg['tests.ground_truth_topic'], self._truth, 10)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self)
        self._spin = threading.Thread(target=self._executor.spin, daemon=True)
        self._spin.start()

    def _odom(self, key: str, msg: Odometry) -> None:
        """Store the body-frame twist of an odometry message."""
        t = msg.twist.twist
        with self._lock:
            self._latest[key] = (t.linear.x, t.linear.y, t.angular.z)

    def _on_arm(self, msg: ArmStatus) -> None:
        """Store the transport flag with its receive time (SR-6)."""
        with self._lock:
            self._arm = (time.monotonic(), msg.in_transport_posture)

    def _truth(self, msg: TFMessage) -> None:
        """Store the Gazebo world pose (x, y, yaw) of the robot model."""
        for tf in msg.transforms:
            if tf.child_frame_id == self._model:
                tr, q = tf.transform.translation, tf.transform.rotation
                pose = matrix((tr.x, tr.y, tr.z), (q.x, q.y, q.z, q.w))
                with self._lock:
                    self._latest['truth'] = (tr.x, tr.y, yaw_of(pose))

    def wait_ready(self, timeout_s: float = 10.0) -> str:
        """
        Wait for odometry and a fresh ArmStatus in transport posture; return a refusal or ''.

        Parameters
        ----------
        timeout_s
            Wait limit [s].

        Returns
        -------
        str
            '' when ready, else the reason (SR-6: the base drives only in transport posture).

        """
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            with self._lock:
                arm, odom = self._arm, 'filt' in self._latest
            if odom and arm and time.monotonic() - arm[0] <= ARM_STATUS_MAX_AGE_S and arm[1]:
                return ''
            time.sleep(0.1)
        return 'no odometry or the arm is not reported in transport posture (SR-6)'

    def _publish(self, vx: float, vy: float, wz: float) -> None:
        """Publish one command stamped with the node clock."""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = vx, vy, wz
        self._pub.publish(msg)

    def play(self, segments: list[ProfileSegment]) -> list[dict]:
        """
        Publish the segments at RATE_HZ and return one sample row per command.

        Parameters
        ----------
        segments
            Profile segments.

        Returns
        -------
        list[dict]
            Rows with t_s, commanded and measured velocities and the Gazebo pose.

        """
        rows = []
        began = time.monotonic()
        period = 1.0 / RATE_HZ
        tick = began
        for segment in segments + [ProfileSegment(ZERO_HOLD_S)]:
            end = tick + segment.duration_s
            while tick < end:
                self._publish(segment.vx, segment.vy, segment.wz)
                with self._lock:
                    odom = self._latest.get('odom', (math.nan,) * 3)
                    filt = self._latest.get('filt', (math.nan,) * 3)
                    truth = self._latest.get('truth', (math.nan,) * 3)
                rows.append({'t_s': round(time.monotonic() - began, 4),
                             'cmd_vx': segment.vx, 'cmd_vy': segment.vy, 'cmd_wz': segment.wz,
                             'odom_vx': odom[0], 'odom_vy': odom[1], 'odom_wz': odom[2],
                             'filt_vx': filt[0], 'filt_vy': filt[1], 'filt_wz': filt[2],
                             'truth_x': truth[0], 'truth_y': truth[1], 'truth_yaw': truth[2]})
                tick += period
                time.sleep(max(0.0, tick - time.monotonic()))
        return rows

    def stop(self) -> None:
        """Publish explicit zeros for ZERO_HOLD_S (also after Ctrl-C)."""
        end = time.monotonic() + ZERO_HOLD_S
        while time.monotonic() < end:
            self._publish(0.0, 0.0, 0.0)
            time.sleep(1.0 / RATE_HZ)
        self._executor.shutdown(timeout_sec=2.0)
        self._spin.join(timeout=5.0)


def main(argv: list[str] | None = None) -> int:
    """
    Publish the chosen profile at 50 Hz, write the samples as CSV and return 0 when finished.

    Parameters
    ----------
    argv
        Command-line arguments without the program name (None = sys.argv[1:]).

    Returns
    -------
    int
        Exit code: 0 on success (VR-2 met / finished), 1 otherwise.

    """
    parser = argparse.ArgumentParser(description='publish and record a sysid command profile')
    parser.add_argument('--target', choices=['sim', 'real'], default='sim')
    parser.add_argument('--profile', choices=['S1', 'S2', 'S4'], default='S1')
    parser.add_argument('--output', type=Path, default=None,
                        help='CSV file (default results/sysid/<target>_<profile>.csv)')
    args = parser.parse_args(argv)
    output = args.output or Path('results') / 'sysid' / f'{args.target}_{args.profile}.csv'
    segments = profile_set(args.profile)
    rclpy.init()
    recorder = ProfileRecorder(args.target)
    try:
        problem = recorder.wait_ready()
        if problem:
            print(f'refused: {problem}')
            return 1
        print(f'optional raw recording: ros2 bag record {recorder.cmd_topic} '
              f'{recorder.raw_odom_topic} {recorder.odom_topic}')
        rows = recorder.play(segments)
    finally:
        recorder.stop()
        recorder.destroy_node()
        rclpy.try_shutdown()
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open('w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f'wrote {len(rows)} samples to {output}')
    return 0
