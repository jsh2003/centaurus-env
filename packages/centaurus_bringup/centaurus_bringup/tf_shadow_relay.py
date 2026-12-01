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
tf_shadow_relay: merge several TF trees into one TF topic pair for RViz (D4, AP-S1, FR-1, FR-2).

What it does:
    RViz reads ONE /tf and ONE /tf_static. The real robot publishes two trees (base on
    /r100_0135/tf*, arm on /r100_0135/manipulators/tf*, record of 19 Nov); the sim one. This node
    relays dynamic TF of every input unchanged to shadow.output_tf_topic and keeps one cumulative
    set of all static transforms (core.tf_merge.StaticTransformSet), republished as ONE message
    on shadow.output_tf_static_topic (RELIABLE + TRANSIENT_LOCAL) whenever it changes. Every
    report_period_s it logs frames per tree and the median stamp age per input (receive time on
    this computer minus robot stamp, i.e. the clock offset RViz sees); it warns above
    stamp_age_warn_s.

Read-only digital shadow: the node subscribes to robot topics and publishes ONLY its two outputs,
    which config_errors() keeps outside every robot namespace and /centaurus. An incomplete or
    unsafe configuration (empty name = TODO VERIFY) is refused before any publisher exists.

Called by: launch/shadow.launch.py (operator laptop or VM), tests. Calls: rclpy, tf2_msgs,
    centaurus_bringup.core.

Node interfaces (all names from common.yaml + <target>.yaml, section `shadow`):
    Subscriptions  shadow.tf_topics[*]         tf2_msgs/TFMessage, RELIABLE, VOLATILE, depth 100
                   shadow.tf_static_topics[*]  tf2_msgs/TFMessage, RELIABLE, TRANSIENT_LOCAL, 100
    Publishers     shadow.output_tf_topic         TFMessage, RELIABLE, VOLATILE, depth 100 (= /tf)
                   shadow.output_tf_static_topic  TFMessage, RELIABLE, TRANSIENT_LOCAL, depth 1

Owner role: bringup / common ROS 2 environment (Hof; Lartey for the Digital Twin).
Units and frames: stamp ages and periods in s, rates in Hz; frames are passed through unchanged.
Deliberately NOT done here: no TF lookups or buffer (pure relay), no change of stamps or frames,
    no clock correction (clocks are synchronised with chrony, ADR-008), no robot description
    handling (RViz reads the description topics directly), no services, no parameters at runtime.
"""

from collections import Counter
from functools import partial
import time

from centaurus_bringup.core.shadow_config import (
    ALL_KEYS, config_errors, LIST_KEYS, NUMBER_KEYS, ShadowConfig)
from centaurus_bringup.core.tf_merge import (
    RateLimiter, StampAgeMonitor, StaticEntry, StaticTransformSet)
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.logging import get_logger
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage

DYNAMIC_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)  # tf2_ros dynamic TF QoS
STATIC_IN_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100,
                           reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL)  # tf2_ros static listener
STATIC_OUT_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                            reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)  # one message: the set


class ShadowConfigError(RuntimeError):
    """The shadow configuration is incomplete or unsafe; the node did not start."""


class TfShadowRelay(Node):
    """Relay dynamic TF and merge static TF of several inputs into one output pair."""

    def __init__(self, node_name: str = 'tf_shadow_relay', **kwargs) -> None:
        """
        Read and check the `shadow` parameters, then create subscriptions and the two outputs.

        Parameters
        ----------
        node_name
            Node name (tests pass unique names).
        **kwargs
            Passed to rclpy.node.Node (context, parameter_overrides, ...).

        Raises
        ------
        ShadowConfigError
            If config_errors() reports a problem; the node is destroyed and published nothing.

        """
        super().__init__(node_name, **kwargs)
        self._cfg = ShadowConfig.from_mapping(self._read_parameters())
        problems = config_errors(self._cfg)
        if problems:
            self.destroy_node()
            raise ShadowConfigError('tf_shadow_relay refuses to start:\n  '
                                    + '\n  '.join(problems))
        cfg = self._cfg
        self._static = StaticTransformSet()
        self._ages = StampAgeMonitor()
        self._limiter = RateLimiter(cfg.max_dynamic_rate_hz)
        self._received: Counter = Counter()
        self._forwarded: Counter = Counter()
        self._warned_conflicts: set = set()
        self._tf_pub = self.create_publisher(TFMessage, cfg.output_tf_topic, DYNAMIC_QOS)
        self._static_pub = self.create_publisher(TFMessage, cfg.output_tf_static_topic,
                                                 STATIC_OUT_QOS)
        for topic in cfg.tf_topics:
            self.create_subscription(TFMessage, topic, partial(self._on_tf, topic), DYNAMIC_QOS)
        for topic in cfg.tf_static_topics:
            self.create_subscription(TFMessage, topic, partial(self._on_tf_static, topic),
                                     STATIC_IN_QOS)
        self.create_timer(cfg.report_period_s, self._report)
        self.get_logger().info(
            f'shadow relay: dynamic {list(cfg.tf_topics)} -> {cfg.output_tf_topic}; static '
            f'{list(cfg.tf_static_topics)} -> {cfg.output_tf_static_topic} (read-only)')

    def _read_parameters(self) -> dict:
        """
        Declare the shadow parameters and return their values (dynamic typing, checked later).

        Returns
        -------
        dict
            Key without the 'shadow.' prefix -> value; unset names stay '' / [''] so that
            config_errors() refuses them as TODO VERIFY; unset numbers are left out (missing).

        """
        descriptor = ParameterDescriptor(dynamic_typing=True)
        values = {}
        for key in ALL_KEYS:
            default = [''] if key in LIST_KEYS else ''
            value = self.declare_parameter(f'shadow.{key}', default, descriptor).value
            if key in NUMBER_KEYS and value == '':
                continue  # not set: config_errors() reports 'shadow.<key> is missing'
            values[key] = value
        return values

    def _on_tf(self, source: str, msg: TFMessage) -> None:
        """
        Relay one dynamic TF message unchanged (rate-capped per input and frame set).

        Parameters
        ----------
        source
            Input topic of the message.
        msg
            Received message.

        """
        self._received[source] += 1
        key = (source, frozenset(t.child_frame_id for t in msg.transforms))
        if not self._limiter.allow(key, time.monotonic()):
            return
        self._tf_pub.publish(msg)
        self._forwarded[source] += 1
        if msg.transforms:
            stamp = msg.transforms[0].header.stamp
            self._ages.add(source, stamp.sec * 1_000_000_000 + stamp.nanosec,
                           self.get_clock().now().nanoseconds)

    def _on_tf_static(self, source: str, msg: TFMessage) -> None:
        """
        Merge one static TF message into the set; publish the WHOLE set if it changed.

        Parameters
        ----------
        source
            Input topic of the message.
        msg
            Received message.

        """
        self._received[source] += 1
        entries = [StaticEntry(parent=t.header.frame_id, child=t.child_frame_id,
                               translation=(t.transform.translation.x,
                                            t.transform.translation.y,
                                            t.transform.translation.z),
                               rotation=(t.transform.rotation.x, t.transform.rotation.y,
                                         t.transform.rotation.z, t.transform.rotation.w),
                               source=source, payload=t)
                   for t in msg.transforms]
        result = self._static.update(entries)
        for c in result.conflicts:
            key = (c.child, c.old_source, c.new_source)
            if key not in self._warned_conflicts:
                self._warned_conflicts.add(key)
                self.get_logger().warning(
                    f'static frame {c.child}: {c.new_source} says parent {c.new_parent}, '
                    f'{c.old_source} said {c.old_parent} (or another value); latest wins')
        if result.changed:
            self._static_pub.publish(TFMessage(transforms=self._static.payloads()))
            self.get_logger().info(f'static TF set: {len(self._static)} frames '
                                   f'{self._static.frames_per_source()}')

    def _report(self) -> None:
        """Log frames per tree and stamp age per input; warn on silence or clock offset."""
        cfg = self._cfg
        ages = self._ages.summary()
        log = self.get_logger()
        for topic in cfg.tf_topics:
            stats = ages.get(topic)
            if self._received[topic] == 0 or stats is None:
                log.warning(f'no dynamic TF on {topic} for {cfg.report_period_s:.0f} s')
                continue
            line = (f'{topic}: {self._received[topic]} msgs, {self._forwarded[topic]} relayed; '
                    f'stamp age median {stats.median_s:+.3f} s '
                    f'(min {stats.min_s:+.3f}, max {stats.max_s:+.3f}, n {stats.count})')
            if abs(stats.median_s) > cfg.stamp_age_warn_s:
                log.warning(line + f' > {cfg.stamp_age_warn_s} s: robot and laptop clocks '
                            'differ? check chrony (ADR-008); RViz may show frames as old')
            else:
                log.info(line)
        frames = self._static.frames_per_source()
        for topic in cfg.tf_static_topics:
            if frames.get(topic, 0) == 0:
                log.warning(f'no static TF from {topic} yet')
        self._received.clear()
        self._forwarded.clear()
        self._ages.reset()


def main(args=None) -> int:
    """
    Run the relay until Ctrl-C; exit code 1 if the configuration is refused.

    Parameters
    ----------
    args
        Command-line arguments for rclpy.

    Returns
    -------
    int
        0 after a normal shutdown, 1 if the configuration was refused.

    """
    rclpy.init(args=args)
    try:
        node = TfShadowRelay()
    except ShadowConfigError as error:
        get_logger('tf_shadow_relay').fatal(str(error))
        rclpy.try_shutdown()
        return 1
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0
