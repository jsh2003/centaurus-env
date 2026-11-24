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
L2 TDD node tests: tf_shadow_relay vs two fake TF trees (D4, AP-S1, FR-1, FR-2).

The node merges the base tree and the arm tree (two TF topic pairs on the real robot, record of
19 Nov) into one output pair that RViz reads. Checks: a LATE subscriber of the static output gets
both trees in one message (transient_local keeps only the last message), dynamic TF of both inputs
is relayed, a changed static transform republishes the whole set, the node publishes on nothing
but its two outputs (read-only shadow), and an incomplete or unsafe configuration is refused
before any publisher exists.
Runs in-process with centaurus_tests.doubles.harness (RosHarness, unique names, localhost only).

Owner role: bringup / common ROS 2 environment (Hof; Lartey for the Digital Twin) (module under
    test), reviewed by verification (Rico).
Called by: pytest (colcon test). Calls: centaurus_bringup.tf_shadow_relay,
    centaurus_tests.doubles.harness.
Units and frames: m; frame names as on the robot; wall-clock timeouts [s].
Deliberately NOT done here: no robot, no simulator, no RViz, no launch files.
"""

import time

from centaurus_bringup.tf_shadow_relay import ShadowConfigError, TfShadowRelay
from centaurus_tests.doubles.harness import flatten_parameters, RosHarness, unique_prefix
from geometry_msgs.msg import TransformStamped
import pytest
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage

STATIC_PUB_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
STATIC_SUB_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
DYNAMIC_QOS = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
ALLOWED_GLOBAL_PUBLISHERS = {'/rosout', '/parameter_events'}  # created by every rclpy node


def transform(parent: str, child: str, z: float = 0.0, sec: int = 0) -> TransformStamped:
    """Return a TransformStamped parent -> child with translation (0, 0, z)."""
    t = TransformStamped()
    t.header.frame_id = parent
    t.header.stamp.sec = sec
    t.child_frame_id = child
    t.transform.translation.z = z
    t.transform.rotation.w = 1.0
    return t


def shadow_params(prefix: str, **changes) -> dict:
    """Return a complete shadow parameter dict for one unique prefix."""
    shadow = {
        'tf_topics': [f'{prefix}/base/tf', f'{prefix}/arm/tf'],
        'tf_static_topics': [f'{prefix}/base/tf_static', f'{prefix}/arm/tf_static'],
        'robot_description_topics': [f'{prefix}/base/robot_description',
                                     f'{prefix}/arm/robot_description'],
        'odom_topic': f'{prefix}/odom',
        'fixed_frame': 'odom',
        'output_tf_topic': f'{prefix}/shadow/tf',
        'output_tf_static_topic': f'{prefix}/shadow/tf_static',
        'rviz_tool_namespace': f'{prefix}/shadow/rviz',
        'stamp_age_warn_s': 0.1,
        'report_period_s': 0.2,
        'max_dynamic_rate_hz': 0.0,
    }
    shadow.update(changes)
    return {'shadow': shadow}


@pytest.fixture
def ros():
    """Provide a running RosHarness and shut it down afterwards."""
    harness = RosHarness()
    yield harness
    harness.shutdown()


class Rig:
    """Fake base and arm TF publishers around one tf_shadow_relay under test."""

    def __init__(self, ros: RosHarness) -> None:
        """Create the input publishers and the node under test."""
        self.ros = ros
        self.prefix = p = unique_prefix()
        self.node_name = 'tf_shadow_relay_' + p.rsplit('_', 1)[-1]
        self.helper = ros.make_node('shadow_test_helper_' + p.rsplit('_', 1)[-1])
        self.base_static = self.helper.create_publisher(TFMessage, f'{p}/base/tf_static',
                                                        STATIC_PUB_QOS)
        self.arm_static = self.helper.create_publisher(TFMessage, f'{p}/arm/tf_static',
                                                       STATIC_PUB_QOS)
        self.base_tf = self.helper.create_publisher(TFMessage, f'{p}/base/tf', DYNAMIC_QOS)
        self.arm_tf = self.helper.create_publisher(TFMessage, f'{p}/arm/tf', DYNAMIC_QOS)
        self.node = ros.add(TfShadowRelay(
            node_name=self.node_name, context=ros.context,
            parameter_overrides=flatten_parameters(shadow_params(p))))

    def subscribe(self, topic: str, qos: QoSProfile) -> list:
        """Subscribe to an output and return the list the messages are appended to."""
        received: list = []
        self.helper.create_subscription(TFMessage, topic, received.append, qos)
        return received

    def static_output(self) -> list:
        """Return the messages of a new (late) subscriber of the static output."""
        return self.subscribe(f'{self.prefix}/shadow/tf_static', STATIC_SUB_QOS)

    def publish_static_trees(self, mount_z: float = 0.295) -> None:
        """Publish the base tree and the arm tree once (latched)."""
        self.base_static.publish(TFMessage(transforms=[
            transform('base_link', 'chassis_link'),
            transform('chassis_link', 'default_mount', z=mount_z)]))
        self.arm_static.publish(TFMessage(transforms=[
            transform('default_mount', 'arm_0_base_link')]))


def children(message: TFMessage) -> set:
    """Return the child frames of one TFMessage."""
    return {t.child_frame_id for t in message.transforms}


FULL_SET = {'chassis_link', 'default_mount', 'arm_0_base_link'}


def test_late_subscriber_gets_both_trees_in_one_message(ros):
    """Give RViz started late the base AND the arm tree from one latched message (FR-1)."""
    rig = Rig(ros)
    early = rig.static_output()
    rig.publish_static_trees()
    assert ros.wait_for(lambda: early and children(early[-1]) == FULL_SET, timeout_s=5.0)
    late = rig.static_output()
    assert ros.wait_for(lambda: len(late) > 0, timeout_s=5.0)
    assert children(late[0]) == FULL_SET


def test_dynamic_tf_of_both_inputs_is_relayed(ros):
    """Relay dynamic TF of the base and of the arm to the one output topic."""
    rig = Rig(ros)
    out = rig.subscribe(f'{rig.prefix}/shadow/tf', DYNAMIC_QOS)

    def seen() -> set:
        return set().union(*(children(m) for m in out)) if out else set()

    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline and seen() != {'base_link', 'arm_0_shoulder_link'}:
        rig.base_tf.publish(TFMessage(transforms=[transform('odom', 'base_link', sec=7)]))
        rig.arm_tf.publish(TFMessage(transforms=[
            transform('arm_0_base_link', 'arm_0_shoulder_link', sec=7)]))
        time.sleep(0.05)
    assert seen() == {'base_link', 'arm_0_shoulder_link'}
    assert all(t.header.stamp.sec == 7 for m in out for t in m.transforms)  # unchanged


def test_changed_static_transform_republishes_the_whole_set(ros):
    """Republish base AND arm when only the base changes (cumulative set, not the last input)."""
    rig = Rig(ros)
    out = rig.static_output()
    rig.publish_static_trees(mount_z=0.295)
    assert ros.wait_for(lambda: out and children(out[-1]) == FULL_SET, timeout_s=5.0)
    rig.base_static.publish(TFMessage(transforms=[transform('chassis_link', 'default_mount',
                                                            z=0.300)]))

    def mount_z(message: TFMessage) -> float:
        return [t for t in message.transforms
                if t.child_frame_id == 'default_mount'][0].transform.translation.z

    assert ros.wait_for(lambda: mount_z(out[-1]) == pytest.approx(0.300), timeout_s=5.0)
    assert children(out[-1]) == FULL_SET


def test_identical_static_resend_is_not_republished(ros):
    """Do not republish when an input resends the same static transforms."""
    rig = Rig(ros)
    out = rig.static_output()
    rig.publish_static_trees()
    assert ros.wait_for(lambda: out and children(out[-1]) == FULL_SET, timeout_s=5.0)
    time.sleep(0.3)
    count = len(out)
    rig.publish_static_trees()
    time.sleep(0.5)
    assert len(out) == count


def test_node_publishes_only_on_its_outputs(ros):
    """Publish nothing but the two outputs: data flows robot -> RViz only (read-only shadow)."""
    rig = Rig(ros)
    outputs = {f'{rig.prefix}/shadow/tf', f'{rig.prefix}/shadow/tf_static'}

    def publishers() -> set:
        return {name for name, _ in
                rig.helper.get_publisher_names_and_types_by_node(rig.node_name, '/')}

    assert ros.wait_for(lambda: outputs <= publishers(), timeout_s=5.0)
    assert publishers() <= outputs | ALLOWED_GLOBAL_PUBLISHERS


def test_node_subscribes_to_every_input(ros):
    """Subscribe to every configured TF and TF-static input."""
    rig = Rig(ros)
    p = rig.prefix
    inputs = {f'{p}/base/tf', f'{p}/arm/tf', f'{p}/base/tf_static', f'{p}/arm/tf_static'}

    def subscriptions() -> set:
        return {name for name, _ in
                rig.helper.get_subscriber_names_and_types_by_node(rig.node_name, '/')}

    assert ros.wait_for(lambda: inputs <= subscriptions(), timeout_s=5.0)


@pytest.mark.parametrize('changes, text', [
    ({'tf_topics': ['/test_x/base/tf', '']}, 'TODO VERIFY'),
    ({'fixed_frame': ''}, 'TODO VERIFY'),
    ({'output_tf_topic': '/r100_0135/shadow/tf'}, 'shadow.output_tf_topic'),
    ({'output_tf_static_topic': '/centaurus/shadow/tf_static'}, 'shadow.output_tf_static_topic'),
])
def test_unsafe_or_incomplete_configuration_is_refused(ros, changes, text):
    """Refuse to start before any publisher exists when a name is empty or an output unsafe."""
    prefix = unique_prefix()
    params = shadow_params(prefix, **changes)
    with pytest.raises(ShadowConfigError, match=text):
        TfShadowRelay(node_name='tf_shadow_relay_refused', context=ros.context,
                      parameter_overrides=flatten_parameters(params))
    helper = ros.make_node('shadow_refusal_helper')
    time.sleep(0.3)
    for topic in (params['shadow']['output_tf_topic'],
                  params['shadow']['output_tf_static_topic']):
        assert helper.count_publishers(topic) == 0
