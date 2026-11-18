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
L1 tests for centaurus_base.core.proximity, the LiDAR proximity stop (ADR-010, SR-2, SR-4).

The module is implemented, so these tests are active (no xfail). The geometry below is a test
fixture, NOT the robot: footprint x -0.50 .. 0.50 m, y -0.40 .. 0.40 m, LiDAR at (0.39, 0) m
facing forward with a usable field of view of -135 .. 135 deg (the real values are TODO VERIFY
in the target YAML). Scans are built from base-frame points, one ray per point.
Edge cases: no / stale / invalid scan, blind directions (backwards, sideways), rotation sweep,
points inside the footprint (self-hits), readings below range_min and -inf, NaN, rays outside
the usable field of view, reversed scan direction, non-finite commands.

Called by: pytest (colcon test). Calls: centaurus_base.core.proximity.
Units and frames: m, rad, m/s, rad/s, s; base frame = base_link.
Deliberately NOT done here: no ROS (L1), no node integration (ADR-010, pending).

Owner role: base motion layer (Lartey) (module under test), behaviour owned by safety (Rico).
"""

import math

from centaurus_base.core.controller import Twist2D
from centaurus_base.core.proximity import (check_config, Footprint, ProximityConfig,
                                           ProximityGuard, ScanSample)
import pytest

N_RAYS = 1081
ANGLE_MIN = math.radians(-135.0)
ANGLE_INC = math.radians(0.25)
LIDAR_X = 0.39
NOW = 1000.0
FORWARD = Twist2D(vx=0.1)


def make_config(**changes) -> ProximityConfig:
    """Return the fixture configuration with some fields replaced."""
    values = {
        'footprint': Footprint(-0.50, 0.50, -0.40, 0.40),
        'lidar_x_m': LIDAR_X, 'lidar_y_m': 0.0, 'lidar_yaw_rad': 0.0,
        'usable_angle_min_rad': math.radians(-135.0),
        'usable_angle_max_rad': math.radians(135.0),
        'stop_distance_m': 0.50, 'lateral_margin_m': 0.10, 'min_hits': 3,
        'scan_timeout_s': 0.25, 'linear_deadband_mps': 0.01, 'angular_deadband_radps': 0.01,
        'allow_unmonitored_rotation': True}
    values.update(changes)
    return ProximityConfig(**values)


def make_scan(points=(), ranges_override=None, reverse=False) -> ScanSample:
    """Return a scan with no return (+inf) except one ray per base-frame point."""
    ranges = [math.inf] * N_RAYS
    for x, y in points:
        angle = math.atan2(y, x - LIDAR_X)
        index = round((angle - ANGLE_MIN) / ANGLE_INC)
        ranges[index] = min(ranges[index], math.hypot(x - LIDAR_X, y))
    for index, value in (ranges_override or {}).items():
        ranges[index] = value
    if reverse:
        return ScanSample(tuple(reversed(ranges)), -ANGLE_MIN, -ANGLE_INC, 0.02, 10.0)
    return ScanSample(tuple(ranges), ANGLE_MIN, ANGLE_INC, 0.02, 10.0)


def ray_index(angle_deg: float) -> int:
    """Return the index of the ray at angle_deg in the LiDAR frame."""
    return round((math.radians(angle_deg) - ANGLE_MIN) / ANGLE_INC)


def wall_across(x: float, y_from: float, y_to: float, step: float = 0.01):
    """Return points of a wall at constant x between y_from and y_to [m]."""
    count = int(round((y_to - y_from) / step)) + 1
    return [(x, y_from + i * step) for i in range(count)]


def guard_with(points=(), config=None, **scan_options) -> ProximityGuard:
    """Return a guard that has just received a scan with these points."""
    guard = ProximityGuard(config or make_config())
    guard.feed_scan(make_scan(points, **scan_options), NOW)
    return guard


def test_placeholder_geometry_is_refused():
    """
    Refuse the all-zero placeholders of the YAML (TODO VERIFY), naming each problem.

    Requirement: SR-2 (the guard must not run on invented geometry).
    """
    config = make_config(footprint=Footprint(0.0, 0.0, 0.0, 0.0), usable_angle_min_rad=0.0,
                         usable_angle_max_rad=0.0)
    result = check_config(config)
    assert not result.ok
    assert 'footprint' in result.reason
    assert 'field of view' in result.reason
    with pytest.raises(ValueError, match='footprint'):
        ProximityGuard(config)


@pytest.mark.parametrize('changes, word', [
    ({'lidar_x_m': 0.55}, 'inside the footprint'),
    ({'stop_distance_m': 0.0}, 'stop_distance_m'),
    ({'min_hits': 0}, 'min_hits'),
    ({'scan_timeout_s': math.nan}, 'scan_timeout_s'),
    ({'allow_unmonitored_rotation': 'true'}, 'allow_unmonitored_rotation')])
def test_invalid_settings_are_refused(changes, word):
    """Refuse a LiDAR outside the footprint and invalid numbers or flags with the setting name."""
    result = check_config(make_config(**changes))
    assert not result.ok
    assert word in result.reason


def test_valid_settings_are_accepted():
    """Accept the fixture configuration."""
    assert check_config(make_config()).ok


def test_standing_still_needs_no_scan():
    """Allow a zero command without any scan: people may walk around a robot that stands still."""
    guard = ProximityGuard(make_config())
    assert guard.check(Twist2D(), NOW).ok
    assert guard.check(Twist2D(vx=0.005, wz=0.005), NOW).ok  # inside both deadbands


def test_motion_without_scan_is_refused():
    """
    Refuse motion before the first scan arrived (fail-safe).

    Requirement: SR-5 (missing input = stop).
    """
    result = ProximityGuard(make_config()).check(FORWARD, NOW)
    assert not result.ok
    assert 'no scan' in result.reason


def test_stale_scan_is_refused_boundary_inclusive():
    """Accept a scan exactly scan_timeout_s old, refuse an older one with the measured gap."""
    guard = guard_with()
    assert guard.check(FORWARD, NOW + 0.25).ok
    result = guard.check(FORWARD, NOW + 0.30)
    assert not result.ok
    assert 'stale: 0.30 s > 0.25 s' in result.reason


def test_invalid_scan_is_refused():
    """Refuse motion after a malformed scan (zero increment) instead of crashing."""
    guard = ProximityGuard(make_config())
    guard.feed_scan(ScanSample((1.0,) * 10, 0.0, 0.0, 0.02, 10.0), NOW)
    result = guard.check(FORWARD, NOW)
    assert not result.ok
    assert 'invalid scan' in result.reason


def test_clear_path_forward_is_ok():
    """Allow forward motion when nothing is in front."""
    assert guard_with().check(FORWARD, NOW).ok


def test_obstacle_ahead_stops_with_distance():
    """
    Stop for an obstacle 0.30 m ahead of the front edge (stop distance 0.50 m).

    Requirement: SR-2 (proposed proximity stop), reason given (CLAUDE.md §2).
    """
    result = guard_with(wall_across(0.80, -0.05, 0.05)).check(FORWARD, NOW)
    assert not result.ok
    assert 'proximity stop' in result.reason
    assert 'nearest 0.30 m' in result.reason


def test_obstacle_beyond_stop_distance_is_ok():
    """Ignore an obstacle 0.60 m ahead of the front edge (outside the monitored corridor)."""
    assert guard_with(wall_across(1.10, -0.05, 0.05)).check(FORWARD, NOW).ok


def test_obstacle_beside_the_corridor_is_ok_for_straight_driving():
    """Ignore points ahead but outside the corridor width (footprint + 0.10 m margin)."""
    assert guard_with(wall_across(0.80, 0.55, 0.65)).check(FORWARD, NOW).ok


def test_fewer_than_min_hits_is_ok():
    """Ignore two isolated points (min_hits = 3 filters single-ray noise)."""
    assert guard_with([(0.80, 0.0), (0.85, 0.02)]).check(FORWARD, NOW).ok


def test_driving_backwards_is_refused_as_blind():
    """
    Refuse backward motion: the corridor behind the robot is outside the LiDAR view.

    Requirement: team decision 18 Nov (blind sector -> refuse with a reason, never allow).
    """
    result = guard_with().check(Twist2D(vx=-0.1), NOW)
    assert not result.ok
    assert 'blind sector' in result.reason
    assert 'travel direction 180 deg' in result.reason


def test_driving_sideways_is_refused_because_the_rear_half_is_blind():
    """Refuse pure sideways motion: the rear part of the side corridor is behind 135 deg."""
    result = guard_with().check(Twist2D(vy=0.1), NOW)
    assert not result.ok
    assert 'blind sector' in result.reason


def test_moderately_angled_forward_motion_is_ok():
    """Allow forward motion 20 deg to the left on a clear path (corridor fully visible)."""
    command = Twist2D(vx=0.1 * math.cos(math.radians(20)), vy=0.1 * math.sin(math.radians(20)))
    assert guard_with().check(command, NOW).ok


def test_rotation_stops_for_a_point_in_the_swept_circle():
    """
    Stop a rotation for a point beside the robot that a corner would hit.

    The same point does not block straight forward driving (outside the corridor).
    """
    guard = guard_with(wall_across(0.10, 0.55, 0.57))  # 0.15 m left of the side, radius < 0.74 m
    assert guard.check(FORWARD, NOW).ok
    result = guard.check(Twist2D(wz=0.1), NOW)
    assert not result.ok
    assert 'rotation sweep' in result.reason


def test_rotation_is_refused_when_unmonitored_rotation_is_not_allowed():
    """Refuse every rotation above the deadband if allow_unmonitored_rotation is false."""
    guard = guard_with(config=make_config(allow_unmonitored_rotation=False))
    result = guard.check(Twist2D(wz=0.05), NOW)
    assert not result.ok
    assert 'allow_unmonitored_rotation' in result.reason


def test_points_inside_the_footprint_are_ignored():
    """Ignore self-hits inside the footprint for translation and rotation."""
    guard = guard_with(wall_across(0.45, -0.10, 0.10))
    assert guard.check(FORWARD, NOW).ok
    assert guard.check(Twist2D(wz=0.1), NOW).ok


@pytest.mark.parametrize('value', [0.01, -math.inf])
def test_readings_below_range_min_in_the_sector_stop(value):
    """Count readings below range_min and -inf (REP 117: too close) pointing ahead as hits."""
    override = {ray_index(a): value for a in (-1.0, 0.0, 1.0)}
    result = guard_with(ranges_override=override).check(FORWARD, NOW)
    assert not result.ok
    assert 'below range_min' in result.reason


def test_nan_readings_are_ignored():
    """Ignore NaN readings (invalid measurement)."""
    override = {ray_index(a): math.nan for a in (-1.0, 0.0, 1.0)}
    assert guard_with(ranges_override=override).check(FORWARD, NOW).ok


def test_rays_outside_the_usable_field_of_view_are_ignored():
    """Ignore rays outside the usable field of view (e.g. blocked by the robot itself)."""
    points = wall_across(0.20, 0.55, 0.57)  # seen at about 110 deg in the LiDAR frame
    narrow = make_config(usable_angle_min_rad=math.radians(-90.0),
                         usable_angle_max_rad=math.radians(90.0))
    assert not guard_with(points).check(Twist2D(wz=0.1), NOW).ok
    assert guard_with(points, config=narrow).check(Twist2D(wz=0.1), NOW).ok


def test_reversed_scan_direction_gives_the_same_verdict():
    """Handle a negative angle_increment (scan from left to right) like a positive one."""
    points = wall_across(0.80, -0.05, 0.05)
    assert not guard_with(points, reverse=True).check(FORWARD, NOW).ok
    assert guard_with(reverse=True).check(FORWARD, NOW).ok


@pytest.mark.parametrize('command', [Twist2D(vx=math.nan), Twist2D(wz=math.inf)])
def test_non_finite_command_is_refused(command):
    """Refuse a NaN or infinite command instead of treating it as standing still."""
    result = guard_with().check(command, NOW)
    assert not result.ok
    assert 'not finite' in result.reason
