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
LiDAR proximity stop for the base: stop before an obstacle, refuse blind directions (ADR-010).

Owner role: base motion layer (SD5.3); behaviour owned by safety (Rico, SR-2).

Status: PROPOSED and disabled by default (base.proximity.enabled = false). Navigation with LiDAR
    and obstacle avoidance are excluded (Specification V1.3 §6.3). This module never plans around
    anything: it only decides whether the base may move in the commanded direction. It is switched
    on only after the supervisors confirm it in writing and the extended safety guidelines (SR-2)
    cover it. It is an ADDITIONAL measure: the Hokuyo UST-10LX is not a safety-rated scanner, so
    the Ridgeback e-stop chain and the e-stop person stay the primary stop.

What it does:
    check(command, now_s) is called with the velocity base_interface is ABOUT to publish (every
    control cycle, and once at goal start) and returns Ok() or Refused(reason):
    - Translation (speed > linear_deadband_mps): the corridor swept by the footprint in the travel
      direction, from its leading edge to stop_distance_m beyond it and widened by lateral_margin_m
      on both sides, must lie completely inside the usable LiDAR field of view and range (else
      refused: blind sector), and must contain fewer than min_hits points.
    - Rotation (|wz| > angular_deadband_radps): fewer than min_hits points outside the footprint
      may lie inside the swept circle (largest corner radius + lateral_margin_m). The part of that
      circle behind the LiDAR is never visible: rotation is refused unless
      allow_unmonitored_rotation is true, and then only the visible part is checked. With false,
      heading corrections above the deadband are refused too.
    - Any motion: the last scan is at most scan_timeout_s old (boundary inclusive) and valid.
    No motion (both components inside their deadbands) gives Ok(): people may walk around a robot
    that stands still. Nothing is latched here: base_interface feeds a Refused into its watchdog
    latch (SR-4), so a stop needs an operator restart (a new goal), and a new goal is accepted only
    if check() is Ok for its first command.

Readings (sensor_msgs/LaserScan, REP 117):
    Only rays inside the usable field of view are used (rays blocked by the robot itself are
    excluded by configuration). NaN (invalid) and +inf (no return) are ignored; finite values
    above range_max are ignored; -inf (too close) and finite values below range_min (sensor
    covered, object too close, or an error code) count as hits when the ray points into the
    monitored area (conservative).

Called by: base_interface_node (control timer, goal start); integration pending (ADR-010).
Calls: math, centaurus_base.core.controller.Twist2D, centaurus_base.core.result.

Frames and units: base frame = base_link (x forward, y left, z up, counter-clockwise yaw); the
    rotation centre is the base_link origin. LiDAR pose and usable field of view from the target
    YAML (stored here in rad), footprint from common.yaml. m, rad, s, m/s, rad/s.

Deliberately NOT done here: no path planning, no avoidance, no speed scaling (refuse, never clip,
    CLAUDE.md §2), no tf2, no ROS message conversion (the node converts LaserScan to ScanSample).
"""

from dataclasses import dataclass
import math

from centaurus_base.core.controller import Twist2D
from centaurus_base.core.result import Ok, Refused, Result


@dataclass(frozen=True)
class Footprint:
    """
    Rectangle around the platform outline at the LiDAR height, in the base frame.

    Attributes
    ----------
    x_min_m
        Rear edge [m].
    x_max_m
        Front edge [m].
    y_min_m
        Right edge [m].
    y_max_m
        Left edge [m].

    """

    x_min_m: float
    x_max_m: float
    y_min_m: float
    y_max_m: float

    def corners(self) -> tuple[tuple[float, float], ...]:
        """
        Return the four corners, counter-clockwise from rear right.

        Returns
        -------
        tuple
            Four (x, y) corners [m] in the base frame.

        """
        return ((self.x_min_m, self.y_min_m), (self.x_max_m, self.y_min_m),
                (self.x_max_m, self.y_max_m), (self.x_min_m, self.y_max_m))

    def contains(self, x: float, y: float) -> bool:
        """
        Return True if the point lies inside the rectangle or on its edge.

        Parameters
        ----------
        x
            Point x [m] in the base frame.
        y
            Point y [m] in the base frame.

        Returns
        -------
        bool
            True if the point is inside the footprint (edges included).

        """
        return self.x_min_m <= x <= self.x_max_m and self.y_min_m <= y <= self.y_max_m


@dataclass(frozen=True)
class ProximityConfig:
    """
    Settings of the proximity stop (base.proximity.* in the YAML; angles converted to rad).

    Attributes
    ----------
    footprint
        Platform outline at the LiDAR height (common.yaml, TODO VERIFY).
    lidar_x_m
        LiDAR position x [m] in the base frame (target YAML).
    lidar_y_m
        LiDAR position y [m] in the base frame (target YAML).
    lidar_yaw_rad
        LiDAR heading [rad] in the base frame (target YAML).
    usable_angle_min_rad
        Smallest trusted ray angle [rad] in the LiDAR frame (target YAML, measured in the lab).
    usable_angle_max_rad
        Largest trusted ray angle [rad] in the LiDAR frame.
    stop_distance_m
        Monitored length beyond the leading edge of the footprint [m].
    lateral_margin_m
        Widening of the corridor on both sides and of the rotation sweep [m].
    min_hits
        Number of points (or too-close readings) that trigger a stop [-], >= 1.
    scan_timeout_s
        Maximum age of the last scan during motion [s].
    linear_deadband_mps
        Translation at or below this speed is not checked [m/s].
    angular_deadband_radps
        Rotation at or below this yaw rate is not checked [rad/s].
    allow_unmonitored_rotation
        True = rotation is allowed with only the visible part of the sweep checked.

    """

    footprint: Footprint
    lidar_x_m: float
    lidar_y_m: float
    lidar_yaw_rad: float
    usable_angle_min_rad: float
    usable_angle_max_rad: float
    stop_distance_m: float
    lateral_margin_m: float
    min_hits: int
    scan_timeout_s: float
    linear_deadband_mps: float
    angular_deadband_radps: float
    allow_unmonitored_rotation: bool


@dataclass(frozen=True)
class ScanSample:
    """
    The fields of one sensor_msgs/LaserScan that the guard needs.

    Attributes
    ----------
    ranges
        Measured ranges [m]; ray i points at angle_min_rad + i * angle_increment_rad.
    angle_min_rad
        Angle of the first ray [rad] in the LiDAR frame.
    angle_increment_rad
        Angle between rays [rad]; may be negative.
    range_min_m
        Smallest valid range [m].
    range_max_m
        Largest valid range [m].

    """

    ranges: tuple[float, ...]
    angle_min_rad: float
    angle_increment_rad: float
    range_min_m: float
    range_max_m: float


def check_config(config: ProximityConfig) -> Result:
    """
    Check the settings before the guard is used.

    Parameters
    ----------
    config
        The settings to check.

    Returns
    -------
        Ok(config), or Refused listing every problem, one per line, e.g.
        'footprint is empty or a placeholder: ... (TODO VERIFY from the URDF collision model)'.

    """
    problems = []
    footprint = config.footprint
    numbers = {
        'footprint.x_min_m': footprint.x_min_m, 'footprint.x_max_m': footprint.x_max_m,
        'footprint.y_min_m': footprint.y_min_m, 'footprint.y_max_m': footprint.y_max_m,
        'lidar_x_m': config.lidar_x_m, 'lidar_y_m': config.lidar_y_m,
        'lidar_yaw_rad': config.lidar_yaw_rad,
        'usable_angle_min_rad': config.usable_angle_min_rad,
        'usable_angle_max_rad': config.usable_angle_max_rad,
        'stop_distance_m': config.stop_distance_m, 'lateral_margin_m': config.lateral_margin_m,
        'scan_timeout_s': config.scan_timeout_s,
        'linear_deadband_mps': config.linear_deadband_mps,
        'angular_deadband_radps': config.angular_deadband_radps}
    for name, number in numbers.items():
        if isinstance(number, bool) or not isinstance(number, (int, float)) \
                or not math.isfinite(number):
            problems.append(f'{name} = {number!r} is not a finite number')
    if problems:
        return Refused('\n'.join(problems))

    if not (footprint.x_max_m > footprint.x_min_m and footprint.y_max_m > footprint.y_min_m):
        problems.append(
            'footprint is empty or a placeholder: '
            f'x {footprint.x_min_m} .. {footprint.x_max_m} m, '
            f'y {footprint.y_min_m} .. {footprint.y_max_m} m '
            '(TODO VERIFY from the URDF collision model)')
    elif not (footprint.x_min_m < config.lidar_x_m < footprint.x_max_m
              and footprint.y_min_m < config.lidar_y_m < footprint.y_max_m):
        problems.append(
            f'LiDAR at ({config.lidar_x_m}, {config.lidar_y_m}) m must lie strictly inside the '
            'footprint (the corridor geometry assumes it)')
    span = config.usable_angle_max_rad - config.usable_angle_min_rad
    if not span > 0.0:
        problems.append(
            'usable LiDAR field of view '
            f'{math.degrees(config.usable_angle_min_rad):.1f} .. '
            f'{math.degrees(config.usable_angle_max_rad):.1f} deg is empty or a placeholder '
            '(TODO VERIFY in the lab: rays not blocked by the robot itself)')
    elif span > 2.0 * math.pi:
        problems.append(f'usable LiDAR field of view spans {math.degrees(span):.1f} deg > 360 deg')
    if not config.stop_distance_m > 0.0:
        problems.append(f'stop_distance_m = {config.stop_distance_m} must be > 0')
    if not config.lateral_margin_m >= 0.0:
        problems.append(f'lateral_margin_m = {config.lateral_margin_m} must be >= 0')
    if isinstance(config.min_hits, bool) or not isinstance(config.min_hits, int) \
            or config.min_hits < 1:
        problems.append(f'min_hits = {config.min_hits!r} must be an integer >= 1')
    if not config.scan_timeout_s > 0.0:
        problems.append(f'scan_timeout_s = {config.scan_timeout_s} must be > 0')
    if not config.linear_deadband_mps >= 0.0:
        problems.append(f'linear_deadband_mps = {config.linear_deadband_mps} must be >= 0')
    if not config.angular_deadband_radps >= 0.0:
        problems.append(f'angular_deadband_radps = {config.angular_deadband_radps} must be >= 0')
    if not isinstance(config.allow_unmonitored_rotation, bool):
        problems.append(
            f'allow_unmonitored_rotation = {config.allow_unmonitored_rotation!r} must be a bool')
    return Refused('\n'.join(problems)) if problems else Ok(config)


class ProximityGuard:
    """Check one velocity command against the latest LiDAR scan (no latch, see module doc)."""

    def __init__(self, config: ProximityConfig) -> None:
        """
        Create the guard without a scan (motion is refused until the first scan arrives).

        Parameters
        ----------
        config
            Settings; checked with check_config.

        Raises
        ------
        ValueError
            If check_config refuses the settings (the message lists every problem).

        """
        checked = check_config(config)
        if not checked.ok:
            raise ValueError(checked.reason)
        self.config = config
        self._cos = math.cos(config.lidar_yaw_rad)
        self._sin = math.sin(config.lidar_yaw_rad)
        self._sweep_radius_m = (max(math.hypot(x, y) for x, y in config.footprint.corners())
                                + config.lateral_margin_m)
        self._scan_time_s: float | None = None
        self._scan_problem = ''
        self._points: tuple[tuple[float, float], ...] = ()  # base frame [m]
        self._short_rays: tuple[float, ...] = ()            # LiDAR-frame angles [rad]
        self._view = (0.0, 0.0)                             # trusted angles [rad], LiDAR frame
        self._range_max_m = 0.0

    def feed_scan(self, scan: ScanSample, now_s: float) -> None:
        """
        Store a scan and its arrival time (monotonic clock).

        Parameters
        ----------
        scan
            The new scan.
        now_s
            Arrival time [s].

        """
        self._scan_time_s = now_s
        self._points, self._short_rays = (), ()
        self._scan_problem = _scan_problem(scan)
        if self._scan_problem:
            return
        count = len(scan.ranges)
        first = scan.angle_min_rad
        last = first + (count - 1) * scan.angle_increment_rad
        low = max(min(first, last), self.config.usable_angle_min_rad)
        high = min(max(first, last), self.config.usable_angle_max_rad)
        if not high > low:
            self._scan_problem = (
                f'scan covers {math.degrees(min(first, last)):.1f} .. '
                f'{math.degrees(max(first, last)):.1f} deg, no overlap with the usable field of '
                'view')
            return
        points, short_rays = [], []
        for index, distance in enumerate(scan.ranges):
            angle = first + index * scan.angle_increment_rad
            if not low <= angle <= high or math.isnan(distance) or distance == math.inf:
                continue
            if distance < scan.range_min_m:  # includes -inf (REP 117: too close)
                short_rays.append(angle)
            elif distance <= scan.range_max_m:
                px, py = distance * math.cos(angle), distance * math.sin(angle)
                points.append((self.config.lidar_x_m + self._cos * px - self._sin * py,
                               self.config.lidar_y_m + self._sin * px + self._cos * py))
        self._points, self._short_rays = tuple(points), tuple(short_rays)
        self._view = (low, high)
        self._range_max_m = scan.range_max_m

    def check(self, command: Twist2D, now_s: float) -> Result:
        """
        Decide whether the command may be published now.

        Parameters
        ----------
        command
            Body-frame velocity that base_interface is about to publish.
        now_s
            Current time [s], same clock as feed_scan.

        Returns
        -------
            Ok(), or Refused(reason), e.g. 'LiDAR proximity stop: 11 points, nearest 0.30 m ahead
            of the footprint in travel direction 0 deg (stop distance 0.50 m)'.

        """
        if not all(math.isfinite(v) for v in (command.vx, command.vy, command.wz)):
            return Refused(f'LiDAR proximity stop: command {command} is not finite')
        config = self.config
        speed = math.hypot(command.vx, command.vy)
        translating = speed > config.linear_deadband_mps
        rotating = abs(command.wz) > config.angular_deadband_radps
        if not (translating or rotating):
            return Ok()
        if self._scan_time_s is None:
            return Refused('LiDAR proximity stop: no scan received yet')
        age = now_s - self._scan_time_s
        if age > config.scan_timeout_s:
            return Refused(
                f'LiDAR proximity stop: scan stale: {age:.2f} s > {config.scan_timeout_s:.2f} s')
        if self._scan_problem:
            return Refused(f'LiDAR proximity stop: invalid scan: {self._scan_problem}')
        reasons = []
        if translating:
            reasons.append(self._check_translation(command.vx / speed, command.vy / speed))
        if rotating:
            reasons.append(self._check_rotation())
        reasons = [reason for reason in reasons if reason]
        return Refused('; '.join(reasons)) if reasons else Ok()

    def _check_translation(self, dx: float, dy: float) -> str:
        """
        Check the corridor ahead of the footprint in the unit direction (dx, dy).

        Parameters
        ----------
        dx
            Travel direction x component [-] in the base frame.
        dy
            Travel direction y component [-] in the base frame.

        Returns
        -------
        str
            Empty if the corridor is visible and clear, else the reason.

        """
        config = self.config
        nx, ny = -dy, dx
        corners = config.footprint.corners()
        lead = max(x * dx + y * dy for x, y in corners)
        far = lead + config.stop_distance_m
        side_low = min(x * nx + y * ny for x, y in corners) - config.lateral_margin_m
        side_high = max(x * nx + y * ny for x, y in corners) + config.lateral_margin_m
        corridor = [(along * dx + side * nx, along * dy + side * ny)
                    for along in (lead, far) for side in (side_low, side_high)]
        direction_deg = math.degrees(math.atan2(dy, dx))
        low, high, reach = self._seen_interval(corridor)
        if not self._inside_view(low, high) or reach > self._range_max_m:
            return (f'LiDAR blind sector: travel direction {direction_deg:.0f} deg needs '
                    f'{math.degrees(low):.0f} .. {math.degrees(high):.0f} deg up to {reach:.2f} m '
                    'in the LiDAR frame, usable field of view is '
                    f'{math.degrees(self._view[0]):.0f} .. {math.degrees(self._view[1]):.0f} deg '
                    f'up to {self._range_max_m:.2f} m')
        hits, nearest = 0, math.inf
        for x, y in self._points:
            along = x * dx + y * dy
            if lead < along <= far and side_low <= x * nx + y * ny <= side_high:
                hits += 1
                nearest = min(nearest, along - lead)
        short = sum(1 for angle in self._short_rays if _angle_between(angle, low, high))
        if hits + short < config.min_hits:
            return ''
        found = _hit_text(hits, nearest, 'ahead of the footprint', short)
        return (f'LiDAR proximity stop: {found} in travel direction {direction_deg:.0f} deg '
                f'(stop distance {config.stop_distance_m:.2f} m)')

    def _check_rotation(self) -> str:
        """
        Check the circle swept by the footprint corners during a rotation.

        Returns
        -------
        str
            Empty if the visible part of the sweep is clear and rotation is allowed, else the
            reason.

        """
        config = self.config
        if not config.allow_unmonitored_rotation:
            return ('LiDAR blind sector: a rotation sweeps the area behind the LiDAR, which it '
                    'cannot see (base.proximity.allow_unmonitored_rotation = false)')
        hits, nearest = 0, math.inf
        for x, y in self._points:
            radius = math.hypot(x, y)
            if radius <= self._sweep_radius_m and not config.footprint.contains(x, y):
                hits += 1
                nearest = min(nearest, radius)
        short = len(self._short_rays)
        if hits + short < config.min_hits:
            return ''
        found = _hit_text(hits, nearest, 'from the rotation centre', short)
        return (f'LiDAR proximity stop: {found} inside the rotation sweep '
                f'(radius {self._sweep_radius_m:.2f} m incl. margin)')

    def _seen_interval(self, points) -> tuple[float, float, float]:
        """
        Return the angles and the distance under which the LiDAR sees a convex polygon.

        The LiDAR lies outside the polygon (check_config keeps it strictly inside the footprint,
        the corridor starts at the leading edge), so the polygon spans less than 180 deg.

        Parameters
        ----------
        points
            Polygon corners (x, y) [m] in the base frame.

        Returns
        -------
        tuple
            (lowest angle, highest angle) [rad] in the LiDAR frame, not wrapped, and the largest
            corner distance [m].

        """
        angles, reach = [], 0.0
        for x, y in points:
            rx, ry = x - self.config.lidar_x_m, y - self.config.lidar_y_m
            ux, uy = self._cos * rx + self._sin * ry, -self._sin * rx + self._cos * ry
            angles.append(math.atan2(uy, ux))
            reach = max(reach, math.hypot(ux, uy))
        offsets = [_wrap(angle - angles[0]) for angle in angles]
        return angles[0] + min(offsets), angles[0] + max(offsets), reach

    def _inside_view(self, low: float, high: float) -> bool:
        """
        Return True if [low, high] lies inside the trusted field of view (modulo 360 deg).

        Parameters
        ----------
        low
            Lowest angle [rad], LiDAR frame.
        high
            Highest angle [rad], LiDAR frame.

        Returns
        -------
        bool
            True if the whole interval is seen.

        """
        view_low, view_high = self._view
        return any(view_low <= low + shift and high + shift <= view_high
                   for shift in (-2.0 * math.pi, 0.0, 2.0 * math.pi))


def _angle_between(angle: float, low: float, high: float) -> bool:
    """
    Return True if angle lies in [low, high] modulo 360 deg.

    Parameters
    ----------
    angle
        Angle to test [rad].
    low
        Lowest angle [rad].
    high
        Highest angle [rad].

    Returns
    -------
    bool
        True if the angle is inside the interval.

    """
    return any(low <= angle + shift <= high for shift in (-2.0 * math.pi, 0.0, 2.0 * math.pi))


def _hit_text(hits: int, nearest: float, where: str, short: int) -> str:
    """
    Describe the points that caused a stop.

    Parameters
    ----------
    hits
        Number of points in the monitored area.
    nearest
        Smallest distance [m] of those points.
    where
        What the distance is measured from, e.g. 'ahead of the footprint'.
    short
        Number of readings below range_min in the monitored area.

    Returns
    -------
    str
        Text such as '11 points, nearest 0.30 m ahead of the footprint'.

    """
    parts = []
    if hits:
        parts.append(f'{hits} points, nearest {nearest:.2f} m {where}')
    if short:
        parts.append(f'{short} readings below range_min (sensor covered or object too close)')
    return ' and '.join(parts)


def _scan_problem(scan: ScanSample) -> str:
    """
    Return why a scan cannot be used, or '' if it can.

    Parameters
    ----------
    scan
        The scan to check.

    Returns
    -------
    str
        Empty if the scan is usable, else the problem.

    """
    if len(scan.ranges) < 2:
        return f'{len(scan.ranges)} rays (need >= 2)'
    if not math.isfinite(scan.angle_min_rad) or not math.isfinite(scan.angle_increment_rad) \
            or scan.angle_increment_rad == 0.0:
        return (f'angle_min {scan.angle_min_rad} rad, angle_increment '
                f'{scan.angle_increment_rad} rad')
    if not (math.isfinite(scan.range_min_m) and math.isfinite(scan.range_max_m)
            and 0.0 <= scan.range_min_m < scan.range_max_m):
        return f'range_min {scan.range_min_m} m, range_max {scan.range_max_m} m'
    return ''


def _wrap(angle: float) -> float:
    """
    Wrap an angle to (-pi, pi] (same convention as geometry.wrap_angle, a stub until SD5.3).

    Parameters
    ----------
    angle
        Angle [rad].

    Returns
    -------
    float
        The same direction in (-pi, pi] [rad].

    """
    wrapped = math.remainder(angle, 2.0 * math.pi)
    return math.pi if wrapped == -math.pi else wrapped
