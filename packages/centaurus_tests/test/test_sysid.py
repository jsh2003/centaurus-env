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
L1 tests of the sysid tools (SD5.3, SR-3): profiles, step fit, gap comparison.

Written with the implementation (19 Nov). Called by: pytest (colcon test).
Calls: centaurus_tests.sysid (no ROS objects are created).
Owner role: base motion layer (Lartey) with Hof; reviewed by verification (Rico).
Units and frames: s, m/s, rad/s.
"""

import math

from centaurus_tests.sysid.analyse_steps import fit_all, fit_step, StepModel
from centaurus_tests.sysid.gap_report import compare_models, drift_per_metre
from centaurus_tests.sysid.record_profiles import profile_set, step_profile
import pytest


def test_step_profile_rest_step_rest():
    """Return rest, step on the axis, rest."""
    rest, step, after = step_profile('y', 0.05, hold_s=4.0, rest_s=2.0)
    assert (rest.duration_s, step.duration_s, after.duration_s) == (2.0, 4.0, 2.0)
    assert (step.vx, step.vy, step.wz) == (0.0, 0.05, 0.0)


@pytest.mark.parametrize('axis, amplitude', [('x', 0.11), ('yaw', -0.15), ('z', 0.05)])
def test_step_profile_refuses_above_the_limit_or_unknown_axis(axis, amplitude):
    """Refuse a step above 0.1 m/s / 0.1 rad/s with a reason, and an unknown axis (SR-3)."""
    with pytest.raises(ValueError):
        step_profile(axis, amplitude)


@pytest.mark.parametrize('name', ['S1', 'S2', 'S4'])
def test_profiles_stay_inside_the_limits(name):
    """Keep every segment of S1, S2, S4 at or below 0.1 m/s (norm) and 0.089 rad/s."""
    segments = profile_set(name)
    assert segments
    for s in segments:
        assert math.hypot(s.vx, s.vy) <= 0.1 + 1e-12 and abs(s.wz) <= 0.089 + 1e-12
    with pytest.raises(ValueError):
        profile_set('S3')


def _first_order(gain=0.9, tau=0.4, dead=0.1, amplitude=0.1, dt=0.02):
    t = [i * dt for i in range(-10, 300)]
    command = [amplitude if ti >= 0.0 else 0.0 for ti in t]
    response = [0.0 if ti < dead else gain * amplitude * (1 - math.exp(-(ti - dead) / tau))
                for ti in t]
    return t, command, response


def test_fit_step_recovers_a_first_order_model():
    """Recover gain, time constant and dead time of a synthetic first-order step."""
    model = fit_step(*_first_order())
    assert model.gain == pytest.approx(0.9, abs=0.01)
    assert model.dead_time_s == pytest.approx(0.1, abs=0.03)
    assert model.time_constant_s == pytest.approx(0.4, abs=0.05)


def test_fit_step_refuses_bad_input():
    """Raise for different lengths and for a command without a step."""
    with pytest.raises(ValueError):
        fit_step([0.0, 1.0], [0.0], [0.0, 0.0])
    with pytest.raises(ValueError):
        fit_step([0.0, 1.0, 2.0], [0.0] * 3, [0.0] * 3)


def test_fit_all_splits_the_steps_of_a_recording():
    """Find one step per axis segment in a record_profiles-like table."""
    t, command, response = _first_order()
    rows = [{'t_s': ti, 'cmd_vx': c, 'cmd_vy': 0.0, 'cmd_wz': 0.0, 'odom_vx': r,
             'odom_vy': 0.0, 'odom_wz': 0.0} for ti, c, r in zip(t, command, response)]
    fits = fit_all(rows)
    assert [(axis, amplitude) for axis, amplitude, _ in fits] == [('x', 0.1)]


def test_compare_models_and_drift():
    """Report relative gain and tau differences and the drift per metre."""
    diff = compare_models(StepModel(1.0, 0.5, 0.1), StepModel(0.9, 0.6, 0.15))
    assert diff['gain_rel'] == pytest.approx(-0.1)
    assert diff['tau_rel'] == pytest.approx(0.2)
    assert diff['dead_time_abs_s'] == pytest.approx(0.05)
    assert drift_per_metre(2.06, 2.0) == pytest.approx(0.03)
    with pytest.raises(ValueError):
        drift_per_metre(1.0, 0.0)
