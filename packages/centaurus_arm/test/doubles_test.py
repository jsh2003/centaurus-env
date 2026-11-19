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
Self-tests of the L1 doubles of centaurus_arm (implemented, must pass — no xfail) (SD5.2).

File name *_test.py (not test_*.py) on purpose: test_*.py files hold the TDD logic tests that are
xfail until implemented; this file proves the doubles themselves work.

Owner role: arm motion layer (Lartey) (module under test), reviewed by verification (Rico).
Called by: pytest (colcon test). Calls: test/doubles.py, centaurus_arm.core.ik_backend.
Units and frames: none (no physical quantities in this file).
Deliberately NOT done here: no ROS (L1), no implementation (tests only).
"""

from centaurus_arm.core.ik_backend import IkBackend, IkRequest, NumericIkBackend
from centaurus_arm.core.result import Ok, Refused
from doubles import DEFAULT_FK_POSE, DEFAULT_SOLUTION, FakeIkBackend
import pytest


REQUEST = IkRequest(position_m=(0.4, 0.0, 0.3), tool_axis=(0.0, 0.0, -1.0))


def test_fake_ik_is_substitutable_for_ikbackend():
    """
    Use FakeIkBackend wherever an IkBackend is expected (constructor injection).

    Requirement: VR-1 (L1 test double for the SD5.2 tests).
    """
    assert isinstance(FakeIkBackend(), IkBackend)
    assert isinstance(NumericIkBackend(0.902, [-6.3] * 7, [6.3] * 7), IkBackend)


def test_ikbackend_is_abstract():
    """
    Refuse to instantiate the abstract seam directly.

    Requirement: VR-1 (L1 test double for the SD5.2 tests).
    """
    with pytest.raises(TypeError):
        IkBackend()


def test_fake_ik_returns_scripted_solution_and_records():
    """
    Return the scripted solution and record the request.

    Requirement: VR-1 (L1 test double for the SD5.2 tests).
    """
    fake = FakeIkBackend()
    assert fake.solve(REQUEST) == Ok(DEFAULT_SOLUTION)
    assert fake.requests == [REQUEST]
    assert fake.name == 'fake'


def test_fake_ik_refuses_with_reason():
    """
    Refuse with the scripted reason when no solution is configured.

    Requirement: VR-1 (L1 test double for the SD5.2 tests).
    """
    fake = FakeIkBackend(solution=None, reason='out of reach')
    result = fake.solve(REQUEST)
    assert isinstance(result, Refused) and not result.ok
    assert result.reason == 'out of reach'


def test_fake_ik_queue_takes_precedence():
    """
    Return queued answers in order, then fall back to the default.

    Requirement: VR-1 (L1 test double for the SD5.2 tests).
    """
    fake = FakeIkBackend()
    fake.queue(Refused('first'), Ok((1.0,) * 7))
    assert fake.solve(REQUEST) == Refused('first')
    assert fake.solve(REQUEST) == Ok((1.0,) * 7)
    assert fake.solve(REQUEST) == Ok(DEFAULT_SOLUTION)


def test_result_types_expose_ok_flag():
    """
    Expose ok = True / False on the shared result types.

    Requirement: VR-1 (L1 test double for the SD5.2 tests).
    """
    assert Ok(3).ok and Ok(3).value == 3
    assert not Refused('x').ok and Refused('x').reason == 'x'


def test_fake_ik_scripted_end_effector_pose():
    """Return the scripted FK pose, record the joints, and refuse when no pose is scripted."""
    fake = FakeIkBackend()
    assert fake.end_effector_pose(DEFAULT_SOLUTION).value == DEFAULT_FK_POSE
    assert fake.fk_requests == [DEFAULT_SOLUTION]
    fake.fk_pose = None
    assert not fake.end_effector_pose(DEFAULT_SOLUTION).ok
