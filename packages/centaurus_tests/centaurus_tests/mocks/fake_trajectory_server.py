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
Compatibility alias of centaurus_tests.doubles.fake_trajectory_server (SD5.6).

The SD5.1 file list names both a mocks/ and a doubles/ folder for the same L2 test doubles. The
implementation lives ONLY in centaurus_tests/doubles/fake_trajectory_server.py; this module
re-exports it so both import paths work and there is exactly one copy of the code. New code should
import from centaurus_tests.doubles.

Called by: code that imports centaurus_tests.mocks.fake_trajectory_server.
Calls: centaurus_tests.doubles.fake_trajectory_server.
Deliberately NOT done here: any logic.

Owner role: verification (Rico).
Units and frames: none (no physical quantities in this file).
"""

from centaurus_tests.doubles.fake_trajectory_server import FakeTrajectoryServer, main

__all__ = ['FakeTrajectoryServer', 'main']
