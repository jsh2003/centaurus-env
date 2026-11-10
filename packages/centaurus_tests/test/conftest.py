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
Pytest configuration for centaurus_tests (SD5.6).

Sets the multiprocessing start method to 'spawn': the ament flake8 linter starts worker
processes, and forking a process that still runs DDS / executor threads from the ROS tests can
deadlock (observed on the VM as a 300 s hang). 'spawn' starts clean interpreters instead.

Called by: pytest. Calls: multiprocessing.
Deliberately NOT done here: no fixtures (test_doubles.py defines its own ros fixture).

Owner role: verification (Rico).
Units and frames: none (no physical quantities in this file).
"""

import multiprocessing

multiprocessing.set_start_method('spawn', force=True)
