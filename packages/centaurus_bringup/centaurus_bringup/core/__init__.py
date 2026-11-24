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
Pure-Python logic of centaurus_bringup without ROS imports (CLAUDE.md §5 design rules).

tf_merge: static TF set and stamp-age monitor of the RViz digital shadow.
shadow_config: shadow configuration, its validation and the RViz file check.

Owner role: bringup / common ROS 2 environment (Hof; Lartey for the Digital Twin).
Units and frames: see the modules.
"""
