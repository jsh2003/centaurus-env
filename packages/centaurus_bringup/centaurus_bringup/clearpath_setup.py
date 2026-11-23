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
Prepare and check the Clearpath setup directory of the Digital Twin (D4, FR-2, VR-1).

Owner role: bringup / Digital Twin (Lartey).

What it does:
    The source of the sim's Clearpath setup is versioned in Git
    (centaurus_bringup/clearpath/sim/robot.yaml, installed to
    share/centaurus_bringup/clearpath/sim).
    prepare_setup() copies it into a writable setup directory (default
    ~/.ros/centaurus/clearpath_sim/), where the Clearpath generators write the URDF, SRDF, launch
    and parameter files. centaurus_sim.launch.py calls it before every start, so a `git pull` and a
    rebuild are enough to get the current setup. The console script `clearpath_setup` does the
    same by hand, optionally runs the four generators, and checks the result.

Called by: launch/centaurus_sim.launch.py, humans (`ros2 run centaurus_bringup clearpath_setup`).
Calls: shutil, subprocess (`ros2 run clearpath_generator_common ...` / `clearpath_generator_gz`).

Deliberately NOT done here: never touches ~/clearpath (the old shared setup), never edits generated
    files, never starts Gazebo.
"""

import argparse
import filecmp
import os
import shutil
import subprocess
import sys

from ament_index_python.packages import get_package_share_directory

DEFAULT_SETUP_DIR = os.path.join('~', '.ros', 'centaurus', 'clearpath_sim')
GENERATORS = (
    ('clearpath_generator_common', 'generate_description'),
    ('clearpath_generator_common', 'generate_semantic_description'),
    ('clearpath_generator_gz', 'generate_launch'),
    ('clearpath_generator_gz', 'generate_param'),
)
# Files the generators must have written (relative to the setup directory).
EXPECTED_FILES = (
    'robot.urdf.xacro', 'robot.srdf', 'platform/launch/platform-service.launch.py',
    'platform/config/twist_mux.yaml', 'platform/config/control.yaml',
    'manipulators/config/moveit.yaml',
)
# Content that must be in the generated parameters (ADR-012): own twist_mux input, hard limit.
EXPECTED_CONTENT = (
    ('platform/config/twist_mux.yaml', 'centaurus/cmd_vel'),
    ('platform/config/control.yaml', 'max_velocity: 0.1'),
)


def source_dir() -> str:
    """
    Return the installed source directory of the sim setup (share/.../clearpath/sim).

    Returns
    -------
    str
        Absolute path.

    """
    return os.path.join(get_package_share_directory('centaurus_bringup'), 'clearpath', 'sim')


def setup_dir(path: str = '') -> str:
    """
    Return the absolute setup directory ('' = DEFAULT_SETUP_DIR) with a trailing slash.

    Parameters
    ----------
    path
        Requested directory or ''.

    Returns
    -------
    str
        Absolute path ending in '/' (the Clearpath launches join file names directly).

    """
    full = os.path.abspath(os.path.expanduser(path or DEFAULT_SETUP_DIR))
    return full.rstrip('/') + '/'


def prepare_setup(target: str = '', source: str = '') -> bool:
    """
    Copy robot.yaml from the source into the setup directory if it differs.

    Parameters
    ----------
    target
        Setup directory ('' = DEFAULT_SETUP_DIR).
    source
        Source directory ('' = installed share/centaurus_bringup/clearpath/sim).

    Returns
    -------
    bool
        True if robot.yaml was (re)written.

    Raises
    ------
    ValueError
        If the target is the old shared ~/clearpath directory (must not be changed here).

    """
    target = setup_dir(target)
    if os.path.realpath(target) == os.path.realpath(os.path.expanduser('~/clearpath')):
        raise ValueError('refusing to write into ~/clearpath (shared, outside Git); use the '
                         'default setup directory')
    src = os.path.join(source or source_dir(), 'robot.yaml')
    dst = os.path.join(target, 'robot.yaml')
    os.makedirs(target, exist_ok=True)
    if os.path.isfile(dst) and filecmp.cmp(src, dst, shallow=False):
        return False
    shutil.copyfile(src, dst)
    return True


def run_generators(target: str = '') -> list[str]:
    """
    Run the four Clearpath generators on the setup directory.

    Parameters
    ----------
    target
        Setup directory ('' = DEFAULT_SETUP_DIR).

    Returns
    -------
    list[str]
        One problem per failed generator; empty on success.

    """
    problems = []
    for package, executable in GENERATORS:
        done = subprocess.run(['ros2', 'run', package, executable, '-s', setup_dir(target)],
                              capture_output=True, text=True)
        if done.returncode != 0:
            problems.append(f'{package} {executable} failed: {done.stderr.strip()[-300:]}')
    return problems


def check_setup(target: str = '') -> list[str]:
    """
    Check that the generated setup has the expected files and the ADR-012 parameters.

    Parameters
    ----------
    target
        Setup directory ('' = DEFAULT_SETUP_DIR).

    Returns
    -------
    list[str]
        One problem per missing file or missing content; empty if the setup is complete.

    """
    target = setup_dir(target)
    problems = [f'missing {name} (run the generators)' for name in EXPECTED_FILES
                if not os.path.isfile(os.path.join(target, name))]
    for name, text in EXPECTED_CONTENT:
        path = os.path.join(target, name)
        if os.path.isfile(path):
            with open(path) as handle:
                if text not in handle.read():
                    problems.append(f"{name} does not contain '{text}' (ADR-012)")
    return problems


def main(argv: list[str] | None = None) -> int:
    """
    Prepare (and optionally generate and check) the setup directory; console script.

    Parameters
    ----------
    argv
        Command-line arguments (None = sys.argv[1:]).

    Returns
    -------
    int
        0 on success, 1 if a generator failed or the check found a problem.

    """
    parser = argparse.ArgumentParser(description='Prepare the CENTAURUS Clearpath sim setup.')
    parser.add_argument('--setup-path', default='', help=f'default {DEFAULT_SETUP_DIR}')
    parser.add_argument('--generate', action='store_true',
                        help='also run the Clearpath generators and check the result')
    args = parser.parse_args(argv)
    target = setup_dir(args.setup_path)
    changed = prepare_setup(target)
    print(f"{'wrote' if changed else 'unchanged'}: {target}robot.yaml")
    if not args.generate:
        return 0
    problems = run_generators(target) + check_setup(target)
    for problem in problems:
        print(f'PROBLEM: {problem}')
    if not problems:
        print(f'OK: setup complete in {target}')
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())
