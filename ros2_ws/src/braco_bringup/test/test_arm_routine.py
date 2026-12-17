# Copyright 2026 SEA:ME Team 2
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
scripts/arm_routine.sh stops the launch on SIGTERM (docker stop), with a fake `ros2`.

The fake is a bash script that ends on SIGINT. Like ros2 launch, it cannot catch a SIGINT that was
ignored when it started: then it runs on, and Docker would kill the container.
"""

import os
from pathlib import Path
import signal
import subprocess

ROUTINE = Path(__file__).resolve().parents[1] / 'scripts' / 'arm_routine.sh'
FAKE_ROS2 = """#!/usr/bin/env bash
trap 'echo "launch: interrupted"; exit 0' INT
echo "launch: $*"
while :; do sleep 0.1; done
"""


def test_sigterm_interrupts_the_launch(tmp_path):
    """End the launch with SIGINT, and then the script, within Docker's 20 s."""
    fake = tmp_path / 'ros2'
    fake.write_text(FAKE_ROS2)
    fake.chmod(0o755)
    env = dict(os.environ, PATH=f'{tmp_path}:{os.environ["PATH"]}', SIM='false')
    # Its own session, to end the fake too if the script hangs
    routine = subprocess.Popen(['bash', str(ROUTINE), 'port:=/dev/null'], env=env, text=True,
                               stdout=subprocess.PIPE, start_new_session=True)
    lines = []
    for line in routine.stdout:
        lines.append(line.strip())
        if line.startswith('launch:'):
            break
    assert lines[-1] == 'launch: launch braco_bringup braco.launch.py sim:=false port:=/dev/null'
    routine.send_signal(signal.SIGTERM)
    try:
        out, _ = routine.communicate(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(routine.pid, signal.SIGKILL)
        raise
    assert 'launch: interrupted' in out
    assert routine.returncode == 0
