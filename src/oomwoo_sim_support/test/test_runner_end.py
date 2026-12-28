# Copyright 2026 OOMWOO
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
"""How the coverage regression runner classifies the end of a run."""

import json

from oomwoo_sim_support.coverage_regression_runner import classify_end, CoverageRunner

import rclpy

from std_msgs.msg import Bool, String


def test_a_finished_sweep_is_a_valid_result():
    assert classify_end('sweep_complete', True, False, False) == ('sweep_complete', True)


def test_a_plateau_after_the_job_started_is_a_valid_result():
    assert classify_end('plateau', True, False, False) == ('plateau', True)


def test_a_job_that_never_started_is_not_a_coverage_result():
    # Nav2 never came up: the planner waited for navigate_to_pose, the meter
    # only stamped the spawn point, and the runner hit its plateau timeout
    assert classify_end('plateau', False, False, False) == ('job_never_started', False)
    assert classify_end('wall_timeout', False, False, False) == ('job_never_started', False)


def test_instability_and_a_dead_clock_keep_their_reasons():
    assert classify_end('max_time', True, True, False) == ('sim_unstable', False)
    assert classify_end('max_time', False, True, False) == ('sim_unstable', False)
    assert classify_end('clock_dead', False, False, True) == ('clock_dead', False)


def test_a_job_that_started_but_never_moved_is_not_a_coverage_result():
    # bt_navigator configured but never activated: the planner started its
    # plan, Nav2 rejected every goal, and the meter never counted 0.5 m of path
    assert classify_end('plateau', True, False, False, moved=False) == (
        'robot_never_moved', False)
    assert classify_end('sweep_complete', True, False, False, moved=True) == (
        'sweep_complete', True)
    # the earlier reasons still win
    assert classify_end('plateau', False, False, False, moved=False) == (
        'job_never_started', False)
    assert classify_end('max_time', True, True, False, moved=False) == (
        'sim_unstable', False)


def test_a_pause_is_not_the_end_of_the_sweep():
    rclpy.init()
    runner = CoverageRunner()
    try:
        def says(active, state):
            runner._on_active(Bool(data=active))
            runner._on_status(String(data=json.dumps({'state': state})))
            return runner.sweep_complete and not runner.paused
        assert not says(False, 'waiting')
        assert not says(True, 'cleaning')
        assert not says(False, 'stopping')
        assert not says(False, 'paused')
        assert not says(True, 'cleaning')
        assert says(False, 'done')
    finally:
        runner.destroy_node()
        rclpy.shutdown()
