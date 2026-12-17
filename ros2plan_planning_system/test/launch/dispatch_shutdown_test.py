#!/usr/bin/env python3
# A dispatcher that is stopped in the middle of a plan has to end like any other node. The test
# brings up the planning pipeline without any action interface, so that the first action of the
# plan never ends, dispatches the plan, and shuts everything down while the dispatcher waits.

import os
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_share_directory

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts

import pytest

import rclpy
from rclpy.action import ActionClient

from ros2plan_dispatch_msgs.action import NonBlockingDispatch
from ros2plan_dispatch_msgs.msg import ActionDispatch
from ros2plan_dispatch_msgs.srv import DispatchService

from std_srvs.srv import Empty


@pytest.mark.launch_test
@launch_testing.parametrize('kind, through', [
    ('simple', 'service'), ('simple', 'action'), ('esterel', 'service'), ('esterel', 'action')])
def generate_test_description(kind, through):
    pkg = get_package_share_directory('ros2plan_planning_system')
    common = os.path.join(pkg, 'test', 'pddl', 'turtlebot')
    domain_path = os.path.join(common, 'domain.pddl')
    work = tempfile.mkdtemp(prefix='ros2plan_dispatch_shutdown_')
    problem_path = os.path.join(work, 'problem.pddl')
    popf = os.path.join(pkg, 'common', 'bin', 'popf')
    kb = {'knowledge_base': 'ros2plan_knowledge_base'}

    def node(executable, *parameters, package='ros2plan_planning_system', **kwargs):
        return launch_ros.actions.Node(
            package=package, executable=executable, output='screen', parameters=list(parameters),
            **kwargs)

    dispatcher = node('pddl_{}_plan_dispatcher'.format(kind), kb)
    return launch.LaunchDescription([
        node('knowledgeBase',
             {'domain_path': domain_path,
              'problem_path': os.path.join(common, 'initial_state_problem.pddl')},
             package='ros2plan_knowledge_base', name='ros2plan_knowledge_base'),
        node('problemInterface', kb,
             {'domain_path': domain_path, 'problem_path': problem_path,
              'planning_language': 'PDDL'}),
        node('popf_planner_interface',
             {'use_problem_topic': True, 'domain_path': domain_path, 'problem_path': problem_path,
              'data_path': work + os.sep,
              'planner_command': 'timeout 10 ' + popf + ' DOMAIN PROBLEM'}),
        node('pddl_{}_plan_parser'.format(kind), kb),
        dispatcher,
        launch_testing.actions.ReadyToTest(),
    ]), {'dispatcher': dispatcher, 'through': through}


class TestDispatch(unittest.TestCase):

    def test_an_action_is_dispatched(self, through):
        rclpy.init()
        node = rclpy.create_node('dispatch_shutdown_test')
        try:
            dispatched = []
            node.create_subscription(ActionDispatch, '/action_dispatch', dispatched.append, 10)
            for name in ('/problem_generation_server', '/planning_server', '/parse_plan'):
                client = node.create_client(Empty, name)
                self.assertTrue(client.wait_for_service(timeout_sec=20.0), name)
                future = client.call_async(Empty.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=20.0)
                self.assertTrue(future.done(), name)
                time.sleep(1.0)  # the result goes to the next node by topic
            if through == 'service':
                client = node.create_client(DispatchService, '/dispatch_plan')
                self.assertTrue(client.wait_for_service(timeout_sec=20.0))
                client.call_async(DispatchService.Request())
            else:
                client = ActionClient(node, NonBlockingDispatch, '/dispatch_plan_action')
                self.assertTrue(client.wait_for_server(timeout_sec=20.0))
                client.send_goal_async(NonBlockingDispatch.Goal())
            end = time.monotonic() + 20.0
            while not dispatched and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.2)
            self.assertTrue(dispatched, 'no action was dispatched')
        finally:
            node.destroy_node()
            rclpy.shutdown()


@launch_testing.post_shutdown_test()
class TestDispatcherExit(unittest.TestCase):

    def test_the_dispatcher_ends_without_a_crash(self, proc_info, dispatcher):
        launch_testing.asserts.assertExitCodes(proc_info, process=dispatcher)
