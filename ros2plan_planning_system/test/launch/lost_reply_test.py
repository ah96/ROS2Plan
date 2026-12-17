#!/usr/bin/env python3
# An action interface asks the knowledge base for its operator when it starts. A reply can get lost
# while the nodes are still discovering each other. The knowledge base of this test leaves the first
# request of each service without an answer, and the action interface has to become ready all the same.

import threading
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions

import pytest

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor

from ros2plan_knowledge_msgs.msg import DomainFormula
from ros2plan_knowledge_msgs.srv import (
    GetDomainOperatorDetailsService,
    GetDomainPredicateDetailsService,
)


@pytest.mark.launch_test
def generate_test_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='ros2plan_planning_system', executable='simulatedAction', output='screen',
            name='ros2plan_interface_undock',
            parameters=[{'knowledge_base': 'ros2plan_knowledge_base',
                         'pddl_action_name': 'undock'}]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestLostReply(unittest.TestCase):

    def test_the_action_interface_asks_again(self):
        rclpy.init()
        base = rclpy.create_node('fake_knowledge_base')
        executor = MultiThreadedExecutor(num_threads=4)
        requests = {'operator': 0, 'predicate': 0}
        end_of_test = threading.Event()

        def first_one_unanswered(kind, fill):
            def callback(request, response):
                requests[kind] += 1
                if requests[kind] == 1:
                    end_of_test.wait()
                fill(request, response)
                return response
            return callback

        def operator(request, response):
            response.op.formula.name = request.name
            response.op.at_start_add_effects = [DomainFormula(name='undocked')]

        def predicate(request, response):
            response.predicate.name = request.name

        def spin():
            try:
                executor.spin()
            except ExternalShutdownException:
                pass

        try:
            group = ReentrantCallbackGroup()
            base.create_service(
                GetDomainOperatorDetailsService, '/ros2plan_knowledge_base/domain/operator_details',
                first_one_unanswered('operator', operator), callback_group=group)
            base.create_service(
                GetDomainPredicateDetailsService,
                '/ros2plan_knowledge_base/domain/predicate_details',
                first_one_unanswered('predicate', predicate), callback_group=group)
            executor.add_node(base)
            threading.Thread(target=spin, daemon=True).start()

            # it subscribes to the dispatched actions once it is ready
            end = time.monotonic() + 25.0
            while base.count_subscribers('/action_dispatch') == 0 and time.monotonic() < end:
                time.sleep(0.2)
            self.assertEqual(requests, {'operator': 2, 'predicate': 2})
            self.assertEqual(base.count_subscribers('/action_dispatch'), 1)
        finally:
            end_of_test.set()
            rclpy.shutdown()
