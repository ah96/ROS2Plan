#!/usr/bin/env python3
"""Import and wiring checks for the action interface package.

These modules have no other coverage, so a syntax error or a stale ROS 1 import would
otherwise only surface when someone launches the manager.
"""

from collections import defaultdict
import importlib
import os
import threading
import time

from ament_index_python.packages import get_package_share_directory

from diagnostic_msgs.msg import KeyValue

import pytest

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor

from ros2plan_action_interface.ActionInterfaceManager import ActionInterfaceManager
from ros2plan_action_interface.RPKnowledgeBaseLink import RPKnowledgeBaseLink
from ros2plan_dispatch_msgs.msg import ActionDispatch, ActionFeedback
from ros2plan_knowledge_msgs.msg import DomainFormula
from ros2plan_knowledge_msgs.srv import (
    GetDomainOperatorDetailsService,
    GetDomainPredicateDetailsService,
    KnowledgeUpdateServiceArray,
)

from std_srvs.srv import Trigger

import yaml

MODULES = [
    'ros2plan_action_interface.ActionInterfaceManager',
    'ros2plan_action_interface.BaseActionInterface',
    'ros2plan_action_interface.ServiceActionInterface',
    'ros2plan_action_interface.ActionlibActionInterface',
    'ros2plan_action_interface.FSMActionInterface',
    'ros2plan_action_interface.RPKnowledgeBaseLink',
]


@pytest.mark.parametrize('module', MODULES)
def test_module_imports(module):
    importlib.import_module(module)


@pytest.mark.parametrize('module', MODULES)
def test_no_ros1_imports(module):
    """rospy/actionlib are ROS 1 only; importing them would fail at runtime."""
    source = importlib.import_module(module).__file__
    with open(source) as f:
        text = f.read()
    assert 'import rospy' not in text, '{} still imports rospy'.format(module)


def test_example_config_is_installed_and_parses():
    """The manager needs this file to exist in the install space to be usable at all."""
    path = os.path.join(
        get_package_share_directory('ros2plan_action_interface'),
        'config', 'example_config.yaml')
    assert os.path.isfile(path), 'example_config.yaml is not installed'
    with open(path) as f:
        cfg = yaml.safe_load(f)
    assert 'actions' in cfg and cfg['actions'], 'example config declares no actions'
    # Every action must name an interface type the manager can dispatch to.
    for action in cfg['actions']:
        assert 'name' in action
        assert action.get('interface_type') in ('actionlib', 'service', 'fsm'), \
            'action {} has unknown interface_type {}'.format(
                action.get('name'), action.get('interface_type'))


@pytest.mark.parametrize('sensed', [False, True])
def test_action_effects_skip_sensed_predicates_only(sensed):
    """The knowledge base tells in the response itself whether a predicate is sensed."""
    details = GetDomainPredicateDetailsService.Response(is_sensed=sensed)
    link = RPKnowledgeBaseLink.__new__(RPKnowledgeBaseLink)  # no node, so no knowledge base
    link.sensed_predicates = defaultdict(bool)
    link.get_kb_predicate_details = lambda name: details
    effect = DomainFormula(name='visited', typed_parameters=[KeyValue(key='wp', value='waypoint')])
    update = KnowledgeUpdateServiceArray.Request()
    for _ in range(2):  # the second time the answer is remembered
        link.pack_simple_effect(effect, {'wp': 'wp0'}, update, add_effect=True)
    assert len(update.knowledge) == (0 if sensed else 2)
    assert list(update.update_type) == [update.ADD_KNOWLEDGE] * len(update.knowledge)


def spin(executor):
    try:
        executor.spin()
    except ExternalShutdownException:
        pass


def test_a_dispatched_action_updates_the_knowledge_base(tmp_path):
    """The node is spun as in main(), since it calls the knowledge base from its callbacks."""
    config = tmp_path / 'actions.yaml'
    config.write_text(yaml.safe_dump({'actions': [{
        'name': 'visit', 'interface_type': 'service', 'default_service': '/visit',
        'default_service_type': 'std_srvs/Trigger', 'default_service_request': {},
        'default_service_response': {'success': True}}]}))
    rclpy.init(args=['--ros-args', '-p', 'actions_config:={}'.format(config)])
    try:
        received, feedback = [], []
        waypoint = [KeyValue(key='wp', value='waypoint')]

        def operator(_, response):
            response.op.formula = DomainFormula(name='visit', typed_parameters=waypoint)
            response.op.at_start_del_effects = [
                DomainFormula(name='free', typed_parameters=waypoint)]
            response.op.at_end_add_effects = [
                DomainFormula(name='visited', typed_parameters=waypoint)]
            return response

        def update(request, response):
            received.extend(
                (kind, item.attribute_name, item.values[0].value)
                for kind, item in zip(request.update_type, request.knowledge))
            response.success = True
            return response

        def visit(_, response):
            response.success = True
            return response

        base = rclpy.create_node('fake_knowledge_base', use_global_arguments=False)
        kb = '/ros2plan_knowledge_base'
        base.create_service(
            GetDomainOperatorDetailsService, kb + '/domain/operator_details', operator)
        base.create_service(GetDomainPredicateDetailsService, kb + '/domain/predicate_details',
                            lambda _, response: response)
        base.create_service(KnowledgeUpdateServiceArray, kb + '/update_array', update)
        base.create_service(Trigger, '/visit', visit)
        base.create_subscription(
            ActionFeedback, 'action_feedback', lambda msg: feedback.append(msg.status), 10)
        dispatch = base.create_publisher(ActionDispatch, 'action_dispatch', 10)
        executor = SingleThreadedExecutor()
        executor.add_node(base)
        threading.Thread(target=spin, args=(executor,), daemon=True).start()

        manager = ActionInterfaceManager()
        end = time.monotonic() + 20.0
        while dispatch.get_subscription_count() == 0 and time.monotonic() < end:
            time.sleep(0.05)
        dispatch.publish(ActionDispatch(
            name='visit', parameters=[KeyValue(key='wp', value='wp0')]))
        done = ActionFeedback.ACTION_SUCCEEDED_TO_GOAL_STATE
        while done not in feedback and time.monotonic() < end:
            rclpy.spin_once(manager, timeout_sec=0.1)
        kinds = KnowledgeUpdateServiceArray.Request
        assert received == [
            (kinds.REMOVE_KNOWLEDGE, 'free', 'wp0'), (kinds.ADD_KNOWLEDGE, 'visited', 'wp0')]
        assert done in feedback
    finally:
        rclpy.shutdown()
