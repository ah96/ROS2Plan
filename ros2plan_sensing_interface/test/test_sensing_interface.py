#!/usr/bin/env python3
"""Import and packaging checks for the sensing interface.

The sensing scripts referenced by the YAML `functions:` entry are loaded at runtime from
the install space, so both "is it installed" and "is it valid Python 3" have to be checked
here -- neither shows up until the node starts.
"""

import importlib
import os
import py_compile
import threading
import time

from ament_index_python.packages import get_package_share_directory

from diagnostic_msgs.msg import KeyValue

import pytest

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor

from ros2plan_knowledge_msgs.msg import DomainFormula, StatusUpdate
from ros2plan_knowledge_msgs.srv import (
    GetDomainAttributeService,
    GetDomainPredicateDetailsService,
    GetInstanceService,
    KnowledgeUpdateServiceArray,
    SetNamedBool,
)
from ros2plan_sensing_interface.sensing_interface import Ros2planSensing

from std_msgs.msg import Float32

import yaml

SHARE = get_package_share_directory('ros2plan_sensing_interface')
CONFIGS = ['example.yaml', 'icaps2019_tutorial.yaml']
SCRIPTS = ['example.py', 'icaps2019_tutorial.py']


def test_module_imports():
    importlib.import_module('ros2plan_sensing_interface.sensing_interface')


def test_no_ros1_imports():
    source = importlib.import_module('ros2plan_sensing_interface.sensing_interface').__file__
    with open(source) as f:
        assert 'import rospy' not in f.read(), 'sensing_interface still imports rospy'


@pytest.mark.parametrize('name', CONFIGS + SCRIPTS)
def test_installed(name):
    assert os.path.isfile(os.path.join(SHARE, name)), \
        '{} is not installed into the share directory'.format(name)


@pytest.mark.parametrize('name', SCRIPTS)
def test_sensing_script_is_valid_python3(name):
    """These shipped as unported Python 2 (a bare `print` statement) at one point."""
    py_compile.compile(os.path.join(SHARE, name), doraise=True)


@pytest.mark.parametrize('name', SCRIPTS)
def test_sensing_script_has_no_ros1_api(name):
    with open(os.path.join(SHARE, name)) as f:
        text = f.read()
    assert 'rospy.' not in text, '{} still uses the ROS 1 rospy API'.format(name)


@pytest.mark.parametrize('name', CONFIGS)
def test_config_functions_path_resolves(name):
    """Each config points at a sensing script via $(find <pkg>)/<file>."""
    with open(os.path.join(SHARE, name)) as f:
        cfg = yaml.safe_load(f)
    funcs = cfg.get('functions')
    if not funcs:
        pytest.skip('{} declares no functions'.format(name))
    entry = funcs[0] if isinstance(funcs, list) else funcs
    assert entry.startswith('$(find ')
    pkg = entry[len('$(find '):entry.index(')')]
    resolved = os.path.join(get_package_share_directory(pkg), entry.split(')/', 1)[1])
    assert os.path.isfile(resolved), '{} points at missing {}'.format(name, resolved)


class FakeKnowledgeBase(Ros2planSensing):
    """The sensing interface with the answers of a knowledge base, and without a node."""

    INSTANCES = {'waypoint': ['wp0', 'wp1']}

    def __init__(self):
        self.params, self.errors = {}, []
        self._get_predicates_client = self._predicate_details
        self._get_functions_client = self._functions
        self._get_instances_client = self._instances

    def get_logger(self):
        return self

    def error(self, text):
        self.errors.append(text)

    def _call_service(self, client, request, timeout_sec=5.0):
        return client(request)

    def _predicate_details(self, request):
        # For a name that is not a predicate the knowledge base sends an empty answer, not none.
        res = GetDomainPredicateDetailsService.Response()
        if request.name == 'robot_at':
            res.predicate = DomainFormula(
                name='robot_at', typed_parameters=[KeyValue(key='wp', value='waypoint')])
        return res

    def _functions(self, _):
        return GetDomainAttributeService.Response(items=[DomainFormula(
            name='distance', typed_parameters=[
                KeyValue(key='a', value='waypoint'), KeyValue(key='b', value='waypoint')])])

    def _instances(self, request):
        return GetInstanceService.Response(instances=self.INSTANCES[request.type_name])


@pytest.mark.parametrize('name, params', [('robot_at', ['wp0']), ('distance', ['wp0', 'wp1'])])
def test_predicates_and_functions_can_be_sensed(name, params):
    sensing = FakeKnowledgeBase()
    assert sensing.load_params(name, {'params': params, 'sub_idx': 0}) == (True, True)
    assert sensing.params[name][0] == params
    assert not sensing.errors


def test_an_unknown_name_is_refused():
    sensing = FakeKnowledgeBase()
    assert sensing.load_params('battery', {'params': [], 'sub_idx': 0}) == (False, False)
    assert sensing.errors


def spin(executor):
    try:
        executor.spin()
    except ExternalShutdownException:
        pass


def spin_for(node, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)


def test_sensed_numbers_reach_the_knowledge_base(tmp_path):
    """The node is spun as in main(), since it calls the knowledge base from its own timer."""
    config = tmp_path / 'sensing.yaml'
    config.write_text(yaml.safe_dump({'topics': {'distance': {
        'params': ['wp0', 'wp1'], 'topic': '/measured_distance', 'msg_type': 'std_msgs/Float32',
        'operation': 'msg.data'}}}))
    rclpy.init(args=['--ros-args', '-p', 'config_path:={}'.format(config)])
    try:
        received = []

        def update(request, response):
            received.extend(item.function_value for item in request.knowledge)
            status.publish(StatusUpdate())  # the knowledge base does not say who made the update
            response.success = True
            return response

        answers = FakeKnowledgeBase()
        base = rclpy.create_node('fake_knowledge_base', use_global_arguments=False)
        kb = '/ros2plan_knowledge_base'
        base.create_service(GetDomainPredicateDetailsService, kb + '/domain/predicate_details',
                            lambda request, _: answers._predicate_details(request))
        base.create_service(GetDomainAttributeService, kb + '/domain/functions',
                            lambda request, _: answers._functions(request))
        base.create_service(GetInstanceService, kb + '/state/instances',
                            lambda request, _: answers._instances(request))
        base.create_service(SetNamedBool, kb + '/update_sensed_predicates',
                            lambda _, response: response)
        base.create_service(KnowledgeUpdateServiceArray, kb + '/update_array', update)
        status = base.create_publisher(StatusUpdate, kb + '/status/update', 10)
        publisher = base.create_publisher(Float32, '/measured_distance', 10)
        executor = SingleThreadedExecutor()
        executor.add_node(base)
        threading.Thread(target=spin, args=(executor,), daemon=True).start()

        sensing = Ros2planSensing()
        for value in (3.25, 1.5):
            end = time.monotonic() + 10.0
            while value not in received and time.monotonic() < end:
                publisher.publish(Float32(data=value))
                rclpy.spin_once(sensing, timeout_sec=0.1)
        spin_for(sensing, 1.0)
        assert received == [3.25, 1.5], 'a value was written again after an update of its own'

        status.publish(StatusUpdate())  # somebody else has changed the knowledge base
        spin_for(sensing, 1.0)
        assert received == [3.25, 1.5, 1.5]
    finally:
        rclpy.shutdown()
