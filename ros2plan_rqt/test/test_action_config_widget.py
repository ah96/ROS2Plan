#!/usr/bin/env python3
"""The action configuration window loads, shows and prints a configuration with a state machine."""

import os

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

import pytest

from python_qt_binding.QtWidgets import QApplication

from ros2plan_rqt import action_config_widget
from ros2plan_rqt.action_config_widget import ActionConfigWidget

CONFIG = """
actions:
  - name: clear_costmap
    interface_type: service
    default_service: /clear_costmap
    default_service_type: std_srvs/Empty
  - name: goto_waypoint
    interface_type: fsm
    states:
      - name: start_state
        interface_type: service
        default_service: /clear_costmap
        default_service_type: std_srvs/Empty
        transitions:
          succeeded: [{to_state: move, effects: ''}]
          failed: [{to_state: goal_state, effects: ''}]
      - name: move
        interface_type: actionlib
        default_actionlib_topic: /navigate_to_pose
        default_actionlib_msg_type: nav2_msgs/NavigateToPose
        transitions:
          succeeded: [{to_state: goal_state, effects: ''}]
          failed: [{to_state: start_state, effects: ''}, {to_state: goal_state, effects: ''}]
      - name: goal_state
        interface_type: service
        default_service: /clear_costmap
        default_service_type: std_srvs/Empty
  - name: dock
    interface_type: actionlib
    default_actionlib_topic: /dock_robot
    default_actionlib_msg_type: nav2_msgs/DockRobot
"""


@pytest.fixture(scope='module')
def app():
    yield QApplication.instance() or QApplication([])


@pytest.fixture
def widget(app, tmp_path, monkeypatch):
    config = tmp_path / 'config.yaml'
    config.write_text(CONFIG)
    monkeypatch.setenv('HOME', str(tmp_path))
    monkeypatch.setattr(action_config_widget.QFileDialog, 'getOpenFileName',
                        lambda *args, **kwargs: (str(config), ''))
    w = ActionConfigWidget()
    w._handle_import_file()
    return w


def _select(widget, *rows):
    index = widget.model_overview.index(rows[0], 0)
    for row in rows[1:]:
        index = widget.model_overview.index(row, 0, index)
    widget.treeView_overview.setCurrentIndex(index)


def test_import_fills_the_overview_with_the_states(widget):
    assert widget.model_overview.rowCount() == 3
    assert widget.model_overview.item(0).rowCount() == 0
    assert widget.model_overview.item(1).rowCount() == 3


def test_print_fsm_writes_the_transitions(widget, tmp_path, monkeypatch):
    monkeypatch.setattr(action_config_widget.os, 'system', lambda command: 0)
    _select(widget, 1)
    widget._handle_print_FSM()
    graph = (tmp_path / 'fsm_printed_from_the_gui.dot').read_text()
    assert 'start_state->move[label="succeeded" ]' in graph
    assert 'move->start_state[label="failed_0" ]' in graph
    assert 'move->goal_state[label="failed_1" ]' in graph


def test_open_service_state_shows_its_transitions(widget):
    _select(widget, 1, 0)
    widget._handle_overview_doubleClicked()
    assert widget.lineEdit_addState_service_transition_suceeded_toState.text() == 'move'
    assert widget.lineEdit_addState_service_transition_failed1_toState.text() == 'goal_state'


def test_open_actionlib_state_shows_its_transitions(widget):
    _select(widget, 1, 1)
    widget._handle_overview_doubleClicked()
    assert widget.lineEdit_addState_actionlib_transition_suceeded_toState.text() == 'goal_state'
    assert widget.lineEdit_addState_actionlib_transition_failed1_toState.text() == 'start_state'
    assert widget.lineEdit_addState_actionlib_transition_failed2_toState.text() == 'goal_state'


def test_open_state_without_transitions(widget):
    _select(widget, 1, 2)
    widget._handle_overview_doubleClicked()
    assert widget.lineEdit_addState_service_transition_suceeded_toState.text() == ''


@pytest.mark.parametrize('rows, kind', [((0,), 'service'), ((2,), 'actionlib'),
                                        ((1, 0), 'service'), ((1, 1), 'actionlib')])
def test_parameter_row_of_an_entry_without_parameter_values(widget, rows, kind):
    _select(widget, *rows)
    widget._handle_overview_doubleClicked()
    assert widget.view_model.rowCount() == 0

    popup = getattr(widget, 'popup_' + kind)
    popup.param_values_data.append({'values': ['wp0']})
    widget._handle_popup_save()
    assert widget.view_model.rowCount() == 1

    widget.tableView.selectRow(0)
    getattr(widget, '_handle_tableView_{}_doubleClicked'.format(kind))()
    assert popup.isVisible()
    popup.close()

    widget._handle_tableView_delete()
    assert widget.view_model.rowCount() == 0
