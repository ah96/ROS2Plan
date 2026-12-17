#!/usr/bin/env python3
"""The action configuration window loads, shows and prints a configuration with a state machine."""

import copy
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
    assert getattr(popup, 'lineEdit_popup_{}_values'.format(kind)).text() == 'wp0'
    popup.close()

    widget._handle_tableView_delete(widget.tableView)
    assert widget.view_model.rowCount() == 0


ENTRIES = [(0,), (1,), (1, 0), (1, 1), (1, 2), (2,)]


def _entry(widget, rows):
    entry = widget.internal_data[rows[0]]
    for row in rows[1:]:
        entry = entry['states'][row]
    return entry


def _save(widget, rows):
    if len(rows) == 1:
        widget._handle_new_action_save()
    else:
        widget._handle_add_state_save()


@pytest.mark.parametrize('rows', ENTRIES)
def test_open_and_save_changes_nothing(widget, rows):
    entry = _entry(widget, rows)
    if entry['interface_type'] != 'fsm':
        entry['pddl_parameters'] = ['from', 'to']
        entry['parameter_values'] = [{'values': ['wp0', 'wp1']}]
    before = copy.deepcopy(widget.strip_empties_from_list(widget.internal_data))

    _select(widget, *rows)
    widget._handle_overview_doubleClicked()
    _save(widget, rows)

    after = widget.strip_empties_from_list(widget.internal_data)
    if len(rows) == 2:
        # an empty field of the window and a missing key mean the same
        for data in (before, after):
            for state in data[1]['states']:
                state.setdefault('transitions', {})
    assert after == before
    assert widget.get_internal_data_entry_level()['name'] == entry['name']


def test_names_are_shown_uncut_on_one_line(widget):
    names = ['waypoint_{}'.format(i) for i in range(30)]
    widget.internal_data[0]['pddl_parameters'] = names
    widget.internal_data[0]['parameter_values'] = [{'values': ['wp0']}]
    _select(widget, 0)
    widget._handle_overview_doubleClicked()
    assert widget.lineEdit_newAction_service_pddlParam.text() == ', '.join(names)
    assert widget.view_model.item(0).text() == 'wp0'


@pytest.mark.parametrize('kind', ['fsm', 'service', 'actionlib'])
def test_create_action(widget, kind):
    widget._handle_new_action_clicked()
    widget.lineEdit_newAction_name.setText('new')
    getattr(widget, 'radioButton_newAction_' + kind).setChecked(True)
    widget._handle_new_action_save()
    assert widget.model_overview.rowCount() == 4
    assert widget.get_internal_data_entry_level()['name'] == 'new'


@pytest.mark.parametrize('kind', ['fsm', 'service', 'actionlib'])
def test_add_and_delete_state(widget, kind):
    _select(widget, 1)
    widget._handle_add_state_clicked()
    widget.lineEdit_addState_name.setText('new')
    getattr(widget, 'radioButton_addState_' + kind).setChecked(True)
    widget._handle_add_state_save()
    assert widget.model_overview.item(1).rowCount() == 4
    assert widget.get_internal_data_entry_level()['name'] == 'new'

    widget._handle_delete_action_overview()
    names = [state['name'] for state in widget.internal_data[1]['states']]
    assert names == ['start_state', 'move', 'goal_state']
    assert widget.get_internal_data_entry_level()['name'] == 'goal_state'


@pytest.mark.parametrize('kind', ['service', 'actionlib'])
def test_popup_saves_the_values(widget, kind):
    popup = getattr(widget, 'popup_' + kind)
    getattr(popup, 'lineEdit_popup_{}_values'.format(kind)).setText('wp0, wp1')
    popup._handle_popup_save()
    assert popup.param_values_data[0]['values'] == ['wp0', 'wp1']


def _export_and_load(widget, tmp_path, monkeypatch):
    path = tmp_path / 'exported.yaml'
    monkeypatch.setattr(action_config_widget.QFileDialog, 'getSaveFileName',
                        lambda *args, **kwargs: (str(path), ''))
    monkeypatch.setattr(action_config_widget.QFileDialog, 'getOpenFileName',
                        lambda *args, **kwargs: (str(path), ''))
    widget._handle_export_file()
    loaded = ActionConfigWidget()
    loaded._handle_import_file()
    return loaded, path


def test_exported_file_can_be_opened_saved_and_printed(widget, tmp_path, monkeypatch):
    monkeypatch.setattr(action_config_widget.os, 'system', lambda command: 0)
    # a state with a succeeded transition only, and a parameter row without values
    widget.internal_data[1]['states'][0]['transitions']['failed'] = []
    widget.internal_data[0]['parameter_values'] = [{'values': [], 'service': '/other'}]

    loaded, path = _export_and_load(widget, tmp_path, monkeypatch)
    exported = path.read_text()
    assert 'effects' not in exported
    for rows in ENTRIES:
        _select(loaded, *rows)
        loaded._handle_overview_doubleClicked()
        _save(loaded, rows)
    _select(loaded, 1)
    loaded._handle_print_FSM()
    graph = (tmp_path / 'fsm_printed_from_the_gui.dot').read_text()
    assert 'start_state->move[label="succeeded" ]' in graph
    assert 'start_state->goal_state' not in graph

    _export_and_load(loaded, tmp_path, monkeypatch)
    assert path.read_text() == exported


def _add_state(widget, name):
    widget._handle_add_state_clicked()
    widget.lineEdit_addState_name.setText(name)
    widget.radioButton_addState_fsm.setChecked(True)
    widget._handle_add_state_save()


def test_exported_fsm_without_states_takes_a_state(widget, tmp_path, monkeypatch):
    widget.internal_data[1]['states'] = []
    loaded, _ = _export_and_load(widget, tmp_path, monkeypatch)
    _select(loaded, 1)
    _add_state(loaded, 'first')
    assert [state['name'] for state in loaded.internal_data[1]['states']] == ['first']


def test_state_name_is_used_only_once(widget):
    _select(widget, 1)
    _add_state(widget, 'move')
    assert len(widget.internal_data[1]['states']) == 3
    assert widget.label_add_state_name_error.text() != ''

    widget._handle_add_state_cancel()
    widget._handle_add_state_clicked()
    assert widget.label_add_state_name_error.text() == ''

    widget.radioButton_addState_fsm.setChecked(True)
    widget.lineEdit_addState_name.setText('other')
    widget._handle_add_state_save()
    assert len(widget.internal_data[1]['states']) == 4
    assert widget.label_add_state_name_error.text() == ''


def _names(entries):
    return [entry['name'] for entry in entries]


@pytest.mark.parametrize('name', ['', ' ', 'clear_costmap'])
def test_action_needs_a_name_of_its_own(widget, name):
    before = _names(widget.internal_data)
    widget._handle_new_action_clicked()
    widget.lineEdit_newAction_name.setText(name)
    widget.radioButton_newAction_fsm.setChecked(True)
    widget._handle_new_action_save()
    assert _names(widget.internal_data) == before
    assert widget.label_new_action_name_error.text() != ''

    _select(widget, 1)
    widget._handle_overview_doubleClicked()
    assert widget.label_new_action_name_error.text() == ''
    widget.lineEdit_newAction_name.setText(name)
    widget._handle_new_action_save()
    assert _names(widget.internal_data) == before
    assert widget.label_new_action_name_error.text() != ''

    widget.lineEdit_newAction_name.setText('other')
    widget._handle_new_action_save()
    assert _names(widget.internal_data) == ['clear_costmap', 'other', 'dock']
    assert widget.label_new_action_name_error.text() == ''


@pytest.mark.parametrize('name', ['', ' ', 'start_state'])
def test_state_needs_a_name_of_its_own(widget, name):
    states = widget.internal_data[1]['states']
    before = _names(states)
    _select(widget, 1)
    _add_state(widget, name)
    assert _names(states) == before
    assert widget.label_add_state_name_error.text() != ''

    _select(widget, 1, 1)
    widget._handle_overview_doubleClicked()
    assert widget.label_add_state_name_error.text() == ''
    widget.lineEdit_addState_name.setText(name)
    widget._handle_add_state_save()
    assert _names(states) == before
    assert widget.label_add_state_name_error.text() != ''

    widget.lineEdit_addState_name.setText('other')
    widget._handle_add_state_save()
    assert _names(states) == ['start_state', 'other', 'goal_state']
    assert widget.label_add_state_name_error.text() == ''


def test_states_of_different_state_machines_can_share_a_name(widget):
    _select(widget, 1)
    _add_state(widget, 'inner')
    _select(widget, 1, 3)
    _add_state(widget, 'move')
    _select(widget, 1, 3, 0)
    widget._handle_overview_doubleClicked()
    widget._handle_add_state_save()
    assert widget.label_add_state_name_error.text() == ''
    assert _names(widget.internal_data[1]['states'][3]['states']) == ['move']


def test_file_with_an_entry_without_a_name_can_be_loaded(widget, tmp_path, monkeypatch):
    widget.internal_data[1]['states'][1]['name'] = ''
    loaded, _ = _export_and_load(widget, tmp_path, monkeypatch)
    assert _names(loaded.internal_data[1]['states']) == ['start_state', '', 'goal_state']


def _add_parameter_row(widget, kind, form, value):
    getattr(widget, '_handle_{}_{}_popup'.format(form, kind))()
    popup = getattr(widget, 'popup_' + kind)
    getattr(popup, 'lineEdit_popup_{}_values'.format(kind)).setText(value)
    popup._handle_popup_save()
    widget._handle_popup_save()


def test_save_changes_the_opened_action_and_not_the_selected_one(widget):
    _select(widget, 0)
    widget._handle_overview_doubleClicked()
    widget.lineEdit_newAction_name.setText('renamed')
    dock = copy.deepcopy(widget.internal_data[2])
    _select(widget, 2)
    widget._handle_new_action_save()
    assert widget.internal_data[2] == dock
    assert _names(widget.internal_data) == ['renamed', 'goto_waypoint', 'dock']
    assert widget.get_internal_data_entry_level()['name'] == 'renamed'


def test_save_changes_the_opened_state_and_not_the_selected_one(widget):
    states = widget.internal_data[1]['states']
    _select(widget, 1, 0)
    widget._handle_overview_doubleClicked()
    widget.lineEdit_addState_name.setText('renamed')
    _select(widget, 1, 1)
    widget._handle_add_state_save()
    assert _names(states) == ['renamed', 'move', 'goal_state']

    # also if an entry above it is deleted while the form is open
    _select(widget, 1, 2)
    widget._handle_overview_doubleClicked()
    widget.lineEdit_addState_name.setText('last')
    _select(widget, 1, 0)
    widget._handle_delete_action_overview()
    widget._handle_add_state_save()
    assert _names(states) == ['move', 'last']


def test_new_state_goes_to_the_state_machine_of_its_form(widget):
    _select(widget, 1)
    _add_state(widget, 'inner')
    _select(widget, 1, 3)
    widget._handle_add_state_clicked()
    widget.lineEdit_addState_name.setText('first')
    widget.radioButton_addState_fsm.setChecked(True)
    _select(widget, 1)
    widget._handle_add_state_save()
    assert len(widget.internal_data[1]['states']) == 4
    assert _names(widget.internal_data[1]['states'][3]['states']) == ['first']


def test_save_of_a_deleted_entry_changes_nothing(widget):
    _select(widget, 0)
    widget._handle_overview_doubleClicked()
    widget._handle_delete_action_overview()
    before = copy.deepcopy(widget.internal_data)
    widget._handle_new_action_save()
    assert widget.internal_data == before
    assert widget.label_new_action_name_error.text() != ''


def test_new_entry_needs_a_type(widget):
    before = copy.deepcopy(widget.internal_data)
    widget._handle_new_action_clicked()
    widget.lineEdit_newAction_name.setText('new')
    for _ in range(2):
        widget._handle_new_action_save()
        assert widget.internal_data == before
        assert widget.label_new_action_name_error.text() != ''

    _select(widget, 1)
    widget._handle_add_state_clicked()
    widget.lineEdit_addState_name.setText('new')
    for _ in range(2):
        widget._handle_add_state_save()
        assert widget.internal_data == before
        assert widget.label_add_state_name_error.text() != ''


@pytest.mark.parametrize('row, kind', [(0, 'service'), (2, 'actionlib')])
def test_parameter_rows_of_a_new_action_stay_with_it(widget, row, kind):
    widget.internal_data[row]['parameter_values'] = [{'values': ['old']}]
    _select(widget, row)
    widget._handle_overview_doubleClicked()

    widget._handle_new_action_clicked()
    widget.lineEdit_newAction_name.setText('new')
    getattr(widget, 'radioButton_newAction_' + kind).setChecked(True)
    _add_parameter_row(widget, kind, 'newAction', 'wp0')
    _add_parameter_row(widget, kind, 'newAction', 'wp1')
    widget.tableView.selectRow(0)
    widget._handle_tableView_delete(widget.tableView)
    assert widget.internal_data[row]['parameter_values'] == [{'values': ['old']}]

    for _ in range(2):
        widget._handle_new_action_save()
        rows = [value['values'] for value in widget.internal_data[3]['parameter_values']]
        assert rows == [['wp1']]
    assert widget.internal_data[row]['parameter_values'] == [{'values': ['old']}]


@pytest.mark.parametrize('row, kind', [(0, 'service'), (2, 'actionlib')])
def test_parameter_rows_belong_to_the_opened_entry(widget, row, kind):
    widget.internal_data[row]['parameter_values'] = [{'values': ['a']}, {'values': ['b']}]
    widget.internal_data[1]['states'][0]['parameter_values'] = [{'values': ['c']}]
    _select(widget, row)
    widget._handle_overview_doubleClicked()
    _select(widget, 1, 0)

    widget._handle_tableView_delete(widget.tableView)  # no row is selected
    widget.tableView.selectRow(1)
    getattr(widget, '_handle_tableView_{}_doubleClicked'.format(kind))()
    popup = getattr(widget, 'popup_' + kind)
    assert getattr(popup, 'lineEdit_popup_{}_values'.format(kind)).text() == 'b'
    popup.close()
    widget._handle_tableView_delete(widget.tableView)
    assert widget.internal_data[row]['parameter_values'] == [{'values': ['a']}]
    assert widget.internal_data[1]['states'][0]['parameter_values'] == [{'values': ['c']}]


def test_delete_button_without_parameter_rows_does_nothing(widget):
    _select(widget, 1, 0)
    widget._handle_overview_doubleClicked()
    _add_parameter_row(widget, 'service', 'addState', 'wp0')
    widget.tableView.selectRow(0)
    before = copy.deepcopy(widget.internal_data)

    widget._handle_new_action_clicked()
    widget.radioButton_newAction_service.setChecked(True)
    widget.pushButton_newAction_service_paramValues_delete.click()
    assert widget.internal_data == before
    assert widget.tableView is widget.tableView_newAction_service_paramValues
