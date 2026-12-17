# Changelog

All notable changes to ROS2Plan are documented here.

## [Unreleased] — `jazzy` branch

Port to **ROS 2 Jazzy Jalisco** on Ubuntu 24.04 (GCC 13, CMake 3.28, Python 3.12, Qt 5),
branched from `humble` with the distro-independent fixes from `lyrical`. The build system
is unchanged from Humble: `ament_target_dependencies()` still exists in Jazzy and the
packages stay C++17.

### Changed

- **QoS API.** Services and clients take `rclcpp::ServicesQoS()` instead of the
  `rmw_qos_profile_t` overloads of `create_service`/`create_client`, which are deprecated in
  Jazzy and removed in later releases.
- **VAL `requires()` renamed to `pddl_requires()`** in both VAL copies, including the bison
  grammars, keeping the sources in sync with `lyrical` (`requires` is a C++20 keyword).
- **rqt GUI cleanup.** Imports go through `python_qt_binding` only (no more PyQt4/PyQt5
  branches), enums are fully scoped, and `QFontMetrics.horizontalAdvance()` and the float
  painter overloads are used. All of this is valid Qt 5.15 API.
- **`ros2plan_rqt` declares `graphviz`**, whose `dot` the Esterel plan viewer runs to lay out
  the plan graph, so `rosdep` installs it.

### Fixed

- **`problemInterface` crashed on shutdown.** `ProblemGenerator` had no virtual destructor,
  so deleting a `PDDLProblemGenerator` through the base-class `unique_ptr` never destroyed
  its service clients, which kept the ROS context alive past `main()`.
- **Esterel plan viewer never rendered a plan under Python 3.** `xdot_qt.py` still used
  `unicode`, `xrange`, `dict.iteritems()` and `__nonzero__`.
- **`.gitignore` excluded every `problem.pddl`**, including test fixtures under
  `ros2plan_planning_system/test/pddl/`. Fixtures are now exempt.
- **Missing `problem.pddl` test fixtures.** `amazon/problem.pddl` and `untyped/problem.pddl`
  had never been committed because of the rule above, so the knowledge base and problem
  interface launch tests failed on any fresh checkout. Both are now in the repository.
- **Launch tests interfered when run in parallel.** They now register through `add_ros_test`
  (from `ros_testing`), which gives each test its own `ROS_DOMAIN_ID`. Before, a plain
  `colcon test` let the two packages' tests reach each other's knowledge base.

### Fixed, needs testing

Ported from `lyrical`, where they are tested. **Not yet built or tested on Jazzy.**

- **Sensing and action interfaces called services in an unsafe way**, with
  `rclpy.spin_until_future_complete()` on the global executor, which is spinning already. Since
  rclpy 7.1.9 this raises `Executor is already spinning`.
  Service calls now go through a node with an executor of its own.
- **Sensing interface refused numeric functions.** The knowledge base sends an empty answer, not
  none, for a name that is not a predicate, so the functions were never looked up.
- **Python action interface failed on every action effect**: it read `is_sensed` from the predicate
  instead of from the service response.
- **Plan dispatchers could crash when they were shut down during a plan.** Waiting for a service
  can throw after shutdown, and the thread of the action server outlived the node.
- **Action interface stayed dead after one lost reply.** It asked the knowledge base for its
  operator only once when it started. It now asks again, within the same time.
- **Sensing interface wrote unchanged values again and again.** It took the announcement of its own
  update for an update by another node, since the knowledge base does not fill
  `last_update_client`.
- **Action configuration window could not load a configuration file.** It still used `has_key`,
  which Python 3 no longer has, also for printing a state machine and for opening a state.
- **Action configuration window failed on an action without `parameter_values`**, which is optional in
  the configuration file.
- **Action configuration window could not save services, actions or parameter values.** It called
  `yaml.load` without a loader, which PyYAML 6 refuses. It uses `yaml.safe_load` now.
- **Action configuration window cut the names of parameters**, `wp0` became `wp`. It relied on the
  list style that PyYAML wrote before version 5.1.
- **Action configuration window could not save a state without `transitions`.**
- **Action configuration window could not work with its own exported files.** The export leaves out
  empty fields, such as `effects` or `failed`, and the window needed them. Loading puts them back.
- **Action configuration window accepted an empty name, and one already in use** for a new state or
  when an action or state was renamed. It shows a message now.
- **Action configuration window could overwrite the wrong entry.** Saving changed the entry that was
  selected at that moment, not the one opened in the form. The form now keeps its entry, its
  parameter rows stay with it, and a new entry needs an interface type.

## [2.0.0] — 2026-08-04

Feature parity with ROSPlan verified end to end, and the shipped launch files made to
actually run. All nine packages now carry the same version.

### Fixed

- **Launch topic wiring.** Every include launch file passed ROS1-style node-namespaced topic
  names (`/ros2plan_problem_interface/problem_instance`) while the nodes register relative
  names that resolve to the root namespace (`/problem_instance`). No publisher/subscriber
  pair in `interfaced_planning_system.launch.py` was connected. Both ends now use the
  relative name.
- **Plan dispatcher crash on startup.** `action_timeout_fraction` was declared as `'0'`
  (integer) in `dispatch_interface.launch.py` but as a double by the node, so the dispatcher
  aborted with `InvalidParameterTypeException` before it could run.
- **Sensing interface could not start.** Three separate causes: `main_rate` declared `'10'`
  against a double parameter; `example.py` / `icaps2019_tutorial.py` referenced by the YAML
  `functions:` entry but never installed; and both scripts still being unported ROS 1
  (Python 2 `print` statement, `rospy.get_param`).
- **Node name collisions.** `IncludeLaunchDescription` does not push a scope, so the first
  `node_name` declared leaked into every later include and all four pipeline nodes came up
  as `ros2plan_problem_interface`. Each include is now wrapped in a scoped `GroupAction`.
- **Satellite service nodes inherited the main node's name**, because `launch_ros` passes it
  as a process-wide `-r __node:=` remap. They now set `use_global_arguments(false)` /
  `use_global_arguments=False` (`ProblemInterface`, `RPActionInterface` ×2,
  `ServiceActionInterface`, `RPKnowledgeBaseLink`, sensing interface).
- **`ros2plan_action_interface/config/example_config.yaml` was never installed**, so
  `action_interface_manager` had no config to point `actions_config` at in an installed
  workspace.
- **RDDL was disabled by default.** Both `CMakeLists.txt` claimed the RDDL parser hits an
  internal compiler error on GCC 11 and gated it behind GCC >= 12 / Clang — which disabled
  RDDL on Humble's own platform. GCC 11.4.0 compiles all four RDDL sources cleanly; the
  gate has been removed and `ROS2PLAN_BUILD_RDDL` now defaults to `ON`.

### Changed

- `RDDLExprUtils::getExpression(const Connective*)` folds n-ary connectives
  left-associatively instead of asserting exactly two operands. RDDL connectives are n-ary
  (`a ^ b ^ c`), and the assertion aborted the knowledge base on 6 of 8 IPC benchmark
  domains. Two-operand expressions emit exactly the same tokens as before.
- The sensing interface skips a single predicate whose message or service type is
  unavailable, instead of aborting the whole node. The shipped `example.yaml` uses
  `kobuki_msgs`, which has no ROS 2 release.
- Removed two `rclpy.shutdown()` calls from `load_params()`. They were carried over from
  ROS 1's `signal_shutdown`, but in ROS 2 they invalidate the context immediately, so every
  subsequent service call in the predicate loop raised `RCLError`.
- All nine packages set to version `2.0.0`, maintained by Amar Halilovic. Upstream ROSPlan
  maintainers are retained as `<author>` entries, and package URLs point at this fork.

### Removed

- Nine ROS 1 XML `.launch` files superseded by their `.launch.py` equivalents, and the
  unported ROS 1 `ros2plan_sensing_interface/scripts/sensing_interface.py` (the installed
  entry point is `scripts_ros2/sensing_interface`).

## [1.0.0] — 2026-06-18

Initial release of ROS2Plan: full port of ROSPlan to ROS2 Humble Hawksbill on Ubuntu 22.04.

### Added

- All 9 ROSPlan packages ported and building under `ament_cmake` / `ament_cmake_python`
- Python launch files replacing all ROS1 XML launch files
- Runnable turtlebot example under `docs/examples/turtlebot/`

### Changed

#### Build system
- `package.xml` converted from format 1 (catkin) to format 3 (ament)
- All `CMakeLists.txt` migrated from catkin to `ament_cmake`; C++ standard set to C++17
- `rosidl_generate_interfaces` replaces `generate_messages`
- `actionlib_msgs` dependency replaced by `action_msgs`
- `hddl_parser` built as a shared library (avoids flex symbol collision)

#### C++ nodes
- All nodes inherit `rclcpp::Node` and run under `MultiThreadedExecutor`
- Two callback groups per node: `MutuallyExclusive` for service servers, `Reentrant` for subscriptions
- Latched publishers converted to `rclcpp::QoS(1).transient_local()`
- Matching `transient_local()` QoS added to all subscribers of latched topics
  (`planner_output_sub_` in `PDDLSimplePlanParser`, `plan_sub_` in `SimplePlanDispatcher`)
- Service callbacks: `bool (Req&, Res&)` → `void (shared_ptr<Req>, shared_ptr<Res>)`
- All KB service servers use `~/service_name` prefix for correct namespace resolution
- `RPActionInterface::setup()` deadlock fixed with satellite node + `rclcpp::spin_until_future_complete`
- Persistent `kb_svc_node_` member in `RPActionInterface` for dispatch-time KB update calls
- `ros::Time` / `ros::Duration` → `rclcpp::Time` / `rclcpp::Duration`
- `ROS_INFO` / `ROS_WARN` → `RCLCPP_INFO` / `RCLCPP_WARN`
- Action servers: `actionlib::SimpleActionServer` → `rclcpp_action::create_server`
- `callServiceSync` template helper in `PlanDispatcher` / `PlanParser` base classes

#### Python nodes
- `rospy` → `rclpy`; all nodes inherit `rclpy.Node`
- `rospy.Rate` + spin loops → `create_timer`
- Parameters loaded with `declare_parameter` + `get_parameter`
- Complex config (nested dicts) passed as YAML file path via `config_path` parameter
- `rospkg.RosPack().get_path()` → `ament_index_python.packages.get_package_share_directory()`
- Blocking service calls use satellite node + `rclpy.spin_until_future_complete`
- Action clients use async future chain with `add_done_callback`
- Python 2 → Python 3: `dict.iteritems()`, `reduce`, `imp.load_source`, `print` statement
- Dynamic action/message import via `importlib.import_module`

#### VAL / FlexLexer
- `ros2plan_knowledge_base/src/VALfiles/FlexLexer.h` kept as pointer-API version to match pre-generated scanner
- GCC 11 `-O1` internal compiler error avoided by removing explicit optimization flag

### Fixed

- KB service namespace: all 19 KB services moved to `~/` prefix
- POPF binary install path: trailing slash added to `install(DIRECTORY common/bin/ ...)`
- `ros2 service call --spin-time`: replaced with `timeout N ros2 service call`

## [Unreleased]

<!-- Add new changes here -->
