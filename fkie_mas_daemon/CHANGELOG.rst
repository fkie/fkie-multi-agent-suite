^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package fkie_mas_daemon
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

5.13.1 (14.12.2026)
-------------------
* fix: publish latched topics once instead of at 1 Hz
* fix: publish octet fields correctly via ros2 topic pub

5.13.0 (11.12.2026)
-------------------
* feat: added proposals for executables

5.12.0 (09.12.2026)
-------------------
* feat(launch): report current arguments of already loaded launch files

5.11.1 (17.11.2026)
-------------------
* fix: removed cmake_policy from CMakeLists.txt
* fix(SyntaxWarning): 'return' in a 'finally' block
* fix: logging warning messages in lyrical

5.11.0 (16.11.2026)
-------------------
* fix: defaults referring to other launch arguments
* fix(rosstate_jsonify): query container again after list_nodes timed out
* fix(rosstate_jsonify): query containers again for components loaded later
* fix(rosstate_servicer): rebuild node list after container children were queried
* fix(ros_node): stop callbacks and destroy entities before rclpy shutdown
* feat(rosstate_jsonify): add MAS_NS_SCOPED_PID to match only processes in the own mount namespace
* Fix type annotation
* chore(release): prepare 5.11.4
* fix(file_observer): emit a single change event per file save

5.10.3 (30.09.2026)
-------------------
* fix(file_observer): emit a single change event per file save

5.10.2 (20.09.2026)
-------------------
* fix: show running publisher in topic publisher panel

5.10.1 (16.09.2026)
-------------------
* fix(daemon): use non-default WebSocket port for subscriber and introspection services

5.10.0 (15.09.2026)
-------------------
* feat(diagnostics): add visualization for ros.provider.system_diagnostics
* perf(metrics): optimize system load reading and reporting
* added handler for ros.provider.get_system_diagnostic
* improved file observer
* improved kill screen
* fix force refresh screens
* add support for ros.daemon.delay_update_state and update the ros.screen.get_list API

5.9.0 (28.08.2026)
------------------
* Prevent ros2 component containers from being quit too early on launch
* Prevent update of internal ros graph state when no clients are connected to reduce CPU use.

5.8.6 (14.08.2026)
------------------
* Fix node search with variables

5.8.5 (12.08.2026)
------------------
* Clear daemon caches for files, message, and service structs when reloading packages
* fix(screen): correct SIGKILL mapping and harden kill_node
* fix(rosstate_servicer): resolve races in state handling and fix node name/JSON encoding bugs
* More accurate ROS state refresh
* Improvements to launch file loading
* Fix reading of additional environment variables via os.environ in Python launch files

5.8.4 (10.08.2026)
------------------
* Merge pull request #16 from RMichaelSwan/fix/additional-envs
* Merge pull request #17 from RMichaelSwan/fix/component-loading
* fix: restore ExecuteProcess.additional_env reading
* fix: load launch files in background thread to reduce launch time

5.8.3 (29.07.2026)
------------------
* Fixed update ROS_DOMAIN_ID to wrong value while package reload

5.8.2 (09.07.2026)
------------------
* improved stop / update of composable nodes
* improve handle of composable nodes
* added handler to update state of a single lifecycle node

5.8.1 (08.07.2026)
------------------
* added parameter: exclude processes on shutdown ros nodes
* do not terminate 'ros2' processes contain CMakeFiles in command line

5.8.0 (07.07.2026)
------------------
* Improved publisher handling
* Added service introspection
* Added action introspection
* Added action interface

5.7.2 (29.06.2026)
------------------
* Fixed shutdown: do not stop ros2 build processes
* Do not close terminal with remote log while Ctrl+C in less

5.7.1 (13.06.2026)
------------------
* Fix for issue #12

5.7.0 (26.05.2026)
------------------
* Changed callback group for services
* Fixed code warnings

5.6.5 (29.04.2026)
------------------
* fixed update diagnostics state of the nodes

5.6.4 (29.04.2026)
------------------
* Changed the initialization of subscriber node to avoid lost messages on echo topic

5.6.2 (15.04.2026)
------------------
* Added local check to find changes without discovery node
* Added option to terminate ros2 processes

5.6.1 (13.04.2026)
------------------
* Fixed show show daemon log in a terminal

5.6.0 (02.04.2026)
------------------
* Added reset stats for echo topic
* Do not create participants topics if started with zenoh

5.5.0 (01.04.2026)
------------------
* fixed visualization of composable node in some cases
* removed cpu temperature check to avoid high cpu usage
+ added ros domain id to the system nodes

5.4.1 (31.03.2026)
------------------
* improved display of warnings caused by the loading of startup files

5.4.0 (25.03.2026)
------------------
* Fixed use launch-prefix
* Add debug output to find blocking states
* Fixed package name in node list

5.3.1 (24.03.2026)
------------------
* Fixed start nodes with removing environment variables

5.3.0 (24.03.2026)
------------------
* Moved env from node to launch file and added remove_environment to node
* Fixed read include files with let arguments in the name

5.2.2 (23.03.2026)
------------------
* updated test launch files
* copied xml for ros1 to xml_ros1
* changed shutdown process of the daemon node
* fixed read default and launch arguments for included files

5.2.1 (18.03.2026)
------------------
* fixed searching for included files in yaml
* fixed determine the arguments of included xml files

5.2.0 (16.03.2026)
------------------
* Fixed resolve internal vars while load xml launch files
* Include and real path are now two different attributes of the launch include file.
* Added handling for mas/associations parameter
* Removed deprecated 'associations' parameter

5.1.1 (02.03.2026)
------------------
* Changed test launch file

5.1.0 (26.02.2026)
------------------
* Stop subscription node if no listener are available on websocket
* Fixed: kill screens for a node

5.0.0 (05.12.2025)
------------------
* Changed algorithm for updating ros state in daemon
* Applied to changed API for communication with GUI
* Reduced log info output

4.9.0 (28.11.2025)
------------------
* added octet to input elements in publish panel
* changed return value for ros.launch.publish_message

4.8.2 (27.11.2025)
------------------
* Reduced number of service calls for updating composable and lifecycle nodes (2)
* fixed environment variable set in a launch group

4.8.1 (25.11.2025)
------------------
* Reduced number of service calls for updating composable and lifecycle nodes

4.8.0 (24.11.2025)
------------------
* Reduced the effort required for updates
* Reduced count of updates

4.7.2 (18.11.2025)
-------------------
* fixed start publisher with simtime

4.7.1 (14.11.2025)
-------------------
* fixed error when loading 'capability groups' for included files
* added test launch files for capability group

4.7.0 (11.11.2025)
-------------------
* report the requester on each launch file action

4.6.11 (30.09.2025)
-------------------
* fixed crash of the daemon on exception while load_launch

4.6.10 (23.09.2025)
-------------------
* Fixed show_ros_log parameter

4.6.9 (16.09.2025)
------------------
* Fixed update lifecycle state of composable nodes
* Improved update ros2 state
* Fixed start node with multiple launch files

4.6.8 (15.09.2025)
------------------
* Fixed load launch files with arguments inside eval block

4.6.7 (10.09.2025)
------------------
* Fixed force refresh for nodes

4.6.6 (09.09.2025)
------------------
* Fixed start node witch multiple launch files

4.6.5 (05.09.2025)
------------------
* added rosout_to_diag script to daemon
* reduced rate of file modification events

4.6.4 (27.08.2025)
------------------
* Fixed update services
* Added additional checks for status changes when Zenoh is enabled

4.6.3 (01.08.2025)
------------------
* Fixed matching the diagnostic color to node witch is a part of another node

4.6.2 (31.07.2025)
------------------
* Implemented purge of all ros logs

4.6.1 (30.07.2025)
------------------
* Improved match of diagnostic messages to node names

4.6.0 (24.07.2025)
------------------
* Added /mas/diagnostic subscription witch forward only state of local nodes

4.5.10 (17.06.2025)
------------------
* Fixed reload files with new added launch arguments

4.5.9 (11.06.2025)
------------------
* Increased timeout for load composed nodes to 5 sec

4.5.8 (10.06.2025)
------------------
* Fixed load parameter of composable nodes
* Added support of YAML(base) structures in the MAS gui
* Added try catch around the get state blocks to avoid an invalid state of the daemon
* Fixed echo of odometry topics
* Fixed detect changes in included yaml files
* Replace environment variables in xacro files

4.5.7 (10.06.2025)
------------------
* Fixed reload launch files with included yaml files
* Fixed load xml launch file with execute process without namespace

4.5.6 (06.06.2025)
------------------
* Fixed loading parameters of composed nodes in xml launch files
* Fixed load python launch files with composable node list
* Fixed call commands with '{data: xyz}'

4.5.5 (04.06.2025)
------------------
* Fixed change detection of node configuration in referenced yaml files

4.5.4 (03.06.2025)
------------------
* Added support for ros state used with zenoh

4.5.3 (28.05.2025)
------------------
* Added script to restart running mas nodes and reload launch files
* Terminate all child processes when shutting down the screens started by mas
* Force update state after kill_screens
* Fixed set args for included launch files

4.5.2 (27.05.2025)
------------------
* Fixed reducing the size of the arrays for displaying the message in the echo tab
* Fixed calculation of the ros message size
* Fixed start mas commands in a screen

4.5.1 (26.05.2025)
------------------
* Fixed start mas nodes in a screen

4.5.0 (23.05.2025)
------------------
* Added source setup.bash on force refresh package list
* Changed screen configuration, added "shell -$SHEL" to source ros setup.bash defined in .bashrc
* Report warnings from ros2 daemon

4.4.8 (19.05.2025)
------------------
* Added autostart option to daemon
* Fixed adding included configuration files for observe

4.4.7 (14.05.2025)
------------------
* Fixed load composable nodes

4.4.6 (08.05.2025)
------------------
* Skip timer on start nodes if shift was pressed
* Fixed load launch files in ros galactic

4.4.5 (06.05.2025)
------------------
* Fixed load with default parameters
* Fixed remove timeouted daemons

4.4.4 (06.05.2025)
------------------
* Fixed exception on unknown hostname

4.4.3 (06.05.2025)
------------------
* Show launch arguments only of the top launch file while load

4.4.2 (05.05.2025)
------------------
* Fixed load parameter of composable nodes

4.4.1 (05.05.2025)
------------------
* Fixed remove outdated daemons

4.4.0 (02.05.2025)
------------------
* Use local addresses if no discovery node available, but a screen for a node was found
* Remove outdated discovered daemons
* Added the possibility to search for a process of a node to stop

4.3.10 (30.04.2025)
------------------
* Fixed read capability group parameter of composable nodes
* Updated hostname detection for providers

4.3.9 (29.04.2025)
------------------
* Fixed: return real paths for included launch files

4.3.8 (25.04.2025)
------------------
* Fixed: launch nodes with args if it contains find-pkg-share

4.3.7 (23.04.2025)
------------------
* Use QoS of available topics on start a new publisher
* Fixed reloading of python launch files that use or modify environment variables

4.3.6 (10.04.2025)
------------------
* Added parameter change detection on reload file
* Fixed update of available screens
* Fixed call service, it was broken after added action handling

4.3.5 (03.04.2025)
------------------
* Added more info to clear logs reply

4.3.4 (02.04.2025)
------------------
* Added support for action feedback subscription and send_goal call
* Added handle of proprietary service call for '%s/logger_list' to get list of all available logger names
* Fixed start nodes with complex executables, like 'ruby $(which gz) sim'
* Fixed launch configuration with OpaqueFunction

4.3.3 (28.03.2025)
------------------
* Handle set_env and unset_env of the launch files

4.3.2 (14.03.2025)
------------------
* Workaround for launch-prefix in jazzy

4.3.1 (06.03.2025)
------------------
* Use own method to get included files in XML format

4.3.0 (01.03.2025)
------------------
* Replaced get_participants service by latched participants topic for communication between daemon and discovery

4.2.4 (28.02.2025)
------------------
* Fixed split string arrays in parameter and publisher dialogs by a comma, but not if the comma is inside '"'
* Fixed launch if used find-pkg-share

4.2.3 (10.02.2025)
------------------
* fixed unload not existing files

4.2.2 (05.02.2025)
------------------
* fixed call service with useNow parameter

4.2.1 (03.02.2025)
------------------
* fixed start subscriber without qos (ROS2)

4.2.0 (30.01.2025)
------------------
* Added parameter to set the length of the arrays for topic echo
* Added error report for list parameters
* Check parameter after value was set

4.1.2 (28.01.2025)
------------------
Start subscriber using qos parameter

4.1.1 (24.01.2025)
------------------
Added test node for parameter
Fixed: get message struct data if sequence has defined length
Fixed: do not use 'now' for galactic version

4.1.0 (23.01.2025)
------------------
Added 'now' to publisher
Added descriptor to parameter
Propagate errors in parameter interface to the GUI

4.0.0 (21.01.2025)
------------------
* added new message ros.launch.get_message_types
* fixed kill node if None was given as signal
* added get_services and get_topics to websocket interface
* fixed kill all screens on shutdown

3.5.0 (14.01.2025)
------------------
* Added read-only parameter to FileItems that are reported to Websocket

3.4.0 (12.01.2025)
------------------
* changed communication with mas discovery
* fixed call service, which stops rclpy.spin() after call

3.3.2 (10.01.2025)
------------------
* added stop for execute process and visualization for screen processes
* fixed: show screens of not running nodes e.g. ExecuteProcess, see issue #4

3.3.1 (09.01.2025)
------------------
* fixed daemon for galactic

3.3.0 (08.01.2025)
------------------
* fixed call ros2 service

3.1.2 (2024-10-11)
------------------
* fkie_mas_daemon: fixed detection of nodelet manager for nodelets.

3.1.1 (2024-09-17)
------------------
* fkie_mas_daemon: fixed system node determination in ROS2.
* Contributors: Alexander Tiderko

3.1.0 (2024-09-2)
------------------
* fkie_mas_daemon: fixed --force parameter.
* fkie_mas_daemon: use ROS_DOMAIN_ID environment to calculate websocket port in ROS1 and ROS2.
* Contributors: Alexander Tiderko

3.0.5 (2024-07-24)
------------------
* fkie_mas_daemon: added dynamic-reconfigure.py script
* Contributors: Alexander Tiderko

3.0.4 (2024-07-19)
------------------
* fkie_mas_daemon: changed return type of ros.launch.changed uri
* Contributors: Alexander Tiderko

3.0.2 (2024-07-15)
------------------
* fkie_mas_daemon: fixed warning about invalid ros name in subscriber node
* fkie_mas_daemon: fixed forward latched messages
* Contributors: Alexander Tiderko

3.0.0 (2024-07-05)
------------------
* fkie_mas_daemon: replaced crossbar by websocket
* fkie_mas_daemon: changed kill signal to SIGTERM to stop nodes in ROS2
* Contributors: Alexander Tiderko

2.0.0 (2024-01-24)
------------------
* fkie_mas_daemon: new version based on fkie_multimaster
* Contributors: Alexander Tiderko
