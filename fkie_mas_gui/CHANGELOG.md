# Changelog

## 5.16.2 - 16.12.2026

- refactor(zenoh): make override environment variable handling more flexible

## 5.16.1 - 14.12.2026

- [fkie_mas_daemon] fix: publish latched topics once instead of at 1 Hz
- [fkie_mas_daemon] fix: publish octet fields correctly via ros2 topic pub
- refactor(colors): replace hardcoded color constants with theme colors
- feat(theme): add color editor dialog for themes

## 5.16.0 - 14.12.2026

- fix(updater): offer differing versions and drop stale update info
- fix(renderer): fill window height in framed terminal windows
- refactor(renderer): unify external window apps with shared hooks
- refactor: extract the logger into src/lib/app-logger
- refactor: extract command line handling into src/lib/app-cli
- feat(app-settings): plugin parameters, history, slider and embeddable list
- fix(terminal): find screen in new window and correct layout
- fix: configure the libraries in bootstrap() so external windows work
- refactor: extract theme handling into src/lib/app-theme
- refactor: extract window state and window controls into src/lib/app-window
- fix: mask secrets in logs, serve static files with root, return unsubscribe from preload
- fix(app-settings): validate centrally, avoid lost updates and debounce races
- refactor: move settings/state persistence to reusable src/lib/app-settings package

## 5.15.0 - 11.12.2026

- refactor(settings): replace per-param renderers with declarative widgets
- docs(readme): environment variables and config files
- feat(storage): replace IndexedDB with file-based settings and state
- fix(layout): detect open tabs across all layouts and avoid border toggle
- feat(run-node): show history entries vertically
- feat(renderer): style custom title bar and add window frame
- refactor(main): detach from terminal
- feat(renderer): show app icon in custom title bar
- fix(main): single instance lock
- feat(titlebar): added frameless mode with own titlebar
- fix: update tooltip of variable in open launch files editor after reload
- feat: added tab run node without launch files
- fix(editor): tooltip for values of variables in xml launch files
- refactor: improved xml proposals/highlighter for ros2
- feat: added path proposals
- [fkie_mas_daemon] feat: added proposals for executables
- style: updated number input in parameter panel
- style: improve theme styling and appearance

## 5.14.0 - 09.12.2026

- refactor: centralize status colors in the MUI theme
- style: improve theme styling and appearance
- [fkie_mas_daemon] feat(launch): report current arguments of already loaded launch files
- feat(gui): full reload of launch files with argument dialog on request and argument changes
- [fkie_mas_pylib] feat(api): added request_loaded_args to LaunchFile interface and fix ruff warnings in launch interface
- feat(update): allow installing MAS without sudo via su (root or other user)
- fix(nodes): replace lifecycle context menu with overflow menu

## 5.13.2 - 09.12.2026

- fix(icons): remove desktopName to restore external window taskbar icon
- fix(layout): tabs not opening in HOSTS mode and several panel issues

## 5.13.1 - 07.12.2026

- fix(theme): import of cosmic themes with same name but different filename

## 5.13.0 - 07.12.2026

- feat(theme): added support for cosmic .ron themes
- feat(startup): add user defined source file to the start environment
- chore(pre-commit): updated pre-commit and fixed warnings/errors
- chore(deps): upgrade dependencies and adapt to their new APIs
- [fkie_mas_pylib] fix(lyrical): renamed warn to warning
- fix(logging): improved performance of the logger
- fix: display topic data from topics with the same name across different domains

## 5.12.1 - 17.11.2026

- [fkie_mas_daemon, fkie_mas_discovery, fkie_mas_meta, fkie_mas_msgs, fkie_mas_pylib, fkie_mas_sync] fix: removed cmake_policy from CMakeLists.txt
- [fkie_mas_daemon, fkie_mas_pylib] fix(SyntaxWarning): 'return' in a 'finally' block
- feat: changed view of unassigned host entry
- [fkie_mas_daemon] fix: logging warning messages in lyrical

## 5.12.0 - 16.11.2026

- fix(updater): fetch available versions
- [fkie_mas_daemon] fix: defaults referring to other launch arguments
- fix: use local monaco editor instead download it on startup
- feat: added menu to start a new terminal for a host
- fix: environment mit double ";"
- [fkie_mas_daemon] fix(rosstate_jsonify): query container again after list_nodes timed out
- [fkie_mas_daemon] fix(rosstate_jsonify): query containers again for components loaded later
- [fkie_mas_daemon] fix(rosstate_servicer): rebuild node list after container children were queried
- [fkie_mas_daemon] fix(ros_node): stop callbacks and destroy entities before rclpy shutdown
- feat(HostTreeView): list nodes no daemon claims once under an unassigned group
- [fkie_mas_daemon] feat(rosstate_jsonify): add MAS_NS_SCOPED_PID to match only processes in the own mount namespace
- [fkie_mas_daemon] Fix type annotation
- fix(deps): resolve security vulnerabilities via npm audit fix
- fix(readme): install script path

## 5.11.4 - 30.09.2026

- feat(ui): explain SIGTERM shutdown issue in "Multiple Screens" tooltip
- fix(queue-status): stack progress label above progress bar
- fix(ui): highlight node count and improve restart prompt readability
- fix(HostTreeViewPanel): fix killing nodes with kill_on_stop set on stop and restart
- fix(parameter-editing): normalize bool and float values for launch files
- fix(FileEditorPanel): hide parameter confirm buttons and load files dependencies
- [fkie_mas_daemon] fix(file_observer): emit a single change event per file save
- feat(workflow): enabled delete old releases workflow

## 5.11.3 - 20.09.2026

- [fkie_mas_daemon] fix: show running publisher in topic publisher panel

## 5.11.2 - 17.09.2026

- fix(tsc-typecheck): removed unused variable
- feat(long-press-button): trigger action on release only when button is focused
- fix: open logs with setting without {LOG_FILE}
- fix: enable closing tabs with middle-click in domain layouts
- docs: updated pre-commit
- chore: ignore style-only revision in git blame
- [fkie_mas_daemon, fkie_mas_discovery, fkie_mas_msgs, fkie_mas_pylib, fkie_mas_sync] style: apply pre-commit
- build: add pre-commit configuration and developer docs
- chore(gui): consolidate formatting and linting on Biome
- fix lint warnings
- removed react-json-tree
- removed jtest
- [fkie_mas_daemon] docs(daemon): improve MAS Daemon README

## 5.11.1 - 16.09.2026

- [fkie_mas_daemon] fix(daemon): use non-default WebSocket port for subscriber and introspection services
- fix(terminal): correct emulator option handling and command reporting
- fix(xml): support composable_node tags and harden xmlNodeBlockAt
- fix(nodes): stop composable nodes and their container in the correct order
- fix(LaunchFileModal): keep input focus and fix history/choices deletion
- fix: open log or screen on node double-click and middle-click

## 5.11.0 - 15.09.2026

- docs: add URL documentation for system diagnostics
- fix(provider-panel): correct background colors for start commands
- feat(config): warn when ZENOH_CONFIG_OVERRIDE is set
- feat(editor): hide minimap by default
- refactor(terminal): use highlight icon instead of search icon
- [fkie_mas_daemon] feat(diagnostics): add visualization for ros.provider.system_diagnostics
- [fkie_mas_daemon] perf(metrics): optimize system load reading and reporting
- [fkie_mas_pylib] feat(websocket): add handler to retrieve subscription for an URL
- show system warnings for high CPU or network usage
- [fkie_mas_daemon] added handler for ros.provider.get_system_diagnostic
- feat(HostItem): always expose time actions via three-dots options menu
- feat: add a context menu to host tree items for accessing time settings
- feat: add the ability to move tabs between the main and domain layouts
- fix: prevent the update terminal from opening in a domain tab
- fix: prompt before closing dirty editor tabs and select the node tab afterward
- fix: fetch the ttyd token
- fix: keep the border visible when closing one of multiple tabs
- fix: enable error highlighting when no screen is available
- [fkie_mas_daemon] improved file observer
- [fkie_mas_daemon] improved kill screen
- add delay for ros status update on actions like start stop or kill
- [fkie_mas_daemon] fix force refresh screens
- update the description of ros.screen.get_list
- [fkie_mas_daemon] add support for ros.daemon.delay_update_state and update the ros.screen.get_list API
- add description for ros.daemon.delay_update_state
- [fkie_mas_pylib] fix: allow multiple subscriptions to the same WebSocket topic
- Improve terminal panel and add a description row with action buttons
- hide warning while close terminal
- feat: allow parameters and logger to be opened from domain tabs
- refactor: improve layout organization by grouping tabs by domain
- fix: detect changes to the same file across multiple domains
- fix: reduced close events
- fix: close tabs in domain on popout
- open editor inside domain tab
- fix: decoration of linenumber
- fix: incomplete string escaping or encoding

## 5.10.2 - 10.09.2026

- fix: install update when no ttyd process is running
- fix: ensure correct node selection across multiple domains
- fix: prevent node deselection when updating another domain tab
- fix: prevent nodes from restarting twice

## 5.10.1 - 07.09.2026

- fix crash after close terminal tab
- [fkie_mas_daemon] fix: prevent monitors from re-arming their timer after cancellation
- [fkie_mas_daemon] fix: do not let monitor timers block mas-daemon shutdown

## 5.10.0 - 28.08.2026

- [fkie_mas_daemon] Prevent ros2 component containers from being quit too early on launch
- [fkie_mas_daemon] Prevent update of internal ros graph state when no clients are connected to reduce CPU use.

## 5.9.13 - 21.08.2026

- Fix edge cases with previous approach to headless startup
- fix: do not apply --join-ws in hidden headless window to fix cpu use regression in mas-daemon

## 5.9.12 - 14.08.2026

- Fix host display changing its height
- [fkie_mas_daemon] Fix node search with variables
- Add or open parameters directly in launch file
- Fix: correctly track modified launch files
- Fixed load monaco in external window
- Add version selection to update channel

## 5.9.11 - 12.08.2026

- Anchor launch dialog to prevent upward growth and focus loss when scrolling parameters
- Prevent endless scrolling in launch dialog parameters
- Updated dependency styles and information
- Make external ROS application buttons span the full width.
- Fix duplicate file entries in external editor
- Update dependency minor versions
- [fkie_mas_daemon] Clear daemon caches for files, message, and service structs when reloading packages
- Added copy button to editor toolbar
- [fkie_mas_pylib] fix(websocket): fix race conditions, handler cleanup and JSON errors in client and server
- [fkie_mas_daemon] fix(screen): correct SIGKILL mapping and harden kill_node
- [fkie_mas_daemon] fix(rosstate_servicer): resolve races in state handling and fix node name/JSON encoding bugs
- Added sub capability groups
- [fkie_mas_daemon] More accurate ROS state refresh
- [fkie_mas_daemon] Improvements to launch file loading
- [fkie_mas_daemon] Fix reading of additional environment variables via os.environ in Python launch files
- Fixed: invalid Version while check for update

## 5.9.10 - 10.08.2026

Merge pull request #16 from RMichaelSwan/fix/additional-envs
Merge pull request #17 from RMichaelSwan/fix/component-loading
fix: restore ExecuteProcess.additional_env reading
fix: load launch files in background thread to reduce launch time

## 5.9.9 - 30.07.2026

Fixed open content (log, screen) in external terminal

## 5.9.8 - 29.07.2026

Fixed update ROS_DOMAIN_ID to wrong value while package reload

## 5.9.7 - 27.07.2026

Fixed quote values for RMW environment in host launch configurations

## 5.9.6 - 23.07.2026

Adds a close button if a single closable tab is hidden in stretched tabset
Added info to host row showing why/how this host was included
Added lyrical ubuntu packages

## 5.9.5 - 22.07.2026

Do not use the CLI argument for host in the new provider configuration
Fixed validation of the CLI arguments for ros-domain-id and host

## 5.9.4 - 22.07.2026

Added join-ws command line argument
Updated Vite configuration to pass cliArgs to the development server
Fixed update ros domain id from ros state of the provider
Do not start the daemon if only the --join argument is specified
Avoid unnecessary checks for new updates

## 5.9.3 - 21.07.2026

Fixed error with duplicate tab id
Improved open popouts in browser mode
Hide hint dialog if join or start argument was provided
Fixed dark mode in headless mode
Fixed --join cli argument in headless mode
Improved infos in load launch dialog

## 5.9.2 - 09.07.2026

Switched to google icons for external components
Fixed open action in external windows
Show load launch file dialog while requesting launch parameter
Improved stop / update of composable nodes
Improve handle of composable nodes
Added executer pool for websocket to reduce blocked rpc calls
Added handler to update state of a single lifecycle node

## 5.9.1 - 08.07.2026

Added parameter: exclude processes on shutdown ros nodes
Do not terminate 'ros2' processes contain CMakeFiles in command line
Show node name in service and action dialogs
Added additional information about useful introspection parameters
The ability to change the introspection parameter has been added, where available.
Updated layout of dialogs for services and actions
Added long press button for service and action

## 5.9.0 - 07.07.2026

Changed close procedure of external subscription
Improved publisher handling
Updated icons for introspection tabs
Fixed start with zenoh config
Open dialogs for services and actions externally
Added service introspection
Added action introspection
Added action panel
Added action interface
Show error on service call timeout
Fixed delayed update of the domain tab on closing editor tab

## 5.8.1 - 02.07.2026

Fixed icons of the tabs and delay on rerender domain tab
Added export/import/reset settings/states
Store settings and app states in a database instead of localStorage
Fixed resolve xml includes of not existing files

## 5.8.0 - 29.06.2026

Show the hint about configurations only once
Fixed shutdown: do not stop ros2 build processes
Added info in terminal if provider is not connected
Fixed open daemon log from Hosts panel on errors
Do not close terminal with remote log while Ctrl+C in less
Updated generation of bash environment for new terminals
Added button to switch between dedicated tabs for domains or hosts
Added global parameter for tooltip delay
Updated flexlayout to new version
Reduced re-renders on ros node updates

## 5.7.5 - 23.06.2026

Added ros environment to host details
Fixed tooltip in nodes control buttons
Allow set port and auto-connect in start configuration
Fix for issue #12

## 5.7.4 - 22.06.2026

Do not show "update available" in web version if prerelease is installed
In HostView, highlight the item currently selected
Fixed wrong format of environment for external terminal

## 5.7.3 - 18.06.2026

Fixed join configuration handling in webbrowser
Fixed navigation in ExplorerTree of the editor
Fixed open external editor on slow hosts
Updated tooltip of the host name in hosts panel
Updated style of the hosts panel
Moved start external app button to hosts row

## 5.7.2 - 13.06.2026

Wait until the log file has been created when viewing the log
Fix for issue #12
Ask for credentials on github rate limit

## 5.7.1 - 11.06.2026

Expand long log items on click

## 5.7.0 - 26.05.2026

Changed callback group for services
Fixed code warnings

## 5.6.16 - 21.05.2026

Changed icon for "use-sim-time" in publisher dialog
Fixed update domain ids for external apps dialog
Fixed format in details panel
updated versions in dependencies info

## 5.6.15 - 13.05.2026

Fixed restart nodes
Connect to all available configurations, not just local ones
If multiple configurations are available, do not establish multiple connections to the same host
Changed error output on kill nodes to debug
Bump version of dependencies
Changed filter in topic echo panel

## 5.6.14 - 30.04.2026

Fixed expand

## 5.6.13 - 30.04.2026

Changed expanded provider on connect
Fixed delay visualization after reconnect
Fixed multiple starts on password request

## 5.6.12 - 29.04.2026

Added long press button to topics
Added long press for topic actions in details panel
Changed long press actions to open terminal
Fixed: bad setState() call inside `HostTreeView`
Performance updates in host tree view
Reduced react states in group item
Improved performance while setting node icon
Fixed update diagnostics state of the nodes

## 5.6.11 - 29.04.2026

Changed the initialization of subscriber node to avoid lost messages on echo topic

## 5.6.10 - 29.04.2026

Added config override for zenoh daemon
Added debug output to find issues with restart node
Fixed removing old warning states
Fixed deselected item after start/stop nodes

## 5.6.9 - 27.04.2026

Increased timeout while load launch call and added info if connection error occurs
Improved connection performance at startup

## 5.6.8 - 23.04.2026

Added long press to load a launch file
Added long press button to restart mas nodes
Fixed start configuration with deprecated parameter

## 5.6.7 - 21.04.2026

Added more options to override DDS environment
Reduced count of updates
Fixed copy whole command string to clip board

## 5.6.6 - 15.04.2026

Added long press actions for control buttons
Added terminate ros button
Fixed the lag when a provider reconnects
Added option to put zenoh-daemon screen to spam nodes
Added local check to find changes without discovery node
Removed question to kill process

## 5.6.5 - 14.04.2026

Added count nodes to host entry
Expand on load launch file
Read environment of the remote host to get DDS specific start prefix
Fixed show environment prefix in details panel
Fixed warning in virtualized package list
Fixed show current state in the host row
Added copy button for command with environment

## 5.6.4 - 13.04.2026

Fixed show show daemon log in a terminal
Fixed wrong selected host on open publisher panel from details tab
Added option to start zenoh daemon
Changed zenoh config to client mode

## 5.6.3 - 08.04.2026

Changed zenoh to peer mode

## 5.6.2 - 08.04.2026

Changed zenoh configuration
Fixed domain id of discovered hosts

## 5.6.1 - 07.04.2026

Fixed count nodes in subgroups
Fixed initialization with domain ids of external apps dialog
Added domain id splitting for nodes, topics and services tab
Fixed wrong host colors on startup
Try to connect before start provider
Updated content-security-policy
Added tooltip to reset start button in echo panel
Added support for multiple domains
Improved queue action type
Fixed open multiple loggers
Fixed restart nodes, if the user should select process to kill
Fixed store history launch files with same path
Fixed switch to history after load launch file
Improved filter packages

## 5.6.0 - 02.04.2026

Added reset stats in echo topic panel
Changed zenoh parameter in start configuration
Fixed start terminals with correct environment variables
Fixed network/domainId
Fixed connect to local start configurations on startup
Fixed node visualization with different domain ids on the same host
Do not create participants topics if started with zenoh
Improved check for running nodes
Do not colorize start configurations
Improved host to color

## 5.5.0 - 01.04.2026

Added ros domain id to the system nodes
Added zenoh override configuration parameter in settings
Added domain id to the provider name
Fixed expand launch directory in package explorer
Added ros.path.get_list
Disabled watchdog check of the websocket
Removed cpu temperature check to avoid high cpu usage
Fixed visualization of composable node in some cases

## 5.4.4 - 31.03.2026

Fixed navigation with arrow keys in parameter panel
Changed parameter type label
Fixed scroll in parameter panel

## 5.4.3 - 31.03.2026

Added info about start configuration

## 5.4.2 - 31.03.2026

Improved description of start configuration
Fixed select RMW_IMPLEMENTATION in start configuration
Do not select group on manual node selection
Changed zenoh start port number
Added start configurations
Test new start configurations
Improved include files resolve
Select the launch directory when searching for a package
Improved display of warnings caused by the loading of startup files
Removed mui-markdown: it caused causes crash by click on about info
Improved package explorer: expand launch directory by default
Fixed warning while handling unknown xml tags

## 5.4.1 - 26.03.2026

Improved connect dialog: added info about start commands
Improved connect dialog: opens the host list box to top

## 5.4.0 - 25.03.2026

Added watchdog for websocket connection
Added zenoh multicast prefix with port modified with ROS_DOMAIN_ID
Fixed history in launch file dialog
Fixed initialize monaco in external window
Fixed use launch-prefix
Add debug output to find blocking states
Added reconnect for websocket
Added info about connecting in extern windows
Fixed display nodes the equal name on different hosts
Fixed package name in node list

## 5.3.2 - 24.03.2026

Fixed show filter info in nodes tab

## 5.3.1 - 24.03.2026

Fixed start nodes with removing environment variables

## 5.3.0 - 24.03.2026

Changed handling of environment provided by launch config
Moved env from node to launch file and added remove_environment to node
Fixed read include files with let arguments in the name
Search for <let .../> declarations and show in hovered info
Added more document symbols
Fixed restart nodes if only one not running node should be restarted

## 5.2.6 - 23.03.2026

Improved format of hovered description
Fixed resolve arguments while load launch file
Send notifications about launch load/reload/unload after action is complete
Added hover info for $(var ...) statements
Add info for filtered nodes by search bar
Show alert component on errors while load launch file
Fixed read default and launch arguments for included files
Added hover with value for $(var ...) statements

## 5.2.5 - 19.03.2026

Apply the multi-screen icon to the group

## 5.2.4 - 19.03.2026

Fixed show extended info on select topic
Use virtuoso to view topics
Fixed filter remote nodes
Removed isMaximized from window statekeeper

## 5.2.3 - 19.03.2026

Fixed update package name in the editor
Improved open external window
Select the “Nodes” tab when closing the editor tab
Do not automatically delete your own changes if the file has been saved remotely
Fixed close reload ask bar if file was reloaded by different gui
Fixed enable save button on editor changes

## 5.2.2 - 18.03.2026

Fixed searching for included files in yaml
Fixed determine the arguments of included xml files
Fixed copy install link

## 5.2.1 - 17.03.2026

Fixed open terminal and subscriber in external windows

## 5.2.0 - 16.03.2026

Fixed resolve internal vars while load xml launch files
Fixed resolve links on first open editor
Fixed duplicate entries when completing in the editor
Fixed display of the same file in different tabs
Include and real path are now two different attributes of the launch include file.
Revised the Monaco editor
Added allow_substs attribute to proposals and highlighter
Replaced stop by pause button in echo dialog
Reorganization of the management of the Monaco models
Improved queue handling for node actions
Added handling for mas/associations parameter
Removed deprecated 'associations' parameter
Fixed the display of orphaned nodes from remote providers

## 5.1.1 - 02.03.2026

Added warning if logger options of a node are not available
Fixed group selection in node tree
Fixed showing lifecycle for groups with non-running nodes
History entries are not deleted when the length of the history is reduced.
Added history editor for published message
Adding history editor for published messages
Checks in the echo panel whether a subscriber is still running
Improved info while set date
Improved set time by iterating and added time difference

## 5.1.0 - 26.02.2026

Stop subscription node if no listener are available on websocket
Added event for subscriptions to websocket
The warning for multiple screens has been moved to the beginning of the node name and a control context menu has been added.
Added warning in Echo Panel when multiple MAS subscribers are detected
Fixed duplicate host entries when daemon was started with a domain name.
Fixed setting “use now” from history in the publish panel

## 5.0.5 - 05.02.2026

Fixed behavior when collapsing JSON in the topic echo panel

## 5.0.4 - 22.01.2026

Fixed starting the entire capability group if its name contains spaces
Fixed install script and include OS-CODENAME into search for debian files

## 5.0.3 - 16.01.2026

Fixed wrong state of unsaved files
Fixed multiple "follow link" in editor

## 5.0.2 - 22.12.2025

Fixed update launch files
Fixed open terminal in external window

## 5.0.1 - 18.12.2025

Fixed update launch info of a node after load or unload a launch file
Fixed downgrade to release channel

## 5.0.0 - 05.12.2025

Added arm64 to build debs
Documentation updated and relevant sections in the code adjusted
Refactor workflow to support multiple OS and architectures
Behavior changed to update ROS status
Changed algorithm for updating ros state in daemon
Fixed manager tag in nodes info
Reduced log info output
Changed connected info to success
Fixed deselection topics/services on click on action button

## 4.9.0 - 28.11.2025

Allow deselection of topics, services, and nodes
Added octet to input elements in publish panel
Fixed open publish panel if no topic is selected
Optimized handling in the publish panel

## 4.8.2 - 27.11.2025

Removed snackbar info
Log panel revised
Fixed layout that is corrupted after MAS update and layout reset
Changed update strategy of the ros nodes
Fixed environment variable set in a launch group
Adjust default layout weights
Added warning for true/false in launch dialog
Added warning for true/false not capitalized in XML launch files
Renamed "Node Details" to "Details" tab
Show host details in the node details window instead of in a new tab

## 4.8.1 - 25.11.2025

Reduced number of service calls for updating composable and lifecycle nodes
Fixed "Use of externally-controlled format string" warning

## 4.8.0 - 24.11.2025

Added ROS graph change detection to discovery node
Fixed forced update topic and service list
Reduced count of updates
Added id to RosTopic and RosService
Added tooltip for CMD in node details
Do not show errors in the snackbar for already running requests
Fixed deselection of nodes when they are updated
Changed the highlighting when hovering
Reduced the effort required for updates
Fixed error when processing the stop queue
Fixed version update info, if updates have not yet been checked for after startup
Updated cli description

## 4.7.3 - 18.11.2025

Highlight true/false in XML launch files
Added let proposal
Fixed proposals for unless and if in XML launch file
Fixed go back/forward in editor

## 4.7.2 - 18.11.2025

Load launch file on pressed enter load dialog
Added option to start publisher with simtime
Close load dialog before loadings the launch file to avoid multiple load trigger
Added lifecycle context menu to node name
Added namespace tag for composable_node in XML launch file proposals
Improved log settings

## 4.7.1 - 14.11.2025

fixed error when loading 'capability groups' for included files

## 4.7.0 - 11.11.2025

Added notification if launch file was reloaded by another instance
Fixed: sorting nodes in the host view
Evaluate wildcard hostnames in the ssh configuration
Improved host input in the connection dialog
Updated vite dependency version
Fixed the style of the “Node Details” tab when the namespace is too long

## 4.6.15 - 30.09.2025

Fixed crash of the daemon on exception while load_launch
Fixed updating the package list when a package is selected

## 4.6.14 - 25.09.2025

Disabled pop-outs for headless mode
Changed location of the info box in the packages tab
Fixed join operator for headless mode
Fixed "Missing rate limiting" reported by CodeQL

## 4.6.13 - 23.09.2025

Fixed open connect dialog if daemon is not running and ros_domain_id is not set

## 4.6.12 - 23.09.2025

Fixed load included link decorations
Fixed open date context menu

## 4.6.11 - 23.09.2025

Added button to show daemon log for ros2 if start was failed
Fixed show_ros_log parameter (for ROS2 daemon)
Fix to avoid showing multiple local provider
Ensure that no two items with the same ID are inserted into the launch history
Do not use the RMW_IMPLEMENTATION by default from environment

## 4.6.10 - 22.09.2025

Fixed update debian packages with external terminal

## 4.6.9 - 22.09.2025

Added host command line option
Added commandline parameters for headless mode
Added headless server to debian package
Added warning if multiple nodes with same name are defined in a launch file
Add info dialog if ros was not sourced

## 4.6.8 - 18.09.2025

Added start in headless mode
Added echo for deb build script
Fixed icon of installed mas gui
Updated parameter panel design
Fixed double click handling in nodes tab
the sudo password is requested at the beginning of the installation.

## 4.6.7 - 16.09.2025

Fixed icon for lifecycle of composable node
Fixed update lifecycle state of composable nodes
Improved update ros2 state
Fixed start node with multiple launch files
Fixed rendering of the log tab

## 4.6.6 - 16.09.2025

Fixed update screens for ros1 nodes
Fixed update group state in nodes tab
Fixed group state with groups only
Fixed render error with ros1 nodes
Fixed format xml

## 4.6.5 - 15.09.2025

Fixed show capability groups for ros1
Fixed load launch files with arguments inside eval block
Fixed reload topic and service list
Show launch file icons only, if more then one or zero are loaded
Added option to differ launch with default and zero domain id

## 4.6.4 - 10.09.2025

Fixed force refresh for nodes
Update MAS even without TTYD running.
Fixed wait option in install debian script

## 4.6.3 - 10.09.2025

Fixed determination of the port based on the ROS domain ID for ROS1

## 4.6.2 - 09.09.2025

Fixed location info shown in gui (discovery node for ROS1)
Added launch file indicator for nodes
Fixed a selection of launch-file when multiple are available
Fixed start node witch multiple launch files (daemon node for ROS2)
Changed group of some parameter settings

## 4.6.1 - 05.09.2025

added rosout_to_diag script to daemon
fixed losing focus in the editor after saving
reduced rate of file modification events

## 4.6.0 - 02.09.2025

Added option to change the button location
Added option for default behavior when double-clicking on running nodes
Added possibility to add namespace to capability group
Updated overview image
Show local topics/services without node name in Node Details tab

## 4.5.10 - 27.08.2025

Added a hit for discovery if zenoh is used
Show service info also if no services available
Fixed update services
Added additional checks for status changes when Zenoh is enabled
Open log instead of screen on double click
Changed separator for PIDs in node details view
Fixed statistics visualization in echo tab

## 4.5.9 - 01.08.2025

Fix for error: Minified React error #300
Allow downgrades in install script

## 4.5.8 - 01.08.2025

Added diagnostic history to node details tab
Balanced prioritization of diagnostic level and custom color

## 4.5.7 - 01.08.2025

Calculate the mean color for group with colorized nodes
Fixed matching the diagnostic color to node witch is a part of another node
Improved install script with hash check and more info

## 4.5.6 - 31.07.2025

Implemented purge of all ros logs

## 4.5.5 - 31.07.2025

Improved topic echo panel
Fixed update color of the node

## 4.5.4 - 30.07.2025

Added filter option to show whole message in echo tab
Improved match of diagnostic messages to node names
Added external panel for publish topics
Fixed horizontal scroll bar in Node Details tab

## 4.5.3 - 29.07.2025

Added options for SPAM and log prefix parameter
Any node can now be placed in SPAM group
Added ros2 tf tree launcher
Fixed scroll behavior in Package Explorer tab
Fixed group intent in Nodes, Packages and Parameter tabs

## 4.5.2 - 28.07.2025

Changed view for launch file in "Node Details" tab
Anchors title bar in the "Node Details" tab
Fixed collapse launch parameter in node details tab

## 4.5.1 - 28.07.2025

Fixed update after "get log paths" in node details panel
Improved error message on connection errors

## 4.5.0 - 24.07.2025

Show user defined color for node published as KeyValue {key: color, value: rgba(126, 64, 64, 0.8)} of DiagnosticStatus on /mas/diagnostic
Improved style of node details, topics, service and parameter tabs
Improved the performance of updating the Node Details tab
Fixed show incompatible qos
Update parameter panel for one node if node is updated
Show the name of the node instead of 1 if restart of the node is requested
Fixed load of set_env instructions
Refactored NodeDetailsPanel
Bump version of dependencies to fix vulnerabilities
0f32e6f replace reload button
Changed search package combobox visualization

## 4.4.13 - 10.07.2025

Improved packages tab
Show connection state in nodes tab
Fixed show ghosts of timeouted providers
Improved providers timeout visualization
Fixed restart of nodes that have crashed and have an unknown status

## 4.4.12 - 17.06.2025

Improved launch dialog: add true/false to history if value is true or false and no history available
Fixed proposals for if and unless for ros2
Fixed reload files with new added launch arguments
Fixed install script uri in readme

## 4.4.11 - 11.06.2025

Show indicator if all nodes in the group are not local
Increased timeout for load composed nodes to 5 sec
Added composable nodes to XML highlighter
Fixed highlighting and proposals for push_ros_namespace
Changed 'no discovery' error to warning
Fixed uri for update remote mas packages
Do not show nodes which are detected as local on remote host

## 4.4.10 - 10.06.2025

Fixed load parameter of composable nodes
Added support of YAML(base) structures in the MAS gui
Added try catch around the get state blocks to avoid an invalid state of the daemon
Fixed echo of odometry topics
Fixed detect changes in included yaml files
Replace environment variables in xacro files

## 4.4.9 - 10.06.2025

Fixed reload launch files with included yaml files
Fixed load xml launch file with execute process without namespace

## 4.4.8 - 06.06.2025

Added drop down box for files in config editor
Fixed loading parameters of composed nodes in xml launch files
Fixed load python launch files with composable node list
Fixed call commands with '{data: xyz}'

## 4.4.7 - 05.06.2025

Added option to force the use of the rmw implementation set for mas gui
Do not cancel the start process if something has been printed on the error terminal
Fixed build discovery with ros kilted, switched from fastrtps to fastdds
Added name attribute to executable tag
Added option to select a directory in launch options dialog
Fixed show history in load dialog if only one option is available

## 4.4.6 - 04.06.2025

Fixed change detection of node configuration in referenced yaml files

## 4.4.5 - 03.06.2025

Added support for ros state used with zenoh
Changed install url using wget
Fixed warnings in install script
Fixed tooltip description for kill timeout

## 4.4.4 - 28.05.2025

Ask for restart gui after running install script
Fixed double terminal on update

## 4.4.3 - 28.05.2025

Added script to restart running mas nodes and reload launch files
Terminate all child processes when shutting down the screens started by mas
Reduced update requests from github
Show more info if check for updates failed
Force update state after kill_screens
Improved resolve arguments in xml launch files
Added user parameter to install_mas_debs script
Show kill on stop icon for running executables

## 4.4.2 - 27.05.2025

Improved statistics visualization in topic echo panel
Fixed reducing the size of the arrays for displaying the message in the echo tab
Fixed calculation of the ros message size
Fixed start mas commands in a screen

## 4.4.1 - 26.05.2025

Fixed start mas nodes in a screen

## 4.4.0 - 23.05.2025

Added an indicator of warnings when load launch file
Added source setup.bash on force refresh package list
Extended description of not local nodes
Added detection of local processes based on the node parameter for the node name
Changed screen configuration, added "shell -$SHEL" to source ros setup.bash defined in .bashrc
Report warnings from ros2 daemon
Fixed close on double Escape in external editor
Fixed the flickering of the terminal when no screen is available

## 4.3.9 - 20.05.2025

Added history for all new releases if an update was found
Added copy button to topic echo panel
Fixed array collapsing in echo panel

## 4.3.8 - 19.05.2025

Added autostart option to daemon
Fixed adding included configuration files for observe
Show warning if an warning occurs when loading the launch file
Updated mui to v7 and mui-x to v8
Fixed selection of groups and nodes in the node list

## 4.3.7 - 14.05.2025

Fixed load composable nodes
Added functionality to go back or forward between seen files

## 4.3.6 - 08.05.2025

Skip timer on start nodes if shift was pressed
Fixed change font size with Ctrl+{+,-,0}
Added an indicator if sigkill timeout is defined
Show parameter of different files in one dictionary
Fixed load launch files in ros galactic

## 4.3.5 - 06.05.2025

Fixed load with default parameters
Fixed remove timeouted daemons

## 4.3.4 - 06.05.2025

Fixed exception on unknown hostname
Removed set RMW_IMPLEMENTATION from gui
Do not use rmw_fastrtps_cpp to avoid ROS check for RMW implementation
Fixed start publisher from gui with ros humble

## 4.3.3 - 06.05.2025

Try to fix run discovery with different DDS
Fixed install script for humble
Show launch arguments only of the top launch file while load

## 4.3.2 - 05.05.2025

Dirty fix to start mas discovery with different RMW implementation
Fixed load parameter of composable nodes

## 4.3.1 - 05.05.2025

Prefer capability group parameter opposite of environment parameter
Fixed remove outdated provider

## 4.3.0 - 02.05.2025

Fixed stop system nodes on forced restart
Added parameter to prepend RMW_IMPLEMENTATION while start mas discovery
Use local addresses if no discovery node available, but a screen for a node was found
Remove outdated discovered daemons
Added icon as indicator for delayed start
Added the possibility to search for a process of a node to stop
On click to show screens for a host inform user if no screens available
Added host details to panel if one is selected
Fixed save configuration
Fixed resolve launch arguments

## 4.2.20 - 30.04.2025

Added MAS_KILL_ON_STOP environment variable
Added timer for starting nodes with timer action
Fixed read capability group parameter of composable nodes
Fixed scroll in update terminal
Added option install selected version to install script
Updated hostname detection for providers

## 4.2.19 - 29.04.2025

Changed: showRemoteNodes button removed; unconnected providers with remote nodes are now displayed
Introduced MAS_CAPABILITY_GROUP environment variable
Added proposal for MAS_CAPABILITY_GROUP in editor
Fixed: change launch arguments using wheel in a dialog with a lot of arguments
Fixed: close on double ESC or onExit without saving editor changes
Fixed: highlighting of the push-ros-namespace
Fixed: detect changed files; return real paths for launch files
Fixed: load launch files with deep include tree
Use local monaco editor instead to download it

## 4.2.18 - 25.04.2025

Changed parameter of less command to display log file in terminal
Improved line number highlighting in terminal
Fixed: change log command in settings
Fixed: launch nodes with args if it contains find-pkg-share
Fixed: install latest version even if the prerelease channel is selected

## 4.2.17 - 23.04.2025

Propagate lifecycle status to group view
Use QoS of available topics on start a new publisher
Fixed reloading of python launch files that use or modify environment variables

## 4.2.16 - 11.04.2025

Added context menu to parameter items
Added colorization for line numbers in terminal tab

## 4.2.15 - 10.04.2025

Added middle click on node to open screen
Added parameter change detection on reload file
Focus load button in launch dialog by default
Fixed update of available screens
Fixed call service, it was broken after added action handling

## 4.2.14 - 03.04.2025

Fixed assign capability group to all affected nodes
Fixed restart nodes dialog, now all changed nodes should be added to the question

## 4.2.13 - 02.04.2025

Added support for action feedback subscription and send_goal call
Added handle of proprietary service call for '%s/logger_list' to get list of all available logger names
Added dynamic open and close brackets for xml launch files
Changed tab names (added option to remove namespaces)
Fixed start nodes with complex executables, like 'ruby $(which gz) sim'
Fixed launch configuration with OpaqueFunction
Fixed namespaces of services

## 4.2.12 - 28.03.2025

Added support for set_env and unset_env in launch file
Added view of changes when a new update is available
Fixed expand some type of arrays in echo dialog
Fixed links to included files were not updated when file were changed
Fixed “don't save” was not noted
Fixed editor context menu
Fixed open parameter if host is selected
Fixed version compare in update tab
Fixed version compare in install script
Improved python highlighter
Improved highlighter for ROS2 XML launch files
Improved highlighter for ROS1 XML launch files
Improved ROS1 suggestions in XML launch files
Improved ROS2 suggestions in XML launch files

## 4.2.11 - 21.03.2025

Fixed no visible service names

## 4.2.10 - 21.03.2025

Added check during update whether mas packages are in the workspace
Changed group behavior for topics, services and parameters
No downgrade to prerelease
Fixed: button to open parent file
Fixed: set sync parameter when starting from MAS-GUI, see issue #5
Fixed: open log in a red screen if screen not available

## 4.2.9 - 14.03.2025

Workaround for launch-prefix in jazzy
Fixed open humburger menus

## 4.2.8 - 14.03.2025

Updated readme
Added workflows to create debian packages for jazzy, humble, noetic and gui
Fixed docker build with new version using debian packages

## 4.2.7 - 06.03.2025

Improved ctrl+click to open included files
Use own method to get included files in XML format
Added highlighting for ros2 xml launch file
Added xml proposals for ros2
Force reload current path if package list was refreshed
Changed default state of visible node details

## 4.2.6 - 01.03.2025

Prepend RMW_IMPLEMENTATION=rmw_fastrtps_cpp for discovery node
Replaced get_participants service by latched participants topic for communication between daemon and discovery

## 4.2.5 - 28.02.2025

Added update check for latest github version if we don't use appImage
Added update of the debian packages via github
Added script to install debian packages from github
Added mas-gui arguments to update debian packages
Fixed show local nodes with cyclon dds
Fixed split string arrays in parameter and publisher dialogs by a comma, but not if the comma is inside '"'
Fixed launch if used find-pkg-share
Added RMW_IMPLEMENTATION=rmw_fastrtps_cpp in mas-discovery code

## 4.2.4 - 25.02.2025

Changed default ttyd port
Fixed ttyd port determination if not default port is used
Added script to create debian packages for all mas packages

## 4.2.3 - 10.02.2025

Extended hint for TTYD Daemon if ttyd is not available
Fixed unload not existing files
Fixed start if ttyd not available
Fixed daemon min version

## 4.2.2 - 05.02.2025

Added: show incompatible QoS warning at group level
Added: show warning if logger is not supported
Changed calculation of the abbreviation of the tab name
Fixed qos incompatibility check for jazzy
Fixed call service with useNow parameter

## 4.2.1 - 03.02.2025

Added SPAM group and capability_group for ros2 nodes
Fixed select current file in explorer of the file editor
Do not save empty parameters in the history of the start dialog
Fixed editor height when a hint is displayed
Fixed start subscriber without qos
Fixed discovery name if ROS_IP is set
Fixed file selection in editor

## 4.2.0 - 30.01.2025

Added parameter to set the length of the arrays for topic echo
Added error report for list parameters
Check parameter after value was set
Fixed sort items in package explorer
Fixed launch ros2 nodes with launch prefix
Fixed update boolean parameter state in the gui

## 4.1.3 - 28.01.2025

Fixed search in topics panel
Convert numbers to valid values before set parameter
Start subscriber with qos parameters
Added warning about wrong websockets version (in daemon)

## 4.1.2 - 24.01.2025

Fixed: show topics with different message type on same topic

## 4.1.1 - 24.01.2025

Improved publisher panel
Updated call service panel
Changed: add new tabs to the end
Fixed auto-reload after save
Fixed grouping of parameters
Fixed array parameter and edit in the parameter panel
Fixed: use also subscriber to create an echo dialog
Fixed search in create publisher und call service panel

## 4.1.0 - 23.01.2025

Added 'now' and stop button to publish panel
Use clipboard text in parameters only until new line
Added descriptor to parameter
Propagate errors in parameter interface to the GUI
Show 'install' warning in editor only if realpath is in install
Added dialog to select ros domain id on run external apps
Added simple logger support for ros2 nodes
Fixed quick start provider with different ros domain id

## 4.0.0 - 21.01.2025

Changed get_node_list interface
Added get_services and get_topics to websocket interface
Added the option to update to prerelease
Skip empty fields during communication with websocket
Added checks for undefined fields
Added context menu to searchBar, topics and services
Improves the update behavior of the service and topic panels
Added new message ros.launch.get_message_types
Depending on the version difference, set different colors for the notification about new daemon version
Changed shutdown of daemon and subscriber node
Increased maximum size of a message sent via a web socket
Fixed kill node if None was given as signal
Fixed kill all screens on shutdown

## 3.0.13 - 16.01.2025

Fixed open external terminal with different terminal

## 3.0.12 - 16.01.2025

Added a warning for the parameter list if there are many ROS nodes.
No automatic update of the parameter list when opening
Increased timeout to get parameter list
Added QoS visualization to each topic
Added package proposals to launch file editor

## 3.0.11 - 16.01.2025

Topic panel revised
fixed: ros1 interface to mas gui

## 3.0.10 - 15.01.2025

Changed json visualization to react18-json-view
Fixed topic visualization when one topic is part of another
Fixed starting the external terminal with ROS_DOMAIN_ID of the provider

## 3.0.9 - 14.01.2025

Changed: do not use 'RMW_IMPLEMENTATION=rmw_fastrtps_cpp' for mas-discovery

## 3.0.8 - 14.01.2025

Added visualization for read-only files and files in the installation folder
Added forced update of ros nodes
Changed the process for updating the ros status; is performed in a separate thread
Fixed deselection of nodes after starting/stopping
Fixed unrecognized file saves
Fixed close dialog when exiting the application
Fixed: restore external window before focus
Fixed: closes app although an item has been selected

## 3.0.7 - 13.01.2025

Ignore last changes

## 3.0.6 - 13.01.2025

Hot fix for render error

## 3.0.5 - 13.01.2025

Fixed: do not deselect node after start/stop
Fixed: fixed nodes cleanup if screen and launch info are gone

## 3.0.4 - 12.01.2025

Updated minimum daemon version
Fixed the problem where the automatic updates were stopped

## 3.0.3 - 10.01.2025

Reverted some type changes to fix the closing behavior of the app

## 3.0.2 - 10.01.2025

Added stop for execute process and visualization for screen processes
Bump version of some depended libraries

## 3.0.1 - 09.01.2025

Added dependency python3-netifaces for mas_pylib
Updated docker files
Fixed: show screens of not running nodes e.g. ExecuteProcess, see issue #4
Fixed: daemon for galactic

## 3.0.0 - 08.01.2025

Changed: app icon and removed js build options
Changed: translated JavaScript to TypeScript
Changed: parameter panel
Changed: topic info structure
Added: show incompatible qos information in topics panel
Added: kill all parents, to handle the case if respawn script is used
Added: visualization and control for lifecycle ros2 nodes
Added: show the content of the parameter file in ros2 configuration details
Added: file selection dialog if a node is defined in multiple launch files
Added: warning if executable for a loaded node was not found
Added: parsing for included files for loaded ros2 python launch files
Added: search for child processes of the screen to kill the correct process
Added: signal handling to ros2 nodes
Updated: visualization of composable node and nodes with same GUID
Updated: the determination of the composable node for ROS2
Updated: readme and depended licenses
Fixed: call ros2 service
Fixed: error visualization if save file failed
Fixed: wheel scroll in parameter selection dialog
Fixed: reduced forced updates after ros service calls in ros2
Fixed: expand/collapse node groups only on icon or double click
Fixed: do not switch to node details panel on node updates
Fixed: start daemon nodes with default configuration
Bump version of systeminformation dependency

## 2.7.0 - 09.12.2024

Added: remember network id in connect dialog
Added: environment VITE\_ variables to join at start
Added: docker configuration files
Added: option to adjust local time to the robot
Added: auto-connect on start if daemon is running
Changed: open behavior of the connect dialog
Removed: sass dependency
Fixed: warning "findDOMNode is deprecated"
Fixed: X-Tree deprecation warning
Fixed: multiple runs for update and domain id check
Fixed: onClose warning
Fixed: import error in jazzy
Fixed: "invalid escape sequence" for python 3.12
Fixed: undefined ttyd port
Fixed: parameter handling for rolling
Fixed: open screens of a provider

## 2.6.10 - 07.11.2024

Changed description for setup ssh config in password dialog
Fixed: reporting changed paths for symlinks
Fixed: crash on open self included files
Fixed: save changes and not lost editor focus
Fixed: open screens if exactly two screens are available for a node
Fixed: load included files without arguments
Fixed: error while run remote node
Fixed: build error

## 2.6.9 - 17.10.2024

Added search bar to topic echo panel
Fixed: do not force start nodelet manager if it is already running and not selected to restart

## 2.6.8 - 14.10.2024

fixed: computer name contains dash which is not allowed in node names, issue #3

## 2.6.7 - 11.10.2024

Added script to bump version of the gui and daemon
fkie_mas_daemon: fixed detection of nodelet manager for nodelets

## 2.6.6 - 10.10.2024

Fixed: load start parameter of older version
Fixed: wait until all kill_on_stop fired before start nodes to ensure the nodelet manager start first.

## 2.6.5 - 10.10.2024

Changed connect dialog, replaced checkbox by button to save parameters
Fixed: restart if kill_on_stop is set

## 2.6.4 - 09.10.2024

Improved auto update
Small style and naming changes

## 2.6.3 - 09.10.2024

Fixed: host color for package explorer

## 2.6.2 - 09.10.2024

Start nodelet manager before nodelets also if not selected
Added handling for nm/kill_on_stop parameter
Force reload file and drop local changes
Catch errors while read ssh configuration
Fixed: selection of root item in explorer of the editor
Fixed: display of multiple screens in details panel
Fixed: font size of the node names with namespaces

## 2.6.1 - 08.10.2024

Load configuration files into the editor only on demand, show loading indicators
Expand all items from root to the selected item in explorer of the editor
Fixed: scrollbar in package explorer of the editor
Fixed: read old start configurations

## 2.6.0 - 07.10.2024

Use ssh keys instead of store credentials in keyring
Added copy button in connect dialog
Added further connect configuration parameter
On load launch file dialog: update the last open path each time the path is changed
Open the parent file and go to the location where the file is included, differentiate between multiple includes of the same file
Show all occurrences of included files in package explorer
All notifications can now be closed
Close launch file editor on double ESC
Changed settings dialog to settings and about tab, moved the icons to bottom right
Fixed: exception in package explorer with equal subdirectory names
Fixed: parse NaN values in topic messages (use JSON5)

## 2.5.11 - 27.09.2024

Added lint to configuration
Changed handling of collapse/expand in echo panel
Fixed: do not scroll control panel in echo tab

## 2.5.10 - 18.09.2024

Handling of capability groups revised
Added launch parameter to the node details view
Fixed: system node determination in ROS2

## 2.5.9 - 17.09.2024

Added parameter to move the group parameter in the namespace tree
Changed sort order for capability groups
Fixed: determination of group parameters for nodes if group parameter are defined globally

## 2.5.8 - 12.09.2024

Fixed rendering error caused by last change

## 2.5.7 - 12.09.2024

Fixed restart nodes on changed binary notification

## 2.5.6 - 12.09.2024

Do not display notifications about changed binary files in external windows

## 2.5.5 - 10.09.2024

Fixed: grouping by capability group, use group parameter in the namespace of the node
Fixed: node template for XML launch files
Fixed: parameter panel for ROS2
Fixed: open terminal for update

## 2.5.4 - 10.09.2024

Changed position of the provider terminal button

## 2.5.3 - 09.09.2024

Fixed: shortcuts in terminal

## 2.5.2 - 05.09.2024

Fix: eliminate -- inside XML comments

## 2.5.1 - 04.09.2024

Added host colors to editor, terminal, echo, publisher and service caller panels

## 2.5.0 - 04.09.2024

Service panel revised
Added optional ROS_MASTER_URI prefix while starting system nodes
Use ROS_DOMAIN_ID environment variable for network id while start ros1 system nodes
Added ros master uri to connect dialog
Added expand parameter groups on search
Replaced refresh buttons in parameter and topic panel
Fixed: detection of discovery state in ros2
Fixed: websocket ports calculation depending on network id and ros master uri
Fixed: hot reloading after change .jsx files
Fixed: undo of comment/uncomment text with "--" in xml files

## 2.4.5 - 02.09.2024

Optimized settings dialog

## 2.4.4 - 28.08.2024

NodeDetailsPanel cleaned up
Hide some parameter in web version
Terminal revised: new shortcuts, switchable search bar
_ Ctr+{+, - , 0}: change font size
_ Ctr+f: enable search bar
\_ Escape in search bar: close search bar

---

\_ Ctrl+Shift+C: copy selected text to clipboard \* Ctrl+D: close terminal
Version of the dependencies pumped up
Fixed: popout capability in browser
Fixed: warning while open screen

## 2.4.3 - 28.08.2024

Added selection dialog on actions with multiple nodes
Parameter tab revised
Fixed: progress bar in nodes tab
Fixed: Uncaught TypeError: styled_default is not a function

## 2.4.2 - 27.08.2024

Fixed: do not open external window on middle mouse click
Fixed: open terminal as tab or as external window

## 2.4.1 - 27.08.2024

Expand node groups on filter nodes
Expand topic groups on filter topics
Changed behaviour to show/hide extended topic info in topics panel
Prevent open as tab and external window at same time
Fixed: start of dynamic reconfiguration dialog
Fixed: open node launch configuration in external window

## 2.4.0 - 26.08.2024

Added: close tabs with middle mouse
Added: ctrl+shift+c to copy text in the terminal window
Added: options to open terminals (screen, log) in external window by default
Added: options to open subscriber in external window by default
Added: tooltips for log levels in logger panel
Added: configurations for open tab locations
Select nodes tab on close tab if it is in the same set

## 2.3.2 - 21.08.2024

Added option to open editor in external window by default
Reduced control buttons using key modifiers
Run refresh nodes callback also if not connected to provider
Prepend always "RMW_IMPLEMENTATION=rmw_fastrtps_cpp" while start ros2 discovery node
Fixed: detection of running discovery node in ros2

## 2.3.1 - 26.07.2024

Add dialog to save changed file on close external editor
Added shift as button modification to open editor in a new window
Fixed: do not reload own saved files

## 2.3.0 - 25.07.2024

Added: open editor in external window
Select nodes tab if it is in the same set as the closed editor
Fixed: focus problem if a screen with rosbag play is open
Fixed: selection in draggable dialogs

## 2.2.0 - 24.07.2024

Added dynamic reconfigure for ROS1 nodes

## 2.1.9 - 23.07.2024

Automatically switch to LOG if the screen fails
Updated screen and log icons for tabs
Changed calculation of the abbreviation of the tab name
Disable Ctrl+C for log tab to be able to abort waiting log
Added option Ctrl+Shift+I to format XML files
Replace "--" in xml comments
Fixed: open screen on double click for ros2 nodes
Fixed: shortcuts for toggle comment and open command palette in editor

## 2.1.8 - 19.07.2024

Handle double click on a node:

```text
    - running: open screen
        + shift: open screen in external terminal
        + ctrl: stop the node

    - not running: open log
        + shift: open log in external terminal
        + ctrl: start the node
```

Updated readme

## 2.1.7 - 19.07.2024

Changed load button to primary color
Fixed navigation with shift+{home, end} in autocomplete inputs
Fixed issue with not imported class in package explorer

## 2.1.6 - 19.07.2024

fixed broken dialogs

## 2.1.5 - 19.07.2024

Close reload launch file alert if file was reloaded
Close "file changed" alert if the node was started manually
Added autoFocus to searchBar
Changed screen icon
Focus Terminal and Log on open

## 2.1.4 - 18.07.2024

Changed screen and log icons
Scroll to the end on log open

## 2.1.3 - 18.07.2024

Changed position of node control buttons to left side
Changed search bars to case insensitive
Changed position of external apps button
Removed table header for publisher and subscriber in node details panel
Fixed: warning in package manager
Fixed: security alerts of dependencies
Fixed: start of daemon with different daemon id in ros2

## 2.1.2 - 17.07.2024

Autohide menu bar
Moved copy button to menu in package explorer
Print error message if package was not found on shift+double click
Fixed: application icon for appImage
Fixed: get package list on connect

## 2.1.1 - 17.07.2024

Fixed: recursive search if some file models are not found
Fixed: error handling if some websocket methods are not registered
Fixed: host line height
Fixed: update parameter panel after first start

## 2.1.0 - 16.07.2024

Switched from webpack to electron-vite builder
Use abbreviations for closable tabs
Fixed: start mas discovery in different networks

## 2.0.2 - 15.07.2024

Added icons to overflow menu for topics and services in node details panel
Added info to service details
Added title to publisher, echo and service call panel
Changed show subscribers first in node details panel
Changed position of the control buttons in package explorer
Changed: use abbreviations for closable tabs
Improved host visualization
Fixed: copy message in publish dialog
Fixed: show start button on disconnected providers

## 2.0.1 - 08.07.2024

Fixed: call service in ros1 and ros2
Fixed: set logger level in ros1

## 2.0.0 - 05.07.2024

Replaced crossbar by websocket
Reduced count of rerenders while update ROS state

## 1.4.4 - 06.05.2024

Show logging panel on click on snackbar message
Moved 'show details' button to description header in Log panel

Fixed: problems with load shared libraries while start in some environments
Fixed: start nodes with respawn argument in ros2

## 1.4.3 - 30.04.2024

Added left border to layout
Added: change detection for ros2

Fixed: visibility handling of bottom border on closing of last tab
Fixed: binary change detection if binary is a link

## 1.4.1 - 25.04.2024

Show delay to connected hosts
Added screen name to node details info
Added log paths to node details info
Added selected nodes count to node details info

Fixed: unique keys warnings
Fixed: recursive search in text editor
Fixed: crash after select node by click on launch file

## 1.4.0 - 24.04.2024

Added configuration parameter to show floating buttons, default false
Copy full file path on double click on the included file in editor explorer
Changed node id generation
Improved performance in topic view, node details panel and log/screen terminals
Improves the starting behavior, send ros.daemon.ready at an interval
Updated dependencies

Fixed: visualization error on not implemented get loggers in ros2
Fixed: shows nodelets/manager not only after a launch file was loaded
Fixed: get diagnostics in ros2
Fixed: nodes are not deselected after start or stop them in ros2
Fixed: remember view state (JSON tree) of received topic in topic echo

## 1.3.8 - 10.04.2024

Improved stop/kill nodes for ROS2
Updated dependencies, replaced deprecated xterm... by @xterm/...

Fixed not close the app after host shutdown
Fixed ros2 start/join with ROS DOMAIN ID different then zero

## 1.3.7 - 04.04.2024

Improved style of the message/service input dialog
Show complete launch path in the node details panel
Added: copy topic type on double click in topic panel

Fixed: parse/visualization of ros2 messages
Fixed: service call when exactly 1 non-default parameter value is given
Fixed: service call with boolean param
Fixed: a lot of eslint warnings

## 1.3.6 - 22.03.2024

Update daemon version on join if already connected
Changed extensions for launch file detection

Fixed: freeze on close while connecting

## 1.3.5 - 21.03.2024

Added button to show all nodes visible to each host
Added location to node info
Improved version detection of the daemon

Fixed: size of the clear button in the search bar
Fixed: local providers are displayed twice after the start
Fixed: visualization of the error message in snack bar

## 1.3.4 - 18.03.2024

Fix selection order in HostTreeView when using ctrl

## 1.3.3 - 15.03.2024

Added "!" as "not" to search bar
Added menu to change parameter type in parameter panel
Added link symbol to help menu
Improved service call for ros1
Check only once after start for new version
Do not ask for quit app if no providers available
Show no long info if service input is empty

Fixed: set type while set/change parameter in ros1
Fixed: log level view for c++ nodes
Fixed: history update in launch dialog

## 1.3.2 - 13.03.2024

Fixed: values in the parameter dialog of the launch file cannot be changed
Fixed: waning about invalid URL

## 1.3.1 - 13.03.2024

Reduced rate of diagnostic messages
Revert debounce on built-in terminal display
Fixed open log in external terminal
Fixed rate of latched messages

## 1.3.0 - 12.03.2024

Renamed tabs: Hosts -> Nodes, Providers -> Hosts
Revised start procedure and the start dialog
Added shortcuts Ctrl+{+,-} to change global font size

Fixed echo for topics with arrays in ros2

## 1.2.1 - 07.03.2024

Added save all files on close editor tabs or quit gui
Limit built-in terminal text update to 10hz
Modified processing of uint8[] message datatypes to send only the first 10 bytes. Changed default window size for topic statistics.

## 1.2.0 - 01.03.2024

Added panel to change log level
Show info if daemon version is lower then gui's version
Prevent waiting for the timeout if daemon is not available
Fix transport of uint8[] datatypes in echo node

## 1.1.1 - 28.02.2024

Added tree view to editor
Added host color to editor
Improved visualization for recursive search results in editor
Show update info if new version of the gui is available.
Improved launch parameter dialog.

Fixed: delete provider
Fixed: do not show shutdown dialog on install update

## 1.1.0 - 21.02.2024

Added extend search for multiple keywords / OR / AND in nodes, topics, params and services
Added visualization for warnings in provider panel
Added settings to change font size globally and for terminal

Changed host color assignment to map hash instead of using remainder
Improved time difference calculation
Hide bottom panel on close of last terminal
Fixed: remove discovered provider on disconnect from discoverer
Fixed: disabled unregister for ROS2 nodes
Fixed: open terminal for sync time
Fixed: find service definition in ros2

## 1.0.0 - 13.02.2024

Add first version of MAS GUI
