import { SettingsDefinitions } from "@/lib/app-settings/renderer";
import URI from "@/renderer/models/uris";
import CliArgs from "../assets/cliArgs.json";

export const MIN_VERSION_DAEMON = "5.13.0";
export const LOG_LEVEL_LIST = ["DEBUG", "INFO", "SUCCESS", "WARN", "ERROR"];
export const BUTTON_LOCATIONS = { LEFT: "LEFT", RIGHT: "RIGHT" };
export const LAUNCH_FILE_EXTENSIONS = [".launch", "launch.xml", "launch.py", "launch.yaml", "launch.yml"];

export const getDefaultPortFromRos: (
  connectionType: string,
  rosVersion: string,
  ros1MasterUri: string,
  domainId: number
) => number = (connectionType, rosVersion, ros1MasterUri, domainId) => {
  if (connectionType === "crossbar-wamp") {
    return rosVersion === "2" ? 11811 + domainId : 11911 + domainId;
  }
  let uriShift = 0;
  if (rosVersion === "1" && ros1MasterUri && ros1MasterUri !== "default") {
    uriShift = (Number.parseInt(ros1MasterUri.split(":").slice(-1)[0], 10) - 11311) * 101;
  }
  return rosVersion === "2" ? 35430 + domainId : 35685 + uriShift + domainId;
};

export const SETTINGS_DEF: SettingsDefinitions = {
  activeTheme: {
    label: "Active theme",
    type: "string",
    default: "", // "" = automatic (prefers-color-scheme)
    description: "",
    group: "Appearance",
  },
  themeFolder: {
    label: "Theme folder",
    type: "string",
    freeSolo: true,
    default: "~/.local/share/themes/mas",
    description: "Folder that is scanned for COSMIC theme files (.ron).",
    group: "Appearance",
  },
  windowFrameless: {
    label: "Frameless window",
    type: "boolean",
    default: true,
    description: "Frameless window with custom title bar. Requires restart.",
    group: "Appearance",
  },
  colorizeHosts: {
    label: "Colorize hosts",
    default: true,
    type: "boolean",
    description: "Each host is assigned a color. Everything related to this host is marked with this color.",
    group: "Appearance",
  },
  showButtonsForKeyModifiers: {
    label: "Show buttons for key modifiers",
    default: false,
    type: "boolean",
    description: "Display buttons for additional functions that are otherwise accessible via key modifiers",
    group: "Appearance",
  },
  buttonLocation: {
    label: "Location of the control buttons",
    type: "string",
    default: BUTTON_LOCATIONS.RIGHT,
    options: [BUTTON_LOCATIONS.RIGHT, BUTTON_LOCATIONS.LEFT],
    description: "",
    group: "Appearance",
  },
  checkForUpdates: { label: "Check for updates on start", default: true, type: "boolean", description: "" },
  fontSizeTerminal: {
    label: "Font size in terminal",
    type: "number",
    default: 14,
    min: 2,
    description: "Only affects the terminal tab.",
    group: "Appearance",
  },
  fontSize: {
    label: "Font size",
    type: "number",
    default: 14,
    min: 2,
    description: "Global font size except terminal.",
    group: "Appearance",
  },
  resetLayout: {
    label: "Reset layout",
    type: "button",
    default: false,
    description: "Restores default layout.",
    group: "Appearance",
  },
  rosVersion: {
    label: "Default ROS version",
    default: CliArgs["ros-version"].default || "2",
    type: "string",
    options: ["1", "2"],
    readOnly: false,
    description:
      "Standard ROS version used to start remote daemon and discovery nodes. Only if automatic detection has failed.",
  },
  debugByUri: {
    label: "Interface URIs",
    type: "string[]",
    default: [URI.ROS_PROVIDER_GET_LIST, URI.ROS_DAEMON_READY, URI.ROS_DISCOVERY_READY],
    options: Object.values(URI).sort(),
    description: "URIs output as debug messages.",
    group: "Logging",
  },
  logPrintToConsole: { label: "Print to console", default: true, type: "boolean", description: "", group: "Logging" },
  openScreenByDefault: {
    label: "Open screen by default",
    default: false,
    type: "boolean",
    description:
      "Double-click behavior on running nodes. If true, double-clicking on a running node opens a screen terminal. Otherwise, the log file is opened. You can reverse the behavior by pressing the Shift key.",
    group: "Logging",
  },
  capabilityGroupParameter: {
    label: "Capability Group parameter",
    freeSolo: true,
    type: "string",
    default: "capability_group",
    description:
      "ROS1 parameter for node grouping. If the ROS node does not have this parameter it use a global one or group according to the namespace.",
    validate: (v) => ((v as string).startsWith("/") ? (v as string).substring(1) : v),
  },
  launchHistoryLength: {
    label: "Launch History Length",
    type: "number",
    default: 5,
    min: 0,
    max: 15,
    description: "Recently loaded files count.",
  },
  logCommand: {
    label: "Log command prefix",
    description: "Terminal command to display the log file. The file name is appended. (+F: waiting for more data)",
    type: "string",
    freeSolo: true,
    default: "while [ ! -f {LOG_FILE} ]; do sleep 1.0; done; /usr/bin/less -fLQR +G +F {LOG_FILE}",
    options: [
      "/usr/bin/less -fLQR +G",
      "/usr/bin/less -fLQR +G +F",
      "while [ ! -f {LOG_FILE} ]; do sleep 1.0; done; /usr/bin/less -fLQR +G +F {LOG_FILE}",
    ],
    group: "Logging",
  },
  timeDiffThreshold: { label: "Time Diff Threshold [ms]", type: "numberX", default: 500, min: 0 },
  namespaceSystemNodes: { label: "Namespace for system nodes", type: "none", default: "/{SYSTEM}" },
  tooltipEnterDelay: {
    label: "Tooltip enter delay (ms)",
    type: "number",
    default: 500,
    min: 100,
    step: 100,
    group: "Appearance",
  },
  actionOnChangeLaunch: {
    label: "Action on launch file change",
    type: "string",
    default: "ASK",
    options: ["ASK", "DISMISS", "RELOAD"],
    description: "",
  },
  dedicatedTabsFor: {
    label: "Use a dedicated tab for each domain or host",
    type: "string",
    default: "DOMAINS",
    options: ["DOMAINS", "HOSTS"],
    description: "",
  },
  openAsPopout: {
    label: "Open external tabs as popout",
    default: false,
    type: window.commandExecutor ? "undefined" : "boolean",
    description: "",
    group: "Window behavior",
  },
  avoidGroupWithOneItem: { label: "Avoid groups with one item", default: true, type: "boolean", description: "" },
  tabFullName: { label: "Show tab names with namespace", default: true, type: "boolean", description: "" },
  showLaunchFileIndicatorForNodes: {
    label: "Show launchfile indicator",
    default: true,
    type: "boolean",
    description: "",
  },
  delayROSUpdateAfterAction: {
    label: "Delay ROS state update",
    type: "number",
    default: 2,
    min: 0,
    max: 30,
    description: "Delay in seconds after an action (e.g. start/stop nodes) before updating ROS state.",
  },
  spamNodes: {
    label: "Spam Nodes",
    freeSolo: true,
    type: "string",
    default: ".*_impl_,/*_ros2cli",
    options: [
      ".*_impl_,/*_ros2cli",
      ".*_impl_,/*_ros2cli,/mas/*,/_mas_*,ttyd*",
      ".*_impl_,/*_ros2cli,/mas/*,/_mas_*,ttyd*,zenoh-daemon",
    ],
    description: "Nodes placed in {SPAM} group.",
    isValid: (value) => {
      try {
        const splits: string[] = ((value as string) || "").split(",");
        for (const item of splits) {
          try {
            new RegExp(`/(${item})/`);
          } catch (error) {
            console.log(`error while test: ${JSON.stringify(error)}`);
            return false;
          }
        }
        return true;
      } catch {
        return false;
      }
    },
    validate: (v) =>
      ((v as string) || "")
        .split(",")
        .filter((i) => {
          try {
            new RegExp(`/(${i})/`);
            return true;
          } catch {
            return false;
          }
        })
        .join(","),
  },
  ignoreProcessesOnShutdown: {
    label: "Ignore processes on shutdown",
    freeSolo: true,
    type: "string",
    default: "colcon, cmake, CMakeFiles",
    options: ["colcon, cmake, CMakeFiles"],
    description:
      "When closing the GUI, the ROS nodes can also be terminated. Here you can specify which processes containing 'ros2' should not be terminated.",
    isValid: (value) => {
      try {
        const splits: string[] = ((value as string) || "").split(",");
        for (const item of splits) {
          try {
            new RegExp(`/(${item})/`);
          } catch (error) {
            console.log(`error while test: ${JSON.stringify(error)}`);
            return false;
          }
        }
        return true;
      } catch {
        return false;
      }
    },
    validate: (v) =>
      ((v as string) || "")
        .split(",")
        .filter((i) => {
          try {
            new RegExp(`/(${i})/`);
            return true;
          } catch {
            return false;
          }
        })
        .join(","),
  },
  ntpServer: {
    label: "NTP Server",
    freeSolo: true,
    type: "string[]",
    default: ["ntp.ubuntu.com"],
    options: ["ntp.ubuntu.com"],
  },
  editorOpenLocation: {
    label: "Editor tab location",
    type: "string",
    default: "CENTER",
    options: ["BORDER_TOP", "CENTER", "BORDER_BOTTOM"],
    group: "Window behavior",
  },
  nodeLoggerOpenLocation: {
    label: "Log level tab location",
    type: "string",
    default: "BORDER_RIGHT",
    options: ["BORDER_RIGHT", "CENTER", "BORDER_BOTTOM"],
    group: "Window behavior",
  },
  nodeParamOpenLocation: {
    label: "Node parameter tab location",
    type: "string",
    default: "BORDER_RIGHT",
    options: ["BORDER_RIGHT", "CENTER", "BORDER_BOTTOM"],
    group: "Window behavior",
  },
  publisherOpenLocation: {
    label: "Publisher tab location",
    type: "string",
    default: "BORDER_RIGHT",
    options: ["BORDER_RIGHT", "BORDER_LEFT", "CENTER", "BORDER_BOTTOM"],
    group: "Window behavior",
  },
  subscriberOpenLocation: {
    label: "Subscriber tab location",
    type: "string",
    default: "BORDER_RIGHT",
    options: ["BORDER_RIGHT", "BORDER_LEFT", "CENTER", "BORDER_BOTTOM"],
    group: "Window behavior",
  },
  editorOpenExternal: {
    label: "Open editor externally",
    type: "boolean",
    default: false,
    group: "Window behavior",
  },
  logOpenExternal: {
    label: "Open logs externally",
    type: "boolean",
    default: false,
    group: "Window behavior",
  },
  screenOpenExternal: {
    label: "Open screen externally",
    type: "boolean",
    default: false,
    group: "Window behavior",
  },
  publisherOpenExternal: {
    label: "Open publisher externally",
    type: "boolean",
    default: false,
    group: "Window behavior",
  },
  subscriberOpenExternal: {
    label: "Open subscriber externally",
    type: "boolean",
    default: false,
    group: "Window behavior",
  },
  serviceOpenExternal: {
    label: "Open service externally",
    type: "boolean",
    default: false,
    group: "Window behavior",
  },
  showParameterType: {
    label: "Show parameter types",
    default: true,
    type: "boolean",
    description: "",
    group: "hidden",
  },
};
