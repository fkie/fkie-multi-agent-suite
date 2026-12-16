import { ILoggingActions } from "@app-logger/renderer";
import { ISettingsContext } from "@app-settings/renderer";
import { JSONObject } from "@app-settings/shared";
import { emitCustomEvent } from "react-custom-events";
import {
  CmdType,
  CmdTypes,
  envEntryToExportStr,
  envEntryToStr,
  TEnvEntry,
  TResult,
  TResultData,
  TResultProcess,
  TSystemInfo,
} from "@/types";
import { TResultParam } from "@/types/TResultParam";
import { DEFAULT_BUG_TEXT } from "../context/LoggingProvider";
import {
  ActionEvent,
  ActionGoalRequest,
  ActionIntrospectionEvent,
  Composable,
  DaemonVersion,
  DiagnosticArray,
  DiagnosticInfo,
  FileItem,
  LaunchCallService,
  LaunchContent,
  LaunchFile,
  LaunchIncludedFile,
  LaunchIncludedFilesRequest,
  LaunchLoadReply,
  LaunchLoadRequest,
  LaunchMessageStruct,
  LaunchNode,
  LaunchNodeInfo,
  LaunchNodeReply,
  LaunchPublishMessage,
  LifecycleState,
  LoggerConfig,
  PathEvent,
  PathItem,
  ProviderLaunchConfiguration,
  Result,
  RosNode,
  RosNodeStatus,
  RosPackage,
  RosParameter,
  RosParameterValue,
  RosService,
  RosTopic,
  RosTopicId,
  ScreensMapping,
  ServiceIntrospectionEvent,
  SubscriberEvent,
  SubscriberFilter,
  SubscriberNode,
  SystemWarningGroup,
  TLogPathItem,
  TReplyLogPathItems,
  URI,
} from "../models";
import { parseDiagnostics } from "../models/Diagnostics";
import { envFromSystemEnv } from "../models/ProviderLaunchConfiguration";
import { getDefaultPortFromRos } from "../settings/definitions";
import { delay, generateUniqueId } from "../utils";
import ConnectionState from "./ConnectionState";
import {
  EventProviderActionEvent,
  EventProviderActionIntrospection,
  EventProviderActivity,
  EventProviderDelay,
  EventProviderDiscovered,
  EventProviderLaunchList,
  EventProviderLaunchLoaded,
  EventProviderNodeStarted,
  EventProviderPathEvent,
  EventProviderRemoved,
  EventProviderRosNodes,
  EventProviderRosPackages,
  EventProviderRosServices,
  EventProviderRosTopics,
  EventProviderScreens,
  EventProviderState,
  EventProviderSubscriberEvent,
  EventProviderTimeDiff,
  EventProviderWarnings,
  emitNodeDiagnostic,
  emitSystemDiagnostics,
  TEventNodeComposable,
  TEventNodeLifecycle,
} from "./events";
import {
  EVENT_NODE_COMPOSABLE,
  EVENT_NODE_LIFECYCLE,
  EVENT_PROVIDER_ACTION_FEEDBACK_PREFIX,
  EVENT_PROVIDER_ACTION_INTROSPECTION_PREFIX,
  EVENT_PROVIDER_ACTION_RESULT_PREFIX,
  EVENT_PROVIDER_ACTIVITY,
  EVENT_PROVIDER_DELAY,
  EVENT_PROVIDER_DISCOVERED,
  EVENT_PROVIDER_LAUNCH_LIST,
  EVENT_PROVIDER_LAUNCH_LOADED,
  EVENT_PROVIDER_NODE_STARTED,
  EVENT_PROVIDER_PACKAGES,
  EVENT_PROVIDER_PATH_EVENT,
  EVENT_PROVIDER_REMOVED,
  EVENT_PROVIDER_ROS_NODES,
  EVENT_PROVIDER_ROS_SERVICES,
  EVENT_PROVIDER_ROS_TOPICS,
  EVENT_PROVIDER_SCREENS,
  EVENT_PROVIDER_STATE,
  EVENT_PROVIDER_SUBSCRIBER_EVENT_PREFIX,
  EVENT_PROVIDER_TIME_DIFF,
  EVENT_PROVIDER_WARNINGS,
} from "./eventTypes";
import ProviderConnection, { TProviderTimestamp, TResultClearPath, TResultStartNode } from "./ProviderConnection";
import RosProviderState from "./RosProviderState";
import { TCmdTerminal } from "./TCmdTerminal";
import WebsocketConnection from "./websocket/WebsocketConnection";

export function generateProviderId(host: string, port: number, rosVersion: string, domainId: number) {
  const providerPort = port !== 0 ? port : getDefaultPortFromRos(WebsocketConnection.type, rosVersion, "", domainId);
  return `${host}:${providerPort}`;
}

/** Returns true for null/undefined, empty arrays and empty objects */
function isEmptyMessage(msg: unknown): boolean {
  if (msg === null || msg === undefined) return true;
  if (Array.isArray(msg)) return msg.length === 0;
  if (typeof msg === "object") return Object.keys(msg).length === 0;
  return false;
}

type TProviderDaemonReady = {
  status: boolean;
  timestamp: number;
};

type TProviderDiscoveryReady = {
  status: boolean;
};

type TSettings = {
  paramNamespaceSystemNodes: string;
  paramCapabilityGroup: string;
  paramLogCommand: string;
  paramDelayROSUpdateAfterAction: number;
  changed: number;
};

export type TParamListResult = {
  params: RosParameter[];
  errors: string[];
};

export type TConCallback = {
  uri: string;
  callback: (msg: JSONObject) => void;
};

export interface IProvider {
  className: string;
  getCallbacks: () => TConCallback[];
  updateDaemonInit: () => void;
}

/**
 * Provider base class to connect with a MAS daemon
 */
export default class Provider implements IProvider {
  static defaultType: string = "websocket";

  className: string = "Provider";

  type: string = Provider.defaultType;

  IGNORED_NODES: string[] = [];

  /**
   * Unique Identifier
   */
  id: string;

  /** Name of the provider applied by the user. */
  userName: string = "";

  /** ROS version running on the host provided by this provider. */
  rosVersion: string;

  connection: ProviderConnection = new ProviderConnection();

  isLocalHost: boolean = false;

  /** Indicates if provider was created by user or discovered.
   * undefined: created by user
   * string[]: list of providers which discovered this provider
   * empty list: This provider was discovered, but should be removed as the parent provider is disconnected.
   */
  discoveredBy: string[] | undefined = undefined;

  /** State of the connection to remote provider. */
  connectionState: ConnectionState = ConnectionState.STATES.UNKNOWN;

  /** State provided from ROS provider */
  rosState: RosProviderState = new RosProviderState();

  daemonVersion: DaemonVersion = new DaemonVersion("", "");

  /**
   * True if the provider has access to a node manager's daemon
   */
  daemon: boolean = false;

  /**
   * True if the provider has access to a node manager's master discovery
   */
  discovery: boolean = false;

  /** ros states */
  launchFiles: LaunchContent[] = [];
  packages: RosPackage[] = [];
  rosRunningNodes: RosNode[] = []; // list with running nodes only
  rosNodes: RosNode[] = []; // Combined list of rosRunningNodes, screens and launchFiles
  rosServices: RosService[] = [];
  rosTopics: RosTopic[] = [];
  screens: ScreensMapping[] = [];
  diagnosticInfo: DiagnosticInfo = new DiagnosticInfo();
  systemDiagnosticInfo: DiagnosticInfo = new DiagnosticInfo();
  lifecycle: LifecycleState[] = [];
  composable: Composable[] = [];

  /** List of nodes with same GUID */
  sameIdDict: { [guid: string]: string[] } = {};

  /** Providers discovered by this provider.
   * For each provider in this list an event (EVENT_PROVIDER_DISCOVERED) will be emitted. */
  remoteProviders: Provider[] = [];

  systemInfo: TSystemInfo = {};

  systemEnv: JSONObject = {};

  /** All known hostnames for this provides, e.g. IPv4 IPv6 or names */
  hostnames: string[] = [];

  /** Time difference in milliseconds to local host. */
  timeDiff: number = 0;

  /** Time difference in seconds calculated if daemon.ready received. */
  currentDelay: number = 0;

  /** remote timestamp. */
  timestamp: number = 0;

  /** Warnings reported by the provider. */
  warnings: SystemWarningGroup[] = [];

  callAttempts: number = 10;

  delayCallAttempts: number = 1000;

  errorDetails: string = "";

  startConfiguration: ProviderLaunchConfiguration | null = null;

  triggeredByAutoConnect: boolean = false;

  additionInfo: string = "";

  // started echo topics to receive echo events
  private echoTopics: string[] = [];

  /** Keep tracks of running async request, to prevent multiple executions */
  private currentRequestList = new Set();
  private currentRequestRunningList = new Set();

  private activeActions: string[] = [];

  private activeIntrospections: string[] = [];
  /** Cache of executables per package (stores the promise to avoid duplicated requests) */
  private executablesCache = new Map<string, Promise<string[]>>();

  /** Timer to determine the delay to provider */
  private currentDelayTimer: NodeJS.Timeout | null = null;

  private settingsCache: TSettings = {
    paramNamespaceSystemNodes: "{SYSTEM}",
    paramCapabilityGroup: "",
    paramLogCommand: "",
    paramDelayROSUpdateAfterAction: 1,
    changed: -1,
  };

  /**
   * constructor that initializes a new instance of a provider object.
   *
   * @param settings - External settings
   * @param host - IP address or hostname of a remote server on remote host.
   * @param rosVersion - ROS version as string of {'1', '2'}
   * @param port - Port of a remote server on remote host. If zero, it depends on the ros version.
   * @param logger - External logger
   */
  constructor(
    private logCtxRef: React.RefObject<ILoggingActions>,
    private settingsCtxRef: React.RefObject<ISettingsContext>,
    host: string,
    rosVersion: string,
    port: number = 0,
    domainId: number = 0,
    useSSL: boolean = false
  ) {
    this.rosVersion = rosVersion;
    this.addHosts([host], true);
    if (this.type === WebsocketConnection.type) {
      this.connection = new WebsocketConnection(
        logCtxRef,
        host,
        rosVersion,
        port,
        domainId,
        useSSL,
        (reason, details) => this.onCloseConnection(reason, details),
        () => this.onOpenConnection(),
        () => {
          if (
            this.connectionState !== ConnectionState.STATES.CONNECTED &&
            this.connectionState !== ConnectionState.STATES.STARTING
          )
            this.setConnectionState(ConnectionState.STATES.CONNECTING, "");
        },
        (error: string) => {
          this.setConnectionState(ConnectionState.STATES.ERRORED, error);
        }
      );
    }
    this.id = generateProviderId(host, port, rosVersion, domainId);
  }

  protected log(): ILoggingActions {
    return this.logCtxRef.current;
  }

  private settings(): TSettings {
    if (this.settingsCache.changed !== this.settingsCtxRef.current.changed) {
      this.settingsCache = {
        paramNamespaceSystemNodes: this.settingsCtxRef.current.get("namespaceSystemNodes") as string,
        paramCapabilityGroup: this.settingsCtxRef.current.get("capabilityGroupParameter") as string,
        paramLogCommand: this.settingsCtxRef.current.get("logCommand") as string,
        paramDelayROSUpdateAfterAction: this.settingsCtxRef.current.get("delayROSUpdateAfterAction") as number,
        changed: this.settingsCtxRef.current.changed,
      };
    }
    return this.settingsCache;
  }

  public getCallbacks: () => TConCallback[] = () => {
    return [
      { uri: URI.ROS_PROVIDER_LIST, callback: this.providerUpdated },
      { uri: URI.ROS_DAEMON_READY, callback: this.callbackDaemonReady },
      { uri: URI.ROS_DISCOVERY_READY, callback: this.callbackDiscoveryReady },
      { uri: URI.ROS_LAUNCH_CHANGED, callback: this.handleLaunchChange },
      { uri: URI.ROS_NODES_CHANGED, callback: this.updateRosNodes },
      { uri: URI.ROS_SERVICES_CHANGED, callback: this.callbackServicesChanged },
      { uri: URI.ROS_TOPICS_CHANGED, callback: this.callbackTopicsChanged },
      { uri: URI.ROS_PATH_CHANGED, callback: this.callbackChangedFile },
      { uri: URI.ROS_SCREEN_LIST, callback: this.callbackScreensUpdate },
      { uri: URI.ROS_PROVIDER_WARNINGS, callback: this.callbackProviderWarnings },
      { uri: URI.ROS_PROVIDER_DIAGNOSTICS, callback: this.callbackDiagnosticsUpdate },
      { uri: URI.ROS_PROVIDER_SYSTEM_DIAGNOSTICS, callback: this.callbackSystemDiagnosticsUpdate },
      { uri: URI.ROS_NODES_LIFECYCLE, callback: this.callbackLifecycle },
      { uri: URI.ROS_NODES_COMPOSABLE, callback: this.callbackComposable },
    ];
  };

  public updateDaemonInit: () => void = async () => {
    this.getDaemonVersion()
      .then(async (dv) => {
        if (this.isAvailable()) {
          this.daemonVersion = dv;
          await this.updateProviderList();
          await this.updateSystemWarnings();
          await this.updateTimeDiff();
          await this.getProviderSystemInfo();
          await this.getProviderSystemEnv();
          // this.getPackageList();  <- this request is done by package explorer
          // this.updateScreens();  <. this request is performed while update nodes
          // this.launchGetList();
          await this.updateRosNodes({}, false);
          await this.updateLaunchContent();
          await this.updateScreens();
          await this.updateTimeDiff();
          await this.updateDiagnostics(null);
          await this.updateSystemDiagnostics(null);
          await this.getLifecycle();
          await this.getComposable();
          await this.updateRosServices();
          await this.updateRosTopics();
          return true;
        }
        return false;
      })
      .catch((error) => {
        this.setConnectionState(ConnectionState.STATES.ERRORED, `Daemon no reachable: ${error}`);
        return false;
      });
  };

  public url: () => string = () => {
    return this.connection.uri;
  };

  public name: () => string = () => {
    let name = this.userName;
    if (!name) {
      name = this.rosState.name ? this.rosState.name : this.connection.host;
    }
    if (this.connection.domainId) {
      let domainInfo = `${this.connection.domainId}`;
      if (this.connection.domainId === -1 && this.connection.port > 0) {
        domainInfo = `${domainInfo} -- ${this.connection.port}`;
      }
      name = `${name} [${domainInfo}]`;
    }
    return name;
  };

  public host: () => string = () => {
    return this.connection.host;
  };

  public setName: (name: string) => void = (name: string) => {
    this.userName = name;
  };

  public addHosts(newEntries: string[], clear: boolean = false): void {
    if (clear) this.hostnames = [];
    const resultMap = new Map<string, string>();
    // key = normalized value (for deduplication)
    // value = original casing (first occurrence wins)

    const normalize = (value: string): string => {
      // Hostnames are case-insensitive, IPs are not case-sensitive either
      return value.trim().toLowerCase();
    };

    const isIPv4 = (value: string): boolean => {
      const ipv4Regex = /^(25[0-5]|2[0-4]\d|1\d\d|[1-9]?\d)(\.(25[0-5]|2[0-4]\d|1\d\d|[1-9]?\d)){3}$/;
      return ipv4Regex.test(value);
    };

    const isIPv6 = (value: string): boolean => {
      // Simplified but robust IPv6 validation
      const ipv6Regex =
        /^(([0-9a-fA-F]{1,4}:){7}[0-9a-fA-F]{1,4}|(::)|(([0-9a-fA-F]{1,4}:){1,7}:)|(:([0-9a-fA-F]{1,4}:){1,7})|(([0-9a-fA-F]{1,4}:){1,6}:[0-9a-fA-F]{1,4}))$/;
      return ipv6Regex.test(value);
    };

    const isIP = (value: string): boolean => {
      return isIPv4(value) || isIPv6(value);
    };

    const addEntry = (value: string) => {
      const trimmed = value.trim();
      if (!trimmed) return;

      const key = normalize(trimmed);
      if (!resultMap.has(key)) {
        resultMap.set(key, trimmed);
      }
    };

    const processEntry = (entry: string) => {
      const trimmed = entry.trim();
      if (!trimmed) return;

      // Always add original entry
      addEntry(trimmed);

      // If not IP → check if it contains domain
      if (!isIP(trimmed)) {
        const dotIndex = trimmed.indexOf(".");
        if (dotIndex > 0) {
          const shortName = trimmed.substring(0, dotIndex);
          addEntry(shortName);
        }
      }
    };

    // First add existing entries (they win in case of duplicates)
    this.hostnames.forEach(processEntry);

    // Then add new ones
    newEntries.forEach(processEntry);

    this.hostnames = Array.from(resultMap.values());
  }

  public createRosEnv(): TEnvEntry[] {
    if (this.systemEnv) {
      return envFromSystemEnv(this.systemEnv);
    }
    if (this.startConfiguration) {
      return this.startConfiguration.getEnv();
    }
    return [];
  }

  public createRosEnvPrefix(env?: TEnvEntry[]): string {
    const rEnv = env || this.createRosEnv();
    return rEnv.map((entry) => envEntryToStr(entry)).join(" ");
  }

  public createRosEnvExportPrefix(env?: TEnvEntry[]): string {
    const rEnv = env || this.createRosEnv();
    return rEnv.map((entry) => envEntryToExportStr(entry)).join(" ");
  }

  /** Creates a command string to open screen or log in a terminal */
  public cmdForType: (
    type: CmdType,
    nodeName: string,
    topicName: string,
    screenName: string,
    cmd: string,
    env: TEnvEntry[]
  ) => Promise<TCmdTerminal> = async (type, nodeName = "", topicName = "", screenName = "", cmd = "", env = []) => {
    const KEEP_OPEN = `; echo; echo "[process finished - press Enter for a shell]"; read -r _ || true; exec "\${SHELL:-/bin/bash}" -i`;
    const result: TCmdTerminal = { success: true, screen: "", cmd: "", log: "", external: true, displayCmd: "" };
    let cmdType = type;
    if (cmdType === CmdTypes.SCREEN && screenName === "") {
      cmdType = CmdTypes.LOG;
    }
    switch (cmdType) {
      case CmdTypes.CMD:
      case CmdTypes.TERMINAL: {
        const prefix = this.createRosEnvExportPrefix(env);
        result.cmd = cmd ? `${prefix} ${cmd}${KEEP_OPEN}` : `${prefix} exec "\${SHELL:-/bin/bash}" -i`;
        result.displayCmd = cmd;
        break;
      }
      case CmdTypes.SCREEN:
        if (screenName && screenName.length > 0) {
          result.cmd = `screen -d -r ${screenName}`;
          result.displayCmd = result.cmd;
          result.screen = screenName;
        } else {
          // search screen with node name
          let createdScreenName = "";
          if (this.rosState.ros_version === "1") {
            createdScreenName = nodeName.substring(1).replaceAll("_", "__").replaceAll("/", "_");
          } else if (this.rosState.ros_version === "2") {
            createdScreenName = nodeName.substring(1).replaceAll("/", ".");
          }
          result.cmd = `screen -d -r $(ps aux | grep "/usr/bin/SCREEN" | grep "${createdScreenName}" | awk '{print $2}')`;
          result.displayCmd = result.cmd;
          result.screen = createdScreenName;
        }
        break;
      case CmdTypes.LOG: {
        const replyLogPaths = await this.getLogPaths([nodeName]);
        if (replyLogPaths.success && replyLogPaths.paths.length > 0) {
          const logPath = replyLogPaths.paths[0];
          // `tail -f ${logPaths[0].screen_log} \r`,
          const hasLogVar = this.settings().paramLogCommand.includes("{LOG_FILE}");
          const logCmd = hasLogVar
            ? this.settings().paramLogCommand.replaceAll("{LOG_FILE}", logPath.screen_log)
            : `${this.settings().paramLogCommand} ${logPath.screen_log}`;
          result.displayCmd = logCmd.split(";").slice(-1)[0] || "";
          result.cmd = `${logCmd}${KEEP_OPEN}`;

          result.log = logPath.screen_log;
        } else {
          result.success = false;
          result.error = replyLogPaths.error;
        }
        break;
      }
      case CmdTypes.ECHO: {
        if (this.rosState.ros_version === "1") {
          result.cmd = `rostopic echo ${topicName}`;
        } else if (this.rosState.ros_version === "2") {
          const prefix = this.createRosEnvExportPrefix(env);
          result.cmd = `${prefix} ros2 topic echo ${topicName}`;
          result.displayCmd = result.cmd;
        }
        break;
      }

      case CmdTypes.SET_TIME:
        result.cmd = cmd;
        result.displayCmd = result.cmd;
        break;
      default:
        // fail loudly instead of opening an empty terminal
        result.success = false;
        result.error = `unsupported command type: ${cmdType}`;
        break;
    }
    this.log().debug(`terminal command: ${JSON.stringify(result)}`);
    return Promise.resolve(result);
  };

  public setConnectionState: (state: ConnectionState, details: string) => void = async (
    state: ConnectionState,
    details: string = ""
  ) => {
    // ignore call with no state changes
    if (this.connectionState === state) return;

    // update to new state
    const oldState = this.connectionState;
    this.connectionState = state;
    this.errorDetails = details;
    // send an event to inform all listener about new state
    emitCustomEvent(EVENT_PROVIDER_STATE, new EventProviderState(this, state, oldState, details));
    // get provider details depending on new state
    if (state === ConnectionState.STATES.CONNECTING && oldState === ConnectionState.STATES.STARTING) {
      // this.connection.open();
    } else if (state === ConnectionState.STATES.SERVER_CONNECTED) {
      this.registerCallbacks()
        .then((registered) => {
          if (registered && this.isAvailable()) {
            this.setConnectionState(ConnectionState.STATES.SUBSCRIPTIONS_REGISTERED, "");
            return true;
          }
          return false;
        })
        .catch((error) => {
          this.setConnectionState(ConnectionState.STATES.ERRORED, `${error}`);
        });
    } else if (state === ConnectionState.STATES.SUBSCRIPTIONS_REGISTERED) {
      // wait until daemon.ready received
      // backup for backward compatibility => call updateDaemonInit
      this.updateDaemonInit();
    } else if (state === ConnectionState.STATES.CONNECTED) {
      // if connected callbackDaemonReady calls updateDaemonInit()
    }
  };

  /**
   * Initializes the ROS provider
   */
  public init: () => Promise<boolean> = () => {
    if (this.connection.connected()) return Promise.resolve(true);

    this.setConnectionState(ConnectionState.STATES.CONNECTING, "");

    const result = this.connection.open();
    return Promise.resolve(result);
  };

  /**
   * Close the connection to the websocket
   */
  public close: () => void = async () => {
    this.stopDelayTimer();
    let closeError = "";
    await this.connection.close().catch((error) => {
      console.error("Provider: error when close:", error);
      closeError = error;
    });
    this.setConnectionState(
      ConnectionState.STATES.CLOSED,
      closeError ? `closed with error: ${JSON.stringify(closeError)}` : "closed"
    );
  };

  /**
   * Check if the provider is available
   */
  public isAvailable: () => boolean = () => {
    return this.connection.connected();
  };

  /**
   * Check if the provider is ready
   */
  public isReady: () => boolean = () => {
    return this.daemon && this.discovery;
  };

  public isCreatedByUser: () => boolean = () => {
    return this.discoveredBy === undefined;
  };

  public isDiscovered: () => boolean = () => {
    return this.discoveredBy !== undefined;
  };

  public hasParentProvider: () => boolean = () => {
    return this.discoveredBy?.length !== undefined && this.discoveredBy?.length > 0;
  };

  public addDiscoverer: (discoverer: string | undefined) => void = (discoverer) => {
    if (discoverer) {
      if (!this.discoveredBy) this.discoveredBy = [];
      if (this.discoveredBy.indexOf(discoverer) === -1) {
        this.discoveredBy.push(discoverer);
      }
    }
  };

  // update discovered lists by removing not connected provider ids
  // returns the cleaned list
  public cleanDiscoverer: (availableDiscovererIds: string[]) => string[] = (availableDiscovererIds) => {
    if (this.discoveredBy) {
      this.discoveredBy = this.discoveredBy.filter((pid) => availableDiscovererIds.indexOf(pid) !== -1);
    }
    return this.discoveredBy || [];
  };

  public hasActiveRequests: () => boolean = () => {
    return this.currentRequestList.size > 0;
  };

  /** return cleaned version string or empty string if no version is available. */
  public getDaemonReleaseVersion: () => string = () => {
    return this.daemonVersion.version.split("-")[0].replace("v", "");
  };

  public providerUpdated: () => void = () => {
    this.updateProviderList();
  };

  /**
   * Request a list of available providers using uri URI.ROS_PROVIDER_GET_LIST
   */
  public updateProviderList: (ignoreNewHosts?: boolean | undefined) => Promise<boolean> = async (
    ignoreNewHosts = false
  ) => {
    const rosProviders: RosProviderState[] = await this.makeCall(URI.ROS_PROVIDER_GET_LIST, [], true).then(
      (value: TResultData) => {
        if (value.result) {
          return value.data as RosProviderState[];
        }
        this.log().error(`Provider [${this.id}]: Error at updateProviderList()`, `${value.message}`);
        this.setConnectionState(
          ConnectionState.STATES.ERRORED,
          `Provider [${this.id}]: updateProviderList() result: ${value.message}`
        );
        return [];
      }
    );
    if (rosProviders.length > 0) {
      this.log().debug(`Providers updated for [${this.id}]`, "");
      if (this.rosVersion === "1") {
        this.discovery = true;
      }

      // Update list of providers
      let oldRemoteProviders = this.remoteProviders;
      this.remoteProviders = [];
      for (const p of rosProviders) {
        // the remote provider list should contain at least the details to itself (origin === true)
        if (p.origin) {
          // apply remote attributes to new current provider
          this.rosState = p;
          if (this.connection.domainId < 0) {
            // update domain id if we connect using port
            if (this.rosState.ros_domain_id) {
              this.connection.domainId = Number.parseInt(this.rosState.ros_domain_id, 10);
            }
          }
          // TODO: visualize warning if hosts are not equal
          if (
            this.connection.host !== "localhost" &&
            this.connection.host !== p.host &&
            !p.hostnames.some((h) => this.hostnames.includes(h))
          ) {
            // connected to remote using address which is not in hostnames received from remote provider.
            // we add it to local stats
            // TODO add warning about unknown address to ProviderPanel
            if (p.host) {
              this.addHosts([p.host]);
            }
          }
          // copy all new addresses to local hostnames
          this.addHosts([...this.hostnames, ...p.hostnames], true);
        } else if (!ignoreNewHosts) {
          // add provider discovered by the contacted provider
          // add discovered provider
          const np = new Provider(
            this.logCtxRef,
            this.settingsCtxRef,
            p.host,
            p.ros_version ? p.ros_version : "2",
            p.port,
            this.connection.domainId,
            false // TODO get useSSL from settings
          );
          oldRemoteProviders = oldRemoteProviders.filter((orp) => orp.url() !== np.url());
          np.rosState = p;
          np.discoveredBy = [this.id];
          np.addHosts(p.hostnames);
          np.additionInfo = `Discovered by ${this.id}`;
          this.remoteProviders.push(np);
        }
      }
      for (const np of this.remoteProviders) {
        emitCustomEvent(EVENT_PROVIDER_DISCOVERED, new EventProviderDiscovered(np, this));
      }
      for (const p of oldRemoteProviders) {
        emitCustomEvent(EVENT_PROVIDER_REMOVED, new EventProviderRemoved(p, this));
      }
      this.setConnectionState(ConnectionState.STATES.CONNECTED, "");
      return Promise.resolve(true);
    }
    return Promise.resolve(false);
  };

  /**
   * Get content of the file from provider.
   */
  public getFileContent: (path: string) => Promise<{ file: FileItem; error: string }> = async (path) => {
    let error: string = "";
    const fileItem: FileItem | null = await this.makeCall(URI.ROS_FILE_GET, [path], false).then(
      (value: TResultData) => {
        if (value.result) {
          const result = value.data as FileItem;
          result.host = this.host();
          return result;
        }
        error = `Provider [${this.id}]: can not get content for ${path}: ${value.message}`;
        this.log().error(`Provider [${this.id}]: can not get content for ${path}: `, `${value.message}`);
        return null;
      }
    );
    if (fileItem) {
      return Promise.resolve({ file: fileItem, error: "" });
    }
    return Promise.resolve({
      file: new FileItem(this.connection.host, path),
      error,
    });
  };

  /**
   * Save content of the file in providers file system.
   */
  public saveFileContent: (file: FileItem) => Promise<{ bytesWritten: number; error: string }> = async (file) => {
    let error: string = "";
    const bitesWritten: number = await this.makeCall(URI.ROS_FILE_SAVE, [file], false).then((value: TResultData) => {
      if (value.result) {
        return value.data as number;
      }
      error = value.message as string;
      this.log().error(`Provider [${this.id}]: can not save content to ${file.path}: `, `${error}`);
      return -1;
    });
    if (bitesWritten > 0) {
      return Promise.resolve({
        bytesWritten: bitesWritten,
        error: "",
      });
    }
    return Promise.resolve({
      bytesWritten: -1,
      error,
    });
  };

  /**
   * Get daemon version.
   */
  public getDaemonVersion: () => Promise<DaemonVersion> = async () => {
    let error: string = "";
    const daemonVersion: DaemonVersion | null = await this.makeCall(URI.ROS_DAEMON_VERSION, [], true).then(
      (value: TResultData) => {
        if (value.result) {
          return value.data as DaemonVersion;
        }
        error = value.message;
        this.log().error(`Provider [${this.id}]: Error at getDaemonVersion()`, `${error}`);
        this.daemon = false;
        return null;
      }
    );
    if (daemonVersion) {
      this.daemonVersion = daemonVersion;
      this.daemon = true;
      return Promise.resolve(this.daemonVersion);
    }
    throw Error(`Provider [${this.id}]: getDaemonVersion() result: ${error}`);
  };

  /**
   * Get system info from provider using the websocket uri 'ros.provider.get_system_info'
   */
  public getProviderSystemInfo: () => Promise<object> = async () => {
    const systemInfo = await this.makeCall(URI.ROS_PROVIDER_GET_SYSTEM_INFO, [], true).then((value: TResultData) => {
      if (value.result) {
        this.systemInfo = (value.data as { system_info: object }).system_info;
        return this.systemInfo;
      }
      this.log().error(`Provider [${this.id}]: Error at getProviderSystemInfo()`, `${value.message}`);
      return {};
    });
    return Promise.resolve(systemInfo);
  };

  /**
   * Get system environment from provider.
   */
  public getProviderSystemEnv: () => Promise<object> = async () => {
    const systemEnv = await this.makeCall(URI.ROS_PROVIDER_GET_SYSTEM_ENV, [], true).then((value: TResultData) => {
      if (value.result) {
        this.systemEnv = (value.data as { environment: JSONObject }).environment;
        return this.systemEnv;
      }
      this.log().error(`Provider [${this.id}]: Error at getProviderSystemEnv()`, `${value.message}`);
      return {};
    });
    return Promise.resolve(systemEnv);
  };

  private calcTimeDiff: (startTs: number, endTs: number, remoteTs: number) => number = (startTs, endTs, remoteTs) => {
    // try to remove JavaScript andNetwork delay
    const diffStartEnd = endTs - startTs;
    const diffToStart = remoteTs - startTs;
    const diffToEnd = endTs - remoteTs;
    let result = Math.abs(Math.abs(diffToStart) + Math.abs(diffToEnd) - diffStartEnd) / 2.0;
    if (diffToStart < 0) {
      result *= -1.0;
    }
    return result;
  };

  /**
   * Updates the time difference in milliseconds to the provider using the websocket uri URI.ROS_PROVIDER_GET_TIMESTAMP
   * Emit event on successful update.
   */
  public updateTimeDiff: () => Promise<boolean> = async () => {
    const startTs = Date.now();
    const providerResponse: TProviderTimestamp = await this.makeCall(
      URI.ROS_PROVIDER_GET_TIMESTAMP,
      [startTs],
      true
    ).then((value: TResultData) => {
      if (value.result) {
        return value.data as TProviderTimestamp;
      }
      this.log().error(`Provider [${this.id}]: Error at updateTimeDiff()`, `${value.message}`);
      return {
        timestamp: 0,
        diff: 0,
      };
    });
    if (providerResponse.timestamp > 0) {
      this.timestamp = providerResponse.timestamp;
      const endTs = Date.now();
      this.timeDiff = this.calcTimeDiff(startTs, endTs, providerResponse.timestamp);
      this.log().debug(
        `Time difference to [${this.id}]: approx. ${this.timeDiff}, returned from daemon: ${providerResponse.diff}`,
        ""
      );
      emitCustomEvent(EVENT_PROVIDER_TIME_DIFF, new EventProviderTimeDiff(this, this.timeDiff));
      return Promise.resolve(true);
    }
    return Promise.resolve(false);
  };

  /**
   * Get list of available nodes using the uri URI.ROS_NODES_GET_LIST
   */
  protected getNodeList: (forceRefresh: boolean) => Promise<RosNode[]> = async (forceRefresh = false) => {
    interface IRosNode {
      id: string;
      name: string;
      status: string;
      namespace: string;
      node_API_URI: string;
      pid: number;
      process_ids: number[];
      masteruri: string;
      location: string | string[];
      is_local: boolean;
      publishers: RosTopicId[];
      subscribers: RosTopicId[];
      services: RosTopicId[];
      screens: string[];
      system_node: boolean;
      guid: string | null;
      is_container: boolean | null;
      container_name: string | null;
      // lifecycle_state: string | null;
      // lifecycle_available_transitions: [string, number][] | null;
    }
    const rawNodeList = await this.makeCall(URI.ROS_NODES_GET_LIST, [forceRefresh], true).then((value: TResultData) => {
      if (value.result) {
        return (value.data as unknown as IRosNode[]) || [];
      }
      if (`${value.message}`.includes("wamp.error.no_such_procedure")) {
        this.discovery = false;
      }
      this.log().error(`Provider [${this.id}]: Error at getNodeList()`, `${value.message}`, "update ros state failed");
      return [];
    });

    if (rawNodeList) {
      // cast incoming object into a proper representation
      const nodeList = new Map<string, RosNode>();
      try {
        for (const n of rawNodeList) {
          let status = RosNodeStatus.UNKNOWN;
          if (n.status && n.status === "running") status = RosNodeStatus.RUNNING;
          else if (n.status && n.status === "inactive") status = RosNodeStatus.INACTIVE;
          else if (n.status && n.status === "not_monitored") status = RosNodeStatus.NOT_MONITORED;
          else if (n.status && n.status === "dead") status = RosNodeStatus.DEAD;

          const rn = new RosNode(
            n.id,
            n.name,
            n.namespace,
            n.node_API_URI,
            status,
            n.pid,
            n.masteruri,
            n.location,
            n.system_node
          );
          if (n.process_ids) {
            rn.processIds = n.process_ids;
          }

          // determine GUID of ROS2 nodes. It is the UUID after last '-' in id
          const idSplitted = n.id.split("-");
          if (idSplitted.length > 1) {
            rn.guid = idSplitted[idSplitted.length - 1];
          }
          if (n.is_container) {
            rn.is_container = n.is_container;
          }
          if (n.container_name) {
            rn.container_name = n.container_name;
          }
          // if (n.lifecycle_state) {
          //   rn.lifecycle_state = n.lifecycle_state;
          // }
          // if (n.lifecycle_available_transitions) {
          //   rn.lifecycle_available_transitions = n.lifecycle_available_transitions.map((item) => {
          //     return { label: item[0], id: item[1] };
          //   });
          // }
          rn.publishers = n.publishers;
          rn.subscribers = n.subscribers;
          rn.services = n.services;
          // add screens
          // TODO: Filter screens that belongs to the same master URI
          rn.screens = n.screens || [];
          rn.isLocal = n.is_local || false;
          nodeList.set(n.id, rn);
        }

        this.log().debug(`Nodes updated for [${this.id}]`, "");
        if (this.rosVersion === "1") {
          this.discovery = rawNodeList.length > 0;
        }
        return Array.from(nodeList.values());
      } catch (error) {
        this.log().error(`Provider [${this.id}]: Error at getNodeList()`, `${error}`);
        return Promise.resolve([]);
      }
    }

    return Promise.resolve([]);
  };

  public getTopic(id: RosTopicId): RosTopic | undefined {
    return this.rosTopics.find((item) => item.name === id.name && item.msg_type === id.msg_type);
  }

  public getService(id: RosTopicId): RosService | undefined {
    return this.rosServices.find((item) => item.name === id.name && item.srv_type === id.msg_type);
  }

  public getNodeForService(serviceName: string): RosNode | undefined {
    if (!this.rosNodes || !this.rosServices) return;

    const service = this.rosServices.find((s) => s.name === serviceName);
    if (!service) return;

    // Prefer a local provider node if available.
    const providerNodeIds = service.provider || [];

    for (const nodeId of providerNodeIds) {
      const node = this.rosNodes.find((n) => n.id === nodeId && n.isLocal);
      if (node) return node;
    }

    // Fallback to any provider node.
    for (const nodeId of providerNodeIds) {
      const node = this.rosNodes.find((n) => n.id === nodeId);
      if (node) return node;
    }

    return;
  }

  /**
   * Get list of available services
   */
  public getServiceList: (filter: RosTopicId[]) => Promise<RosService[]> = async (filter = []) => {
    const rawSrvList = await this.makeCall(URI.ROS_SERVICES_GET_LIST, [filter], true).then((value: TResultData) => {
      if (value.result) {
        return value.data as unknown as RosService[];
      }
      this.log().error(`Provider [${this.id}]: Error at getServiceList()`, `${value.message}`);
      return [];
    });

    return Promise.resolve(rawSrvList);
  };

  /**
   * Get list of available topics
   */
  public getTopicList: (filter: RosTopicId[]) => Promise<RosTopic[]> = async (filter = []) => {
    const rawTopicsList = await this.makeCall(URI.ROS_TOPICS_GET_LIST, [filter], true).then((value: TResultData) => {
      if (value.result) {
        return value.data as unknown as RosTopic[];
      }
      this.log().error(`Provider [${this.id}]: Error at getTopicList()`, `${value.message}`);
      return [];
    });

    return Promise.resolve(rawTopicsList);
  };

  /**
   * Return the URI.ROS_SYSTEM_GET_URI
   */
  public getSystemUri: () => Promise<string> = async () => {
    const result = await this.makeCall(URI.ROS_SYSTEM_GET_URI, [], true).then((value: TResultData) => {
      if (value.result) {
        return value.data as string;
      }
      this.log().error(`Provider [${this.id}]: Error at getSystemUri()`, `${value.message}`);
      return "";
    });
    return result;
  };

  /* File manager */

  /**
   * Get list of available packages using the uri 'ros.packages.get_list'
   */
  public getPackageList: (force: boolean) => Promise<RosPackage[]> = async (force) => {
    if (force) this.executablesCache.clear();
    const comparePackages: (a: RosPackage, b: RosPackage) => number = (a, b) => {
      if (a.path < b.path) {
        return -1;
      }
      if (a.path > b.path) {
        return 1;
      }
      return 0;
    };
    this.packages = [];
    const result = await this.makeCall(URI.ROS_PACKAGES_GET_LIST, [force], true).then((value: TResultData) => {
      if (value.result) {
        const rosPackageList: RosPackage[] = (value.data as RosPackage[]) || [];
        return rosPackageList.sort(comparePackages);
      }
      this.log().error(
        `Provider [${this.id}]: Error at getPackageList()`,
        `${value.message}`,
        "update packages failed"
      );
      return [];
    });
    this.packages = result;
    emitCustomEvent(EVENT_PROVIDER_PACKAGES, new EventProviderRosPackages(this, this.packages));
    return Promise.resolve(result);
  };

  /** Tries to determine the package name for given path */
  public getPackageName = (path: string): string => {
    if (!this.packages?.length) {
      return "";
    }

    const pkg = this.packages.find((rosPackage) => {
      const basePath = rosPackage.path.endsWith("/") ? rosPackage.path : `${rosPackage.path}/`;
      return path.startsWith(basePath);
    });

    return pkg?.name ?? "";
  };

  /**
   * Get list of executables of a package using the uri 'ros.packages.get_executables'.
   * The result is cached until the package list is forced to refresh or the connection is closed.
   */
  public getPackageExecutables: (pkg: string) => Promise<string[]> = async (pkg) => {
    if (!pkg || !this.isAvailable()) return [];
    const pending = this.executablesCache.get(pkg);
    if (pending) return pending;

    const request: Promise<string[]> = this.makeCall(URI.ROS_PACKAGES_GET_EXECUTABLES, [pkg], false).then(
      (value: TResultData) => {
        if (value.result) {
          return Array.isArray(value.data) ? (value.data as string[]) : [];
        }
        this.log().error(`Provider [${this.id}]: Error at getPackageExecutables()`, `${value.message}`);
        // do not cache failed requests
        if (this.executablesCache.get(pkg) === request) this.executablesCache.delete(pkg);
        return [];
      }
    );
    this.executablesCache.set(pkg, request);
    return request;
  };

  /**
   * Get list of files available for a given path
   *
   * @param path - Folder path to retrieve content from.
   * @return Returns a list of [PathItem] elements
   */
  public getPathList: (path: string) => Promise<PathItem[]> = async (path) => {
    const result = await this.makeCall(URI.ROS_PATH_GET_LIST, [path, true], true).then((value: TResultData) => {
      if (value.result) {
        const fileList: PathItem[] = [];
        const uniquePaths: string[] = [];
        const pathItems = (value.data as PathItem[]) || [];
        for (const p of pathItems) {
          if (!uniquePaths.includes(p.path)) {
            const pathItem = new PathItem(p.path, p.mtime, p.size, p.type, this.connection.host);
            pathItem.providerId = this.id;
            pathItem.providerName = this.name();
            fileList.push(pathItem);
            uniquePaths.push(p.path);
          }
        }
        return fileList;
      }
      this.log().error(`Provider [${this.id}]: Error at getPackageList()`, `${value.message}`);
      return [];
    });
    return Promise.resolve(result);
  };

  /**
   * Get the content of a single directory (not recursive) using the uri 'ros.path.get_list'.
   * Used for completion, therefore no request lock and no error log for missing directories.
   */
  public getDirectoryList: (path: string) => Promise<PathItem[]> = async (path) => {
    const result = await this.makeCall(URI.ROS_PATH_GET_LIST, [path, false], false).then((value: TResultData) => {
      if (value.result) {
        return ((value.data as PathItem[]) || []).map((p) => {
          const pathItem = new PathItem(p.path, p.mtime, p.size, p.type, this.connection.host);
          pathItem.providerId = this.id;
          pathItem.providerName = this.name();
          return pathItem;
        });
      }
      this.log().debug(`Provider [${this.id}]: Can not list directory ${path}`, `${value.message}`);
      return [];
    });
    return result;
  };

  /**
   * Get the path of log files for all [nodes]
   *
   * @param nodes - List of node names to get log files
   * @return Returns a list of [PathItem] elements
   */
  public getLogPaths: (nodes: string[]) => Promise<TReplyLogPathItems> = async (nodes) => {
    const result = await this.makeCall(URI.ROS_PATH_GET_LOG_PATHS, [nodes], false).then((value: TResultData) => {
      if (value.result) {
        const reply: TReplyLogPathItems = { success: true, paths: (value.data as TLogPathItem[]) || [] };
        return reply;
      }
      this.log().error(`Provider [${this.id}]: Error at getLogPaths()`, `${value.message}`);
      const error = `Provider [${this.id}]: Error at getLogPaths(): ${value.message}`;
      const reply: TReplyLogPathItems = { success: false, error: error, paths: [] };
      return reply;
    });

    return Promise.resolve(result);
  };

  /**
   * Clear the path of log files for given nodes
   *
   * @param nodes - List of node names to clear log files
   * @return Returns a list of [PathItem] elements
   */
  public clearLogPaths: (nodes: string[]) => Promise<TResultClearPath[]> = async (nodes) => {
    const result = await this.makeCall(URI.ROS_PATH_CLEAR_LOG_PATHS, [nodes], false).then((value: TResultData) => {
      if (value.result) {
        const logPathList: TResultClearPath[] = [];
        const clearPathResults = (value.data as TResultClearPath[]) || [];
        for (const p of clearPathResults) {
          logPathList.push({
            node: p.node,
            result: p.result,
            message: p.message,
          });
        }
        return logPathList;
      }
      this.log().error(`Provider [${this.id}]: Error at clearLogPaths()`, `${value.message}`);
      return [];
    });
    return Promise.resolve(result);
  };

  /**
   * Clear the path of log files for given nodes
   */
  public rosCleanPurge: () => Promise<Result> = async () => {
    const result = await this.makeCall(URI.ROS_PROVIDER_ROS_CLEAN_PURGE, [], false).then((value: TResultData) => {
      if (value.result) {
        return value.data as Result;
      }
      this.log().error(`Provider [${this.id}]: Error at rosCleanPurge()`, `${value.message}`);
      return {
        result: false,
        message: `Provider [${this.id}]: Error at rosCleanPurge(): ${value.message}`,
      };
    });
    return Promise.resolve(result);
  };

  /**
   * Terminate all running subprocesses (ROS, TTYD) of the provider
   */
  public shutdown: (killRos2: boolean, exclude: string[]) => Promise<Result> = async (killRos2, exclude) => {
    const result = await this.makeCall(URI.ROS_PROVIDER_SHUTDOWN, [killRos2, exclude], true).then(
      (value: TResultData) => {
        if (value.result) {
          return value.data as Result;
        }
        this.log().error(`Provider [${this.id}]: Error at shutdown()`, `${value.message}`);
        return {
          result: false,
          message: `Provider [${this.id}]: Error at shutdown(): ${value.message}`,
        };
      }
    );
    return Promise.resolve(result);
  };

  /* Launch servicer */

  /**
   * Load a new launch file into launch servicer
   */
  public launchLoadFile: (request: LaunchLoadRequest, reload: boolean) => Promise<LaunchLoadReply> = async (
    request,
    reload
  ) => {
    let result: LaunchLoadReply;

    if (reload) {
      result = await this.makeCall(URI.ROS_LAUNCH_RELOAD, [request], true, 60000).then((value: TResultData) => {
        if (value.result) {
          return value.data as LaunchLoadReply;
        }
        this.log().error(`Provider [${this.id}]: Error at launchLoadFile()`, `${value.message}`);
        return { status: { code: "CONNECTION_ERROR", message: value.message }, paths: [], args: [], changed_nodes: [] };
      });
    } else {
      result = await this.makeCall(URI.ROS_LAUNCH_LOAD, [request], true, 60000).then((value: TResultData) => {
        if (value.result) {
          return value.data as LaunchLoadReply;
        }
        this.log().error(`Provider [${this.id}]: Error at launchLoadFile()`, `${value.message}`);
        return { status: { code: "CONNECTION_ERROR", message: value.message }, paths: [], args: [], changed_nodes: [] };
      });
    }
    return Promise.resolve(result);
  };

  /**
   * Unload a launch file from the launch servicer
   */
  public launchUnloadFile: (request: LaunchFile) => Promise<LaunchLoadReply | null> = async (request) => {
    const result = await this.makeCall(URI.ROS_LAUNCH_UNLOAD, [request], true).then((value: TResultData) => {
      if (value.result) {
        return value.data as LaunchLoadReply;
      }
      this.log().error(`Provider [${this.id}]: Error at launchUnloadFile()`, `${value.message}`);
      return null;
    });
    return Promise.resolve(result);
  };

  public mergeNodeStates: (changedRunningNodes?: boolean) => Promise<null> = async (changedRunningNodes = false) => {
    // check if nodes are not available or run in other host (not monitoring)
    const nodes: RosNode[] = this.rosRunningNodes.map((n) => {
      // reset selected properties of each node
      n.diagnostic = this.diagnosticInfo.get(n.name);
      n.launchInfo = new Map();
      n.screens = [];
      return n;
    });
    this.rosNodes = nodes;

    // apply the launch nodes
    let changed = this.applyLaunchInfo() || changedRunningNodes;
    // update the screens
    changed = this.applyScreens() || changed;
    if (changed) {
      // stable ordering: keeps downstream tree/selection order deterministic
      this.rosNodes.sort((a, b) => a.id.localeCompare(b.id));
      emitCustomEvent(EVENT_PROVIDER_ROS_NODES, new EventProviderRosNodes(this, this.rosNodes));
    }
    return Promise.resolve(null);
  };

  public applyLaunchInfo: () => boolean = () => {
    const capabilityGroupParamName = `/${this.settings().paramCapabilityGroup}`;
    const nodeGroups: { [nodeName: string]: { namespace?: string; name?: string } } = {};
    // update nodes
    // Add nodes from launch files to the list of nodes
    for (const launchFile of this.launchFiles) {
      const nodes: LaunchNodeInfo[] = launchFile.nodes || [];
      const nodesCount: { [key: string]: number } = {};
      for (const [idxLn, launchNode] of nodes.entries()) {
        // get parameter of a node and determine the capability group parameter
        const nodeParameters: RosParameter[] = [];
        let nodeGroup: { namespace?: string; name?: string } = {};
        let groupParameterFound = false;
        let nodesParametersFound = false;
        // const uniqueNodeName = launchNode.unique_name ? launchNode.unique_name : "";
        launchNode.topLevelArgs = launchFile.args || [];
        const uniqueNodeName = launchNode.node_name ? launchNode.node_name : launchNode.unique_name;
        if (uniqueNodeName) {
          if (nodesCount[uniqueNodeName]) {
            nodesCount[uniqueNodeName] += 1;
          } else {
            nodesCount[uniqueNodeName] = 1;
          }
          if (nodesCount[uniqueNodeName] > 1) {
            const iNode = this.rosNodes.findIndex((n) => {
              return n.name === uniqueNodeName;
            });
            if (iNode >= 0) {
              this.rosNodes[iNode].countSameName = nodesCount[uniqueNodeName];
            }
            continue;
          }
          const capabilityGroupOfNode = `${uniqueNodeName}${capabilityGroupParamName}`;
          // update parameters
          if (this.rosVersion === "1") {
            const parameters: RosParameter[] = launchFile.parameters || [];
            for (const p of parameters) {
              if (nodesParametersFound) {
                // skip parse further parameter if we found one and next was not in node namespace
                // assumption: parameters are sorted
                // break;
              } else if (p.name.startsWith(uniqueNodeName)) {
                nodeParameters.push(p);
                if (p.name === capabilityGroupOfNode) {
                  // update capability group
                  groupParameterFound = true;
                  if (p.value) {
                    nodeGroup = this.toNodeGroup(`${p.value}`, uniqueNodeName);
                  }
                }
              } else if (nodeParameters.length > 0) {
                // we found one parameter of the node, but current parameter is not in node namespace => skip all further parameter
                // assumption: parameters are sorted
                nodesParametersFound = true;
              } else if (!groupParameterFound && p.name.endsWith(capabilityGroupParamName)) {
                // use capability group parameter in the higher level namespace until we found one in the node namespace
                const { namespace } = this.toNamespace(p.name);
                if (uniqueNodeName.startsWith(namespace) && p.value) {
                  nodeGroup = this.toNodeGroup(`${p.value}`, uniqueNodeName);
                }
              }
            }
          } else {
            const env_capability_group = launchNode.additional_env?.MAS_CAPABILITY_GROUP;
            if (env_capability_group) {
              nodeGroup = this.toNodeGroup(`${env_capability_group}`, uniqueNodeName);
            }
            const parameters: RosParameter[] = launchNode.parameters || [];
            // in ros2 we have a lot of temporary files with one parameter.
            // We join the content of these files to one dictionary
            let allJoinedParams = {};
            for (const p of parameters) {
              let joinedParam = false;
              if (p.type.indexOf("yaml") >= 0 || p.type === "dict") {
                try {
                  let allNodes = p.value["/**"];
                  if (!allNodes && launchNode.node_name) {
                    allNodes = p.value[launchNode.node_name];
                  }
                  if (!allNodes && launchNode.node_name) {
                    // TODO: split node name and get the path step by step from: {ns: {node: {ros__parameters}}}
                  }
                  if (allNodes) {
                    let rosParameters = allNodes.ros__parameters;
                    if (!rosParameters) {
                      rosParameters = allNodes;
                    }
                    const capabilityGroup = rosParameters.capability_group;
                    if (capabilityGroup) {
                      nodeGroup = this.toNodeGroup(`${capabilityGroup}`, uniqueNodeName);
                    }
                    allJoinedParams = { ...allJoinedParams, ...rosParameters };
                    joinedParam = true;
                  }
                } catch (error) {
                  console.error(`ERROR: ${error}: ${JSON.stringify(p)}`);
                }
              } else if (p.name === "capability_group") {
                nodeGroup = this.toNodeGroup(`${p.value}`, uniqueNodeName);
              }
              if (!joinedParam) {
                nodeParameters.push(new RosParameter(launchNode.node_name || "", p.name, p.value, "dict", this.id));
              }
            }
            if (Object.keys(allJoinedParams).length > 0) {
              nodeParameters.push(
                new RosParameter(
                  launchNode.node_name || "",
                  "/tmp/launch_params_*/**/ros__parameters",
                  allJoinedParams,
                  "yaml",
                  this.id
                )
              );
            }
          }

          if (launchNode.node_name && nodeGroup.name) {
            nodeGroups[launchNode.node_name] = nodeGroup;
          }
          let associations: string[] = [];
          const lAssociations = launchFile.associations || [];
          for (const item of lAssociations) {
            if (item.node === uniqueNodeName) {
              associations = item.nodes || [];
            }
          }
          nodes[idxLn].associations = associations;
          nodes[idxLn].parametersJoined = nodeParameters;

          // determine sigkill_timeout
          if (!launchNode.sigkill_timeout || launchNode.sigkill_timeout <= 0) {
            let killTime: RosParameterValue | undefined;
            killTime = LaunchNodeInfo.getParam(nodeParameters || [], launchNode.node_name || "", "mas/kill_on_stop");
            if (killTime === undefined) {
              killTime = LaunchNodeInfo.getParam(nodeParameters || [], launchNode.node_name || "", "nm/kill_on_stop");
            }
            if (killTime === undefined) {
              killTime = LaunchNodeInfo.getEnvParam(launchNode.additional_env, "MAS_KILL_ON_STOP");
            }
            if (killTime !== undefined) {
              nodes[idxLn].sigkill_timeout = Number.parseInt(killTime as string, 10);
            }
          }

          //launchPaths
          //parameters
          // if node exist (it is running), only update the associated launch file
          let nodeIsRunning = false;
          const iNode = this.rosNodes.findIndex((n) => {
            return n.name === uniqueNodeName;
          });
          if (iNode >= 0) {
            this.rosNodes[iNode].launchInfo.set(launchFile.path, launchNode);
            if (nodeGroup.name) {
              this.rosNodes[iNode].capabilityGroup = nodeGroup;
            }
            nodeIsRunning = true;
            this.rosNodes[iNode].countSameName = nodesCount[uniqueNodeName];
          }

          if (!nodeIsRunning) {
            // if node is not running add it as inactive node
            const n = new RosNode(
              uniqueNodeName,
              uniqueNodeName,
              launchNode.node_namespace ? launchNode.node_namespace : "/",
              "",
              RosNodeStatus.INACTIVE
            );
            n.launchInfo.set(launchFile.path, launchNode);
            // idGlobal should be the same for life of the node on remote host
            n.idGlobal = `${this.id}${n.id.replaceAll("/", "#")}`;
            n.providerName = this.name();
            n.providerId = this.id;
            n.isLocal = true;
            if (nodeGroup.name) {
              n.capabilityGroup = nodeGroup;
            }
            const screens = this.screens.filter((screen) => {
              return screen.name === n.name;
            });
            n.screens = screens.length > 0 ? screens[0].screens : [];
            n.countSameName = nodesCount[uniqueNodeName];
            this.rosNodes.push(n);
          }
        }
      }
    }

    return this.launchFiles.length > 0;
  };

  /** Update the screens of the node and create a new node it not exists */
  public applyScreens: () => boolean = () => {
    let nodesUpdated: boolean = false;
    // update nodes
    // if node exist (it is running), only update the associated launch file
    for (const screen of this.screens) {
      const idxNode = this.rosNodes.findIndex((n) => {
        return n.name === screen.name;
      });
      if (idxNode >= 0) {
        this.rosNodes[idxNode].cmdState = "none";
        const oScr = this.rosNodes[idxNode].screens ?? [];
        const nScr = screen.screens ?? [];
        // compare sorted copies, do not mutate the original arrays
        if (JSON.stringify([...oScr].sort()) !== JSON.stringify([...nScr].sort())) {
          nodesUpdated = true;
          this.rosNodes[idxNode].screens = [...nScr].sort();
        }
        if (nScr.length > 0) {
          if (this.rosNodes[idxNode].status === RosNodeStatus.INACTIVE) {
            nodesUpdated = true;
            this.rosNodes[idxNode].status = RosNodeStatus.ONLY_SCREEN;
          }
        } else if (this.rosNodes[idxNode].status === RosNodeStatus.ONLY_SCREEN) {
          nodesUpdated = true;
          this.rosNodes[idxNode].status = RosNodeStatus.INACTIVE;
        }
      } else {
        // create a new node for screen
        nodesUpdated = true;
        const n = new RosNode(screen.name, screen.name, "/", "", RosNodeStatus.INACTIVE);
        // idGlobal should be the same for life of the node on remote host
        n.idGlobal = `${this.id}${n.id.replaceAll("/", "#")}`;
        n.providerName = this.name();
        n.providerId = this.id;
        n.status = RosNodeStatus.ONLY_SCREEN;
        // set if system node, e.g. ttyd
        if (
          screen.name.startsWith("/ttyd-") ||
          screen.name.startsWith("/zenoh-") ||
          screen.name.startsWith("/roscore-")
        ) {
          n.system_node = true;
        }
        n.screens = screen.screens;
        n.isLocal = true;
        n.processIds.push(Number.parseInt(screen.name.split(".")[0], 10));
        if (screen.name === "/mas-gui") {
          n.system_node = true;
        }
        this.rosNodes.push(n);
      }
    }
    const nodesToRemove: string[] = [];
    this.rosNodes.forEach((node: RosNode, idx: number) => {
      if (node.status !== RosNodeStatus.RUNNING) {
        if (node.screens && node.screens.length > 0) {
          const screenMapping = this.screens.find((s) => node.name === s.name);
          if (!screenMapping) {
            nodesUpdated = true;
            this.rosNodes[idx].screens = [];
          }
        }
        if (node.screens?.length === 0 && this.rosNodes[idx].launchInfo.size === 0) {
          // remove node if no launchInfo?
          nodesToRemove.push(node.idGlobal);
          nodesUpdated = true;
        }
      }
    });
    this.rosNodes = this.rosNodes.filter((node) => !nodesToRemove.includes(node.idGlobal));
    return nodesUpdated;
  };

  /**
   * Updates the screens. This is called on message received by subscribed topic and also by request.
   * On request the msgs list should be null. In this case the list is requested by this method.
   */
  public updateScreens: (forceRefresh?: boolean) => Promise<boolean> = async (forceRefresh = false) => {
    const result = await this.getScreenList(forceRefresh);
    if (result) {
      this.screens = result;
      emitCustomEvent(EVENT_PROVIDER_SCREENS, new EventProviderScreens(this, this.screens));
      await this.mergeNodeStates();
      return Promise.resolve(true);
    }
    return Promise.resolve(false);
  };

  /**
   * Updates the diagnostics. This is called on message received by subscribed topic and also by request.
   * On request the msgs list should be null. In this case the list is requested by this method.
   */
  public updateDiagnostics: (msg: DiagnosticArray | null) => Promise<boolean> = async (msg = null) => {
    let diags = msg;
    if (diags === null) {
      diags = await this.getDiagnostics();
      if (diags === null) {
        return Promise.resolve(false);
      }
    }
    // update the screens
    this.diagnosticInfo.add(diags);
    for (const n of this.rosNodes) {
      n.diagnostic = this.diagnosticInfo.get(n.name);
    }
    const nodes = parseDiagnostics(diags);
    for (const n of nodes) {
      const existingNode = this.rosNodes.find((node: RosNode) => node.name === n.node);
      if (!existingNode) continue;
      emitNodeDiagnostic({ provider: this, node: existingNode, status: n.status });
    }
    return Promise.resolve(true);
  };

  public updateSystemDiagnostics: (msg: DiagnosticArray | null) => Promise<boolean> = async (msg = null) => {
    let diags = msg;
    if (diags === null) {
      diags = await this.getSystemDiagnostics();
      if (diags === null) {
        return Promise.resolve(false);
      }
    }
    this.systemDiagnosticInfo.add(diags);
    // update the screens
    emitSystemDiagnostics({ provider: this, diagnostics: diags });
    return Promise.resolve(true);
  };

  public toNamespace: (name: string) => { namespace: string; level: number } = (name) => {
    const rest = name.split("/").slice(0, -1);
    return { namespace: rest.join("/"), level: rest.length - 1 };
  };

  /**
   * Determines the capability group of a node.
   * The leading segments matching the namespace of the node are returned as namespace,
   * all remaining segments form the capability path (separated by "/").
   *   "/ns/cap"       + node "/ns/name" -> { namespace: "/ns", name: "cap" }
   *   "/ns/cap1/cap2" + node "/ns/name" -> { namespace: "/ns", name: "cap1/cap2" }
   *   "cap"           + node "/ns/name" -> { namespace: "",    name: "cap" }
   *   "cap1/cap2"     + node "/ns/name" -> { namespace: "",    name: "cap1/cap2" }
   */
  public toNodeGroup: (name: string, nodeName?: string) => { namespace: string; name: string } = (name, nodeName) => {
    const value = `${name}`.trim();
    const segments = value.split("/").filter((s) => s.length > 0);
    if (segments.length === 0) return { namespace: "", name: "" };

    // count leading segments which belong to the namespace of the node
    // (works with and without a leading "/", at least one segment remains as group name)
    let nsCount = 0;
    if (nodeName) {
      const nsSegments = nodeName
        .split("/")
        .filter((s) => s.length > 0)
        .slice(0, -1);
      while (
        nsCount < segments.length - 1 &&
        nsCount < nsSegments.length &&
        segments[nsCount] === nsSegments[nsCount]
      ) {
        nsCount += 1;
      }
    }

    const ns = nsCount > 0 ? `/${segments.slice(0, nsCount).join("/")}` : "";
    return { namespace: ns, name: segments.slice(nsCount).join("/") };
  };

  public getAssociatedNodes(startNode: RosNode, depth = 0, visited = new Set<string>()): RosNode[] {
    if (depth > 10) return [];

    const associations: string[] =
      startNode.launchInfo.size === 1
        ? (startNode.launchInfo.values().next().value?.associations ?? [])
        : (startNode.launchInfo.get(startNode.launchPath)?.associations ?? []);

    const result: RosNode[] = [];

    for (const asName of associations) {
      // Nodes can be with or without leading slash
      const asNodes = this.rosNodes.filter((n) => n.name === asName || n.name === `/${asName}`);
      for (const asNode of asNodes) {
        if (visited.has(asNode.name)) continue;
        visited.add(asNode.name);

        result.push(asNode);
        result.push(...this.getAssociatedNodes(asNode, depth + 1, visited));
      }
    }

    return result;
  }

  /**
   * Get the list of nodes loaded in launch files. update launch files into provider object
   */
  public updateLaunchContent: () => Promise<boolean> = async () => {
    const result = await this.makeCall(URI.ROS_LAUNCH_GET_LIST, [], true).then(async (value: TResultData) => {
      if (value.result) {
        const parsedList = value.data as LaunchContent[];
        const launchList: LaunchContent[] = [];

        if (parsedList) {
          for (const parsed of parsedList) {
            // filter only the launch files associated to the provider
            if (this.rosState.masteruri && parsed.masteruri !== this.rosState.masteruri) {
              continue;
            }
            launchList.push(
              new LaunchContent(
                parsed.path,
                parsed.args || [],
                parsed.masteruri || "",
                parsed.host,
                parsed.nodes || [],
                parsed.parameters?.map((p) => {
                  if (this.rosVersion === "1") {
                    return new RosParameter("", p.name, p.value, p.type, this.id);
                  }
                  return new RosParameter("", p[0], p[1], "", this.id);
                }) || [],
                parsed.associations || [],
                parsed.warnings || []
              )
            );
          }
        }
        this.launchFiles = launchList;
        emitCustomEvent(EVENT_PROVIDER_LAUNCH_LIST, new EventProviderLaunchList(this, this.launchFiles));
        this.daemon = true;
        await this.mergeNodeStates();
        return true;
      }

      if (`${value.message}`.includes("wamp.error.no_such_procedure")) {
        this.daemon = false;
      }

      this.log().error(`Provider [${this.id}]: Error at updateLaunchContent()`, `${value.message}`);
      this.launchFiles = [];
      return false;
    });
    return Promise.resolve(result);
  };

  /**
   * Returns all included files in given launch file.
   */
  public launchGetIncludedFiles: (request: LaunchIncludedFilesRequest) => Promise<LaunchIncludedFile[] | null> = async (
    request
  ) => {
    const result = await this.makeCall(URI.ROS_LAUNCH_GET_INCLUDED_FILES, [request], true).then(
      (value: TResultData) => {
        if (value.result) {
          const parsedList = (value.data as LaunchIncludedFile[]) || [];
          const launchList: LaunchIncludedFile[] = [];

          for (const lf of parsedList) {
            launchList.push(
              new LaunchIncludedFile(
                this.connection.host,
                lf.path,
                lf.line_number,
                lf.inc_path,
                lf.inc_realpath || "",
                lf.exists,
                lf.raw_inc_path,
                lf.rec_depth,
                lf.args || [],
                lf.default_inc_args || [],
                lf.size,
                lf.conditional_excluded
              )
            );
          }
          return launchList;
        }

        this.log().error(`Provider [${this.id}]: Error at launchGetIncludedFiles()`, `${value.message}`);
        return null;
      }
    );
    return Promise.resolve(result);
  };

  /**
   * Returns a messages struct for given message type.
   */
  public getMessageStruct: (request: string) => Promise<LaunchMessageStruct | null> = async (request: string) => {
    const result = await this.makeCall(URI.ROS_LAUNCH_GET_MSG_STRUCT, [request], false).then((value: TResultData) => {
      if (value.result) {
        const response = value.data as LaunchMessageStruct;
        if (response.valid) {
          return response;
        }
        this.log().error(`Provider [${this.id}]: Can't parse message: ${request}`, response.message);
        return null;
      }
      this.log().error(`Provider [${this.id}]: Error at getMessageStruct()`, `${value.message}`);
      return null;
    });
    return Promise.resolve(result);
  };

  /**
   * Returns a messages struct for given service type.
   */
  public getServiceStruct: (request: string) => Promise<LaunchMessageStruct | null> = async (request: string) => {
    const result = await this.makeCall(URI.ROS_LAUNCH_GET_SRV_STRUCT, [request], false).then((value: TResultData) => {
      if (value.result) {
        const response = value.data as LaunchMessageStruct;
        if (response.valid) {
          return response;
        }
        this.log().error(`Provider [${this.id}]: Can't parse service: ${request}`, response.message);
        return null;
      }
      this.log().error(`Provider [${this.id}]: Error at getServiceStruct()`, `${value.message}`);
      return null;
    });
    return Promise.resolve(result);
  };

  /**
   * Start Publisher
   */
  public publishMessage: (request: LaunchPublishMessage) => Promise<TResult> = async (request) => {
    const result = await this.makeCall(URI.ROS_PUBLISHER_START, [request], false).then((value: TResultData) => {
      if (value.result) {
        return value.data as TResult;
      }
      this.log().error(`Provider [${this.id}]: Error at publishMessage()`, `${value.message}`);
      return { result: value.result, message: value.message };
    });
    return Promise.resolve(result);
  };

  public stopPublisher = async (topicName: string): Promise<Result> => {
    return this.makeCall(URI.ROS_PUBLISHER_STOP, [topicName], false).then((v: TResultData) =>
      v.result ? (v.data as Result) : new Result(false, v.message as string)
    );
  };

  public hasPublisher = async (topicName: string): Promise<Result> => {
    return this.makeCall(URI.ROS_PUBLISHER_HAS, [topicName], false).then((v: TResultData) =>
      v.result ? (v.data as Result) : new Result(false, v.message as string)
    );
  };

  /**
   * Call Service
   */
  public callService: (request: LaunchCallService) => Promise<LaunchMessageStruct | null> = async (request) => {
    const result = await this.makeCall(URI.ROS_LAUNCH_CALL_SERVICE, [request], false).then((value: TResultData) => {
      if (value.result) {
        if (!value.data) {
          return null;
        }
        const response = value.data as LaunchMessageStruct;
        if (!response.valid) {
          this.log().error(
            `Provider [${this.id}]: Error at callService()`,
            `${response.message}`,
            "service call failed"
          );
        }
        return response;
      }
      this.log().error(`Provider [${this.id}]: Error at callService()`, `${value.message}`);
      return null;
    });
    return Promise.resolve(result);
  };

  /**
   * Requests the list with known message types
   */
  public getRosMessageMessageTypes: () => Promise<string[]> = async () => {
    const result = await this.makeCall(URI.ROS_LAUNCH_GET_MESSAGE_TYPES, [], false).then((value: TResultData) => {
      if (value.result) {
        if (!value.data) {
          return [];
        }
        const response = value.data as string[];
        return response;
      }
      this.log().error(`Provider [${this.id}]: Error at getRosMessageMessageTypes()`, `${value.message}`);
      return [];
    });
    return Promise.resolve(result);
  };

  private generateSubscriberUri: (topic: string) => string = (topic) => {
    return `${URI.ROS_SUBSCRIBER_EVENT_PREFIX}.${topic.replaceAll("/", "_")}`;
  };

  /**
   * Initializes new providers using message callback from provider server
   * First closes all existing providers and then create new ones.
   */
  private callbackNewSubscribedMessage: (msg: JSONObject) => void = (msg) => {
    this.log().debugInterface(URI.ROS_SUBSCRIBER_EVENT_PREFIX, msg, "", this.id);

    // ignore empty and duplicated messages
    if (isEmptyMessage(msg)) return;

    try {
      const msgParsed: SubscriberEvent = msg as unknown as SubscriberEvent;
      emitCustomEvent(
        `${EVENT_PROVIDER_SUBSCRIBER_EVENT_PREFIX}_${msgParsed.topic}`,
        new EventProviderSubscriberEvent(this, msgParsed)
      );
    } catch (error) {
      this.log().error(
        `Provider [${this.id}]: [updateSubscribedMessage] Could not parse message ${msg}`,
        `Error: ${error}`
      );
    }
  };

  /**
   * Start subscriber node for given topic
   */
  public startSubscriber: (request: SubscriberNode) => Promise<boolean> = async (request) => {
    const hasEcho = this.echoTopics.includes(request.topic);
    if (hasEcho) {
      return Promise.resolve(true);
    }
    this.echoTopics.push(request.topic);
    const result = await this.makeCall(URI.ROS_SUBSCRIBER_START, [request], false).then((value: TResultData) => {
      if (value.result) {
        const parsed = value.data as TResult;
        return parsed;
      }
      this.log().error(`Provider [${this.id}]: Error at startSubscriber()`, `${value.message}`);
      return { result: false, message: value.message } as TResult;
    });
    if (result.result) {
      const cbTopic = this.generateSubscriberUri(request.topic);
      this.registerCallback(cbTopic, this.callbackNewSubscribedMessage);
      this.log().debug(
        `Started subscriber node for '${request.topic} [${request.message_type}]' on '${this.name()}'`,
        ""
      );
    } else {
      // allow a new start attempt after a failure
      this.echoTopics = this.echoTopics.filter((t) => t !== request.topic);
    }
    return Promise.resolve(result.result);
  };

  /**
   * Stop subscriber node for given topic
   */
  public stopSubscriber: (topic: string) => Promise<Result> = async (topic) => {
    const hasTopic = this.echoTopics.includes(topic);
    if (hasTopic) {
      this.echoTopics = this.echoTopics.filter((e) => e !== topic);
      const cbTopic = this.generateSubscriberUri(topic);
      await this.connection.closeSubscription(cbTopic).catch((err) => {
        this.log().error(`Provider [${this.id}]: close subscription failed`, `${err}`);
      });
    }
    const result = await this.makeCall(URI.ROS_SUBSCRIBER_STOP, [topic], false).then((value: TResultData) => {
      if (value.result) {
        const res = value.data as Result;
        return res;
      }
      this.log().error(`Provider [${this.id}]: Error at stopSubscriber()`, `${value.message}`);
      return new Result(false, value.message as string);
    });
    return Promise.resolve(result);
  };

  /**
   * Update the filter for given topic
   */
  public updateFilterRosTopic: (topicName: string, msg: SubscriberFilter) => Promise<Result> = async (
    topicName,
    msg
  ) => {
    const cbTopic = `${URI.ROS_SUBSCRIBER_FILTER_PREFIX}.${topicName.replaceAll("/", "_")}`;
    this.log().debug(`Provider: (${this.name()}) Publish to: [${cbTopic}]`, "");
    const result = await this.connection.publish(cbTopic, JSON.parse(JSON.stringify(msg)));
    return result;
  };

  /**
   * Get count of websocket subscriptions for given ros topic
   */
  public getCountTopicSubscriptions: (topicName: string) => Promise<string[] | undefined> = async (topicName) => {
    const cbTopic = `${URI.ROS_SUBSCRIBER_FILTER_PREFIX}.${topicName.replaceAll("/", "_")}`;
    this.log().debug(`Provider: (${this.name()}) request count subscriptions for [${cbTopic}]`, "");
    const result = await this.makeCall("subs", [cbTopic], false).then((value: TResultData) => {
      if (value.result) {
        const res = value.data as string[];
        return res;
      }
      this.log().error(`Provider [${this.id}]: Error at getCountTopicSubscriptions()`, `${value.message}`);
      return undefined;
    });
    return result;
  };

  /**
   * Callback for new action feedback/result messages from provider server
   */
  private callbackNewActionEvent: (msg: JSONObject) => void = (msg) => {
    this.log().debugInterface(URI.ROS_ACTION_EVENT_FEEDBACK_PREFIX, msg, "", this.id);
    if (isEmptyMessage(msg)) return;

    try {
      const msgParsed: ActionEvent = msg as unknown as ActionEvent;
      const eventName =
        msgParsed.type === "result"
          ? `${EVENT_PROVIDER_ACTION_RESULT_PREFIX}_${msgParsed.action_name}`
          : `${EVENT_PROVIDER_ACTION_FEEDBACK_PREFIX}_${msgParsed.action_name}`;
      emitCustomEvent(eventName, new EventProviderActionEvent(this, msgParsed));
    } catch (error) {
      this.log().error(
        `Provider [${this.id}]: [callbackNewActionEvent] Could not parse message ${msg}`,
        `Error: ${error}`
      );
    }
  };

  private generateActionFeedbackUri: (actionName: string) => string = (actionName) => {
    return `${URI.ROS_ACTION_EVENT_FEEDBACK_PREFIX}.${actionName.replaceAll("/", "_")}`;
  };

  private generateActionResultUri: (actionName: string) => string = (actionName) => {
    return `${URI.ROS_ACTION_EVENT_RESULT_PREFIX}.${actionName.replaceAll("/", "_")}`;
  };

  /**
   * Send a goal to a ROS action server
   */
  public sendActionGoal: (request: ActionGoalRequest) => Promise<boolean> = async (request) => {
    const hasAction = this.activeActions.includes(request.action_name);
    if (!hasAction) {
      this.activeActions.push(request.action_name);
    }

    const result = await this.makeCall(URI.ROS_ACTION_SEND_GOAL, [request], false).then((value: TResultData) => {
      if (value.result) {
        return value.data as TResult;
      }
      this.log().error(`Provider [${this.id}]: Error at sendActionGoal()`, `${value.message}`);
      return { result: false, message: value.message } as TResult;
    });

    if (result.result) {
      // Subscribe to feedback and result events
      const feedbackUri = this.generateActionFeedbackUri(request.action_name);
      const resultUri = this.generateActionResultUri(request.action_name);
      if (!hasAction) {
        this.registerCallback(feedbackUri, this.callbackNewActionEvent);
        this.registerCallback(resultUri, this.callbackNewActionEvent);
      }
      this.log().debug(
        `Sent action goal for '${request.action_name} [${request.action_type}]' on '${this.name()}'`,
        ""
      );
    } else {
      // Remove from active if it was just added
      if (!hasAction) {
        this.activeActions = this.activeActions.filter((a) => a !== request.action_name);
      }
    }
    return Promise.resolve(result.result);
  };

  /**
   * Stop/cancel an active action goal
   */
  public stopAction: (actionName: string) => Promise<Result> = async (actionName) => {
    const hasAction = this.activeActions.includes(actionName);
    if (hasAction) {
      this.activeActions = this.activeActions.filter((a) => a !== actionName);
      const feedbackUri = this.generateActionFeedbackUri(actionName);
      const resultUri = this.generateActionResultUri(actionName);
      await this.connection.closeSubscription(feedbackUri).catch((err) => {
        this.log().error(`Provider [${this.id}]: close action feedback subscription failed`, `${err}`);
      });
      await this.connection.closeSubscription(resultUri).catch((err) => {
        this.log().error(`Provider [${this.id}]: close action result subscription failed`, `${err}`);
      });
    }

    const result = await this.makeCall(URI.ROS_ACTION_STOP, [actionName], false).then((value: TResultData) => {
      if (value.result) {
        return value.data as Result;
      }
      this.log().error(`Provider [${this.id}]: Error at stopAction()`, `${value.message}`);
      return new Result(false, value.message as string);
    });
    return Promise.resolve(result);
  };

  private generateIntrospectionUri = (actionName: string): string => {
    return `${URI.ROS_ACTION_EVENT_INTROSPECTION_PREFIX}.${actionName.replaceAll("/", "_")}`;
  };

  private callbackNewIntrospectionEvent: (msg: JSONObject) => void = (msg) => {
    if (isEmptyMessage(msg)) return;
    try {
      const parsed = msg as unknown as ActionIntrospectionEvent;
      emitCustomEvent(
        `${EVENT_PROVIDER_ACTION_INTROSPECTION_PREFIX}_${parsed.action_name}`,
        new EventProviderActionIntrospection(this, parsed)
      );
    } catch (error) {
      this.log().error(`Provider [${this.id}]: parse introspection failed`, `${error}`);
    }
  };

  public startActionIntrospection: (actionName: string, actionType: string) => Promise<boolean> = async (
    actionName,
    actionType
  ) => {
    if (this.activeIntrospections.includes(actionName)) return true;
    this.activeIntrospections.push(actionName);
    const result = await this.makeCall(
      URI.ROS_ACTION_START_INTROSPECTION,
      [{ action_name: actionName, action_type: actionType }],
      false
    ).then((v: TResultData) => (v.result ? (v.data as TResult) : ({ result: false, message: v.message } as TResult)));

    if (result.result) {
      this.registerCallback(this.generateIntrospectionUri(actionName), this.callbackNewIntrospectionEvent);
    } else {
      this.activeIntrospections = this.activeIntrospections.filter((a) => a !== actionName);
    }
    return result.result;
  };

  public stopActionIntrospection: (actionName: string) => Promise<Result> = async (actionName) => {
    if (this.activeIntrospections.includes(actionName)) {
      this.activeIntrospections = this.activeIntrospections.filter((a) => a !== actionName);
      await this.connection.closeSubscription(this.generateIntrospectionUri(actionName)).catch(() => {});
    }
    return this.makeCall(URI.ROS_ACTION_STOP_INTROSPECTION, [actionName], false).then((v: TResultData) =>
      v.result ? (v.data as Result) : new Result(false, v.message as string)
    );
  };

  public hasActionIntrospection: (actionName: string) => boolean = (actionName) => {
    const normalized = actionName.endsWith("/") ? actionName.slice(0, -1) : actionName;

    const expectedTopics = [
      `${normalized}/_action/send_goal/_service_event`,
      `${normalized}/_action/get_result/_service_event`,
      `${normalized}/_action/cancel_goal/_service_event`,
    ];

    return expectedTopics.some((topicName) => this.rosTopics.some((topic) => topic.name === topicName));
  };

  private generateServiceIntrospectionUri = (serviceName: string): string => {
    return `ros.service.introspection.${serviceName.replaceAll("/", "_")}`;
  };

  private callbackNewServiceIntrospectionEvent = (msg: JSONObject) => {
    if (isEmptyMessage(msg)) return;

    try {
      const parsed = msg as unknown as ServiceIntrospectionEvent;
      emitCustomEvent(`EVENT_PROVIDER_SERVICE_INTROSPECTION_${parsed.service_name}`, { provider: this, event: parsed });
    } catch (error) {
      this.log().error(`Provider [${this.id}]: parse service introspection failed`, `${error}`);
    }
  };

  public startServiceIntrospection = async (serviceName: string, serviceType: string): Promise<boolean> => {
    const result = await this.makeCall(
      "ros.service.introspection.start",
      [{ service_name: serviceName, service_type: serviceType }],
      false
    ).then((v: TResultData) => (v.result ? (v.data as TResult) : ({ result: false, message: v.message } as TResult)));

    if (result.result) {
      this.registerCallback(
        this.generateServiceIntrospectionUri(serviceName),
        this.callbackNewServiceIntrospectionEvent
      );
    }
    return result.result;
  };

  public stopServiceIntrospection = async (serviceName: string): Promise<Result> => {
    await this.connection.closeSubscription(this.generateServiceIntrospectionUri(serviceName)).catch(() => {});
    return this.makeCall("ros.service.introspection.stop", [serviceName], false).then((v: TResultData) =>
      v.result ? (v.data as Result) : new Result(false, v.message as string)
    );
  };

  public hasServiceIntrospection = (serviceName: string): boolean => {
    const normalized = serviceName.endsWith("/") ? serviceName.slice(0, -1) : serviceName;
    const expectedTopic = `${normalized}/_service_event`;
    return this.rosTopics.some((topic) => topic.name === expectedTopic);
  };

  public rosRun: (request: {
    package: string;
    binary: string;
    name?: string;
    ns?: string;
    args?: string[];
    ros_args?: string[];
    prefix?: string;
  }) => Promise<TResult> = async (request) => {
    const result = await this.makeCall(URI.ROS_LAUNCH_ROS_RUN, [request], false).then((value: TResultData) => {
      if (value.result) {
        const parsed = value.data as Result;
        if (parsed.result) {
          return parsed;
        }
        // use debug because of spamming messages when nodes does not run
        this.log().debug(`ros run result: ${parsed.message}`, parsed.message);
        return parsed;
      }
      this.log().debug(`Provider [${this.id}]: Error at rosRun()`, `${value.message}`);
      return new Result(false, `${value.message}`);
    });

    return Promise.resolve(result);
  };

  /**
   * Start a ROS node using a given provider and node object
   */
  public startNode: (node: RosNode) => Promise<TResultStartNode> = async (node) => {
    console.log("[startNode] called", { providerId: this.id, nodeId: node.idGlobal, ts: Date.now() });
    if (node.providerId !== this.id) {
      return {
        success: false,
        message: `Inconsistent provider (${node.providerName} vs. ${this.name()})`,
        details: DEFAULT_BUG_TEXT,
        response: null,
      };
    }

    // TODO: Add log level and format?
    const request = new LaunchNode(
      node.name, // name
      "", // opt_binary
      `${node.launchPath}`, // opt_launch
      "", // log level
      "", // log format
      ((node.masteruri || "")?.length > 0 ? node.masteruri : this.rosState.masteruri) || "", // masteruri
      true, // reload global parameters
      "", // cmd
      node.ignore_timer || false
    );

    const result = await this.makeCall(URI.ROS_LAUNCH_START_NODE, [request], false).then((value: TResultData) => {
      emitCustomEvent(EVENT_PROVIDER_NODE_STARTED, new EventProviderNodeStarted(this, node));
      if (value.result) {
        const response = value.data as LaunchNodeReply;

        if (!response) {
          return {
            success: false,
            message: `Invalid return. Node: ${node.id}`,
            details: DEFAULT_BUG_TEXT,
            response: null,
          };
        }

        if (response.status.code === "OK") {
          return {
            success: true,
            message: `Node started: [${node.id}]`,
            details: response.status.message || "",
            response,
          };
        }

        if (response.status.code === "NODE_NOT_FOUND") {
          return {
            success: false,
            message: `Could not start node [${node.name}]: Node not found`,
            details: `Node: ${node.id} Details: ${response.status.message}`,
            response,
          };
        }

        if (response.status.code === "MULTIPLE_LAUNCHES") {
          return {
            success: false,
            message: `Could not start node [${node.name}]: Multiple launches found`,
            details: `Node: ${node.id} Details: ${response.status.message}`,
            response,
          };
        }

        if (response.status.code === "MULTIPLE_BINARIES") {
          return {
            success: false,
            message: `Could not start node [${node.name}]: Multiple binaries found`,
            details: `Node: ${node.id} Details: ${response.status.message}`,
            response,
          };
        }

        if (response.status.code === "CONNECTION_ERROR") {
          return {
            success: false,
            message: `Could not start node [${node.name}]: Connection error`,
            details: `Node: ${node.id} Details: ${response.status.message}`,
            response,
          };
        }

        if (response.status.code === "ERROR") {
          return {
            success: false,
            message: `Could not start node: ${node.name}`,
            details: `Node: ${node.id} Details: ${response.status.message}`,
            response,
          };
        }
        return {
          success: false,
          message: "Start Node: Invalid response",
          details: `Node: ${node.id} Details: ${response.status.message}`,
          response,
        };
      }
      return {
        success: false,
        message: "Invalid message from [ros.launch.start_node]",
        details: value.message as string,
        response: null,
      };
    });
    return Promise.resolve(result);
  };

  /**
   * Stop a node given a name
   */
  public stopNode: (id: string) => Promise<Result> = async (id) => {
    console.log("[stopNode] called", { providerId: this.id, nodeId: id, ts: Date.now() });
    const result = await this.makeCall(URI.ROS_NODES_STOP_NODE, [id], false).then((value: TResultData) => {
      if (value.result) {
        const parsed = value.data as Result;
        if (parsed.result) {
          return parsed;
        }
        // use debug because of spamming messages when nodes does not run
        this.log().debug(`${parsed.message}`, parsed.message);
        return parsed;
      }
      this.log().debug(`Provider [${this.id}]: Error at stopNode()`, `${value.message}`);
      return new Result(false, `${value.message}`);
    });

    return Promise.resolve(result);
  };

  /**
   * Kill a node given a name
   */
  public screenKillNode: (name: string, signal?: string) => Promise<Result> = async (name, signal) => {
    const result = await this.makeCall(URI.ROS_SCREEN_KILL_NODE, [name, signal], false).then((value: TResultData) => {
      if (value.result) {
        const parsed = value.data as Result;
        if (!parsed.result) {
          this.log().debug(`Provider [${this.id}]: Fail to kill the node [${name}]: ${parsed.message}`, parsed.message);
        }
        return parsed;
      }
      this.log().debug(`Provider [${this.id}]: Error at screenKillNode()`, `${value.message}`);
      return new Result(false, `Provider [${this.id}]: Error at screenKillNode(): ${value.message}`);
    });
    return Promise.resolve(result);
  };

  /**
   * Get list of available screens 'ros.screen.get_list'
   */
  private getScreenList: (forceRefresh?: boolean) => Promise<ScreensMapping[] | null> = async (
    forceRefresh = false
  ) => {
    const result = await this.makeCall(URI.ROS_SCREEN_GET_LIST, [forceRefresh], false).then((value: TResultData) => {
      if (value.result) {
        const screenMappings = (value.data as ScreensMapping[]) || [];
        const screenList: ScreensMapping[] = [];
        for (const p of screenMappings) {
          screenList.push(new ScreensMapping(p.name, p.screens || []));
        }
        return screenList;
      }
      this.log().error(`Provider [${this.id}]: Error at getScreenList()`, `${value.message}`);
      return null;
    });
    return Promise.resolve(result);
  };

  /**
   * Get list of diagnostics
   */
  private getDiagnostics: () => Promise<DiagnosticArray | null> = async () => {
    const result = await this.makeCall(URI.ROS_PROVIDER_GET_DIAGNOSTICS, [], false).then((value: TResultData) => {
      if (value.result) {
        return value.data as DiagnosticArray;
      }
      this.log().error(`Provider [${this.id}]: Error at getDiagnostics()`, `${value.message}`);
      return null;
    });
    return Promise.resolve(result);
  };

  private getSystemDiagnostics: () => Promise<DiagnosticArray | null> = async () => {
    const result = await this.makeCall(URI.ROS_PROVIDER_GET_SYSTEM_DIAGNOSTICS, [], false).then(
      (value: TResultData) => {
        if (value.result) {
          return value.data as DiagnosticArray;
        }
        this.log().error(`Provider [${this.id}]: Error at getSystemDiagnostics()`, `${value.message}`);
        return null;
      }
    );
    return Promise.resolve(result);
  };

  /**
   * Get list of warnings
   */
  public updateSystemWarnings: () => Promise<SystemWarningGroup[] | null> = async () => {
    const result = await this.makeCall(URI.ROS_PROVIDER_GET_WARNINGS, [], false).then((value: TResultData) => {
      if (value.result) {
        const warnings = value.data as SystemWarningGroup[];
        if (Array.isArray(warnings)) {
          this.warnings = warnings;
          return warnings;
        }
        this.log().error(
          `Provider [${this.id}]: Error at updateSystemWarnings()`,
          `reported message is not an array ${JSON.stringify(warnings)}`
        );
      } else {
        this.log().error(`Provider [${this.id}]: Error at updateSystemWarnings()`, `${value.message}`);
      }
      return null;
    });
    if (this.warnings.length > 0) {
      emitCustomEvent(EVENT_PROVIDER_WARNINGS, new EventProviderWarnings(this, this.warnings));
    }
    return Promise.resolve(result);
  };

  /**
   * Return a list with loggers for given node
   */
  public getNodeLoggers: (node: string, loggerNames: string[]) => Promise<TResultData> = async (
    node,
    loggerNames = []
  ) => {
    const result = await this.makeCall(URI.ROS_NODES_GET_LOGGERS, [node, loggerNames], false).then(
      (value: TResultData) => {
        if (value.result) {
          // handle the result of type: {result: bool, message: str}
          if (!Array.isArray(value.data) && !value.result) {
            this.log().error(`Provider [${this.id}]: Error at getNodeLoggers(): ${value.message}`, "");
            return value;
          }
          return value;
        }
        this.log().warn(`Provider [${this.id}]: Error at getNodeLoggers()`, `${value.message}`);
        return value;
      }
    );
    return Promise.resolve(result);
  };

  /**
   * Set new logger levels for a ros node
   */
  public setNodeLoggers: (node: string, loggers: LoggerConfig[]) => Promise<Result> = async (node, loggers) => {
    const result = await this.makeCall(URI.ROS_NODES_SET_LOGGER_LEVEL, [node, loggers], false).then(
      (value: TResultData) => {
        if (value.result) {
          return value.data as Result;
        }
        this.log().debug(`Provider [${this.id}]: Error at setNodeLoggers()`, `${value.message}`);
        return new Result(false, `Provider [${this.id}]: Error at setNodeLoggers(): ${value.message}`);
      }
    );
    return Promise.resolve(result);
  };

  /**
   * Unregister a node given a name
   */
  public unregisterNode: (name: string) => Promise<Result> = async (name) => {
    const result = await this.makeCall(URI.ROS_NODES_UNREGISTER, [name], false).then((value: TResultData) => {
      if (value.result) {
        const parsed = value.data as Result;
        if (parsed.result) {
          return parsed;
        }
        // use debug because of spamming messages when nodes does not run
        this.log().debug(`${parsed.message}`, parsed.message);
        return parsed;
      }
      this.log().debug(`Provider [${this.id}]: Error at unregisterNode()`, `${value.message}`);
      return new Result(false, `Provider [${this.id}]: Error at unregisterNode(): ${value.message}`);
    });
    return Promise.resolve(result);
  };

  /* Parameters */

  /**
   * Return a list with all registered parameters values and types
   */
  public getParameterList: () => Promise<TParamListResult> = async () => {
    const result = await this.makeCall("ros.parameters.get_list", [], false, 10000).then((value: TResultData) => {
      if (value.result) {
        // update with id
        if ((value.data as TParamListResult)?.params) {
          const paramList = [
            ...(((value.data as TParamListResult)?.params as RosParameter[])?.map((item) => {
              item.id = `${item.node}#${item.name}`;
              item.providerId = this.id;
              return item;
            }) || []),
          ];
          return { params: paramList, errors: (value.data as TParamListResult)?.errors || [] };
        }
        // old style
        const paramList = [
          ...((value.data as RosParameter[])?.map((item) => {
            item.id = `${item.node}#${item.name}`;
            item.providerId = this.id;
            return item;
          }) || []),
        ];
        return { params: paramList, errors: [] };
      }
      this.log().debug(`Provider [${this.id}]: Error at getParameterList()`, `${value.message}`);
      return { params: [], errors: [value.message] };
    });
    return Promise.resolve(result);
  };

  /**
   * Return a list with all registered parameters values and types for a list of nodes
   */
  public getNodeParameters: (nodes: string[]) => Promise<TParamListResult> = async (nodes) => {
    const result = await this.makeCall(URI.ROS_PARAMETERS_GET_NODE_PARAMETERS, [nodes], false, 60000).then(
      (value: TResultData) => {
        if (value.result) {
          // update with id
          if ((value.data as TParamListResult)?.params) {
            const paramList = [
              ...(((value.data as TParamListResult)?.params as RosParameter[])?.map((item) => {
                item.id = `${item.node}#${item.name}`;
                item.providerId = this.id;
                return item;
              }) || []),
            ];
            return { params: paramList, errors: (value.data as TParamListResult)?.errors || [] };
          }
          // old style
          const paramList = [
            ...((value.data as RosParameter[])?.map((item) => {
              item.id = `${item.node}#${item.name}`;
              item.providerId = this.id;
              return item;
            }) || []),
          ];
          return { params: paramList, errors: [] };
        }
        this.log().debug(`Provider [${this.id}]: Error at stopNode()`, `${value.message}`);
        return { params: [], errors: [value.message] };
      }
    );
    return Promise.resolve(result);
  };

  /**
   * Set the value of a parameter
   */
  public setParameter: (
    paramName: string,
    paramType: string,
    paramValue: string,
    nodeName: string
  ) => Promise<TResultParam> = async (paramName, paramType, paramValue, nodeName) => {
    const setResult = await this.makeCall(
      URI.ROS_PARAMETERS_SET_PARAMETER,
      [paramName, paramType, paramValue, nodeName],
      false
    ).then((value: TResultData) => {
      if (value.result) {
        const setResponse = value.data as TResultParam;
        return setResponse;
      }
      this.log().debug(`Provider [${this.id}]: Error at setParameter()`, `${value.message}`);
      return {
        result: false,
        message: value.message,
      };
    });
    return Promise.resolve(setResult);
  };

  /**
   * Delete a list of parameters
   */
  public deleteParameters: (parameters: string[], nodeName: string) => Promise<TResult> = async (
    parameters,
    nodeName
  ) => {
    const delResult = await this.makeCall(URI.ROS_PARAMETERS_DELETE_PARAMETERS, [parameters, nodeName], false).then(
      (value: TResultData) => {
        if (value.result) {
          const setResponse = value.data as TResult;
          return setResponse;
        }
        this.log().debug(`Provider [${this.id}]: Error at deleteParameters()`, `${value.message}`);
        return {
          result: false,
          message: value.message,
        };
      }
    );
    return Promise.resolve(delResult);
  };

  /* Publisher handler */

  /** Stops the timer which determines the delay to the provider */
  private stopDelayTimer: () => void = () => {
    if (this.currentDelayTimer) {
      clearTimeout(this.currentDelayTimer);
      this.currentDelayTimer = null;
    }
  };

  private updateTimeoutTimer: (timeout: number) => void = (timeout) => {
    this.stopDelayTimer();
    this.currentDelayTimer = setTimeout(() => {
      this.currentDelay += timeout;
      emitCustomEvent(EVENT_PROVIDER_DELAY, new EventProviderDelay(this, this.currentDelay));
      this.updateTimeoutTimer(1);
    }, timeout * 1000);
  };

  /**
   * Callback of master daemon ready status (true/false)
   */
  private callbackDaemonReady: (msg: JSONObject) => void = (msg) => {
    // this.log().debugInterface(URI.ROS_DAEMON_READY, msg, "", this.id);
    this.stopDelayTimer();

    const msgObj = msg as unknown as TProviderDaemonReady;
    if (msgObj.status && !this.daemon) {
      this.updateDaemonInit();
    }
    if (msgObj.timestamp) {
      // update diff state
      this.currentDelay = (Date.now() - msgObj.timestamp + this.timeDiff) / 1000.0;
      emitCustomEvent(EVENT_PROVIDER_DELAY, new EventProviderDelay(this, this.currentDelay));
    }
    this.updateTimeoutTimer(3);
    this.daemon = msgObj.status;
  };

  /**
   * Callback of master discovery ready status (true/false)
   */
  private callbackDiscoveryReady: (msg: JSONObject) => void = (msg) => {
    this.log().debugInterface(URI.ROS_DISCOVERY_READY, msg, "", this.id);
    const msgObj = msg as unknown as TProviderDiscoveryReady;
    this.discovery = msgObj.status;
  };

  public handleLaunchChange: (msg: JSONObject) => Promise<void> = async (msg) => {
    const msgObj = msg as unknown as { path: string; action: string; requester: string };
    if (msgObj?.path) {
      emitCustomEvent(
        EVENT_PROVIDER_LAUNCH_LOADED,
        new EventProviderLaunchLoaded(this, msgObj.path, msgObj.requester || "")
      );
      this.log().debug(`Trigger update ros nodes for ${this.id} after "${msgObj?.action}"`, "");
      await this.updateLaunchContent();
    }
  };

  /**
   * Callback when any launch file or ROS nodes changes  in provider
   */
  public updateRosNodes: (msg: JSONObject, forceRefresh?: boolean) => Promise<void> = async (
    _msg,
    forceRefresh = false
  ) => {
    this.log().debug(`Trigger update ros nodes for ${this.id}`, "");
    const dynamicReconfigureNodes = new Set<string>();
    // get nodes from remote provider
    const nlUnfiltered = await this.getNodeList(forceRefresh);
    const sameIdDict = {};
    let changed = false;
    const nl: RosNode[] = nlUnfiltered
      .filter((n) => {
        let ignored = false;

        // ignore nodes, which belongs to a discovered remote provider.
        // Otherwise, the node is displayed under Not connected host.
        if (
          (this.rosState.masteruri && n.masteruri !== this.rosState.masteruri) ||
          n.location === "remote" ||
          !n.isLocal
        ) {
          ignored = n.location !== "unknown";
          if (Array.isArray(n.location)) {
            ignored =
              this.remoteProviders.filter((prov) => {
                for (const nodeLocation of n.location) {
                  for (const provName of prov.hostnames) {
                    if (nodeLocation.includes(provName)) {
                      return true;
                    }
                  }
                }
                return false;
              }).length > 0;
          }
        }
        // update the list with same GUIDs
        if (n.guid) {
          const sameIdEntry = sameIdDict[n.guid];
          if (sameIdEntry) {
            sameIdEntry.push(n.id);
          } else {
            sameIdDict[n.guid] = [n.id];
          }
        }
        // exclude ignored nodes
        for (const ignoredNode of this.IGNORED_NODES) {
          if (n.name.indexOf(ignoredNode) !== -1) ignored = true;
        }
        return !ignored;
      })
      .map((n) => {
        // idGlobal should be the same for life of the node
        n.idGlobal = `${this.id}${n.id.replaceAll("/", "#")}`;
        n.providerName = this.name();
        n.providerId = this.id;

        // check the run state of the node to close the restart questions
        const oldNode = this.rosNodes.find((item) => item.idGlobal === n.idGlobal);
        if (oldNode) {
          if (oldNode.pid !== n.pid) {
            changed = true;
            emitCustomEvent(EVENT_PROVIDER_NODE_STARTED, new EventProviderNodeStarted(this, n));
          }
          if (oldNode.status === n.status) {
            n.cmdState = oldNode.cmdState;
          }
        } else {
          changed = true;
        }
        if (n.system_node) {
          n.group = this.settings().paramNamespaceSystemNodes;
        }

        return n;
      })
      .map((n) => {
        // update infos available only for ROS1 nodes
        const noApiUri = !n.node_API_URI || n.node_API_URI.length === 0;
        const noMasteruri = !n.masteruri || n.masteruri.length === 0;
        n.dynamicReconfigureServices = [];
        if (!noApiUri && !noMasteruri) {
          if (!n.pid || n.pid <= 0) {
            const hostApiUir = n.node_API_URI?.split(":")[0];
            const hostMasterUri = n.masteruri?.split(":")[0];

            if (hostApiUir === hostMasterUri) {
              // node runs on the same host, but it is not available
              // probably the node is dead
              n.status = RosNodeStatus.DEAD;
            } else {
              // node runs on a different host, we can not monitor its state
              // will be shown as XXXX
              n.status = RosNodeStatus.NOT_MONITORED;
            }
          }
          // check if the node has dynamic reconfigure service
          const services: RosTopicId[] = n.services || [];
          for (const service of services) {
            if (service.name.endsWith("/set_parameters")) {
              const serviceNs = service.name.slice(0, -15);
              n.dynamicReconfigureServices.push(serviceNs);
              if (serviceNs !== n.name) {
                dynamicReconfigureNodes.add(serviceNs);
              }
            }
          }
        }
        return n;
      })
      .map((n) => {
        if (dynamicReconfigureNodes.has(n.name)) {
          n.dynamicReconfigureServices.push(n.name);
        }
        return n;
      });

    this.sameIdDict = sameIdDict;
    changed = changed || this.rosRunningNodes.length !== nl.length;
    this.rosRunningNodes = nl;
    await this.mergeNodeStates(changed);
  };

  public updateRosServices: () => Promise<void> = async () => {
    this.log().debug(`Trigger update ros services for ${this.id}`, "");
    // get service from remote provider
    this.rosServices = await this.getServiceList([]);
    emitCustomEvent(EVENT_PROVIDER_ROS_SERVICES, new EventProviderRosServices(this));
  };

  /**
   * Try to search for a process which can be the node. If not found, possible process will be returned.
   */
  public findNodeProcess: (node: string) => Promise<TResultProcess> = async (node) => {
    const result = await this.makeCall(URI.ROS_PROCESS_FIND_NODE, [node], false, 60000).then((value: TResultData) => {
      if (value.result) {
        return value.data as TResultProcess;
      }
      this.log().debug(`Provider [${this.id}]: Error at findNodeProcess()`, `${value.message}`);
      return { result: value.result, message: value.message, processes: [] };
    });
    return Promise.resolve(result);
  };

  public killProcess: (pid: number) => Promise<TResult> = async (pid) => {
    const result = await this.makeCall(URI.ROS_PROCESS_KILL, [pid], false, 60000).then((value: TResultData) => {
      if (value.result) {
        return value.data as TResult;
      }
      this.log().debug(`Provider [${this.id}]: Error at killProcess()`, `${value.message}`);
      return { result: value.result, message: value.message };
    });
    return Promise.resolve(result);
  };

  public updateRosTopics: () => Promise<void> = async () => {
    this.log().debug(`Trigger update ros topics for ${this.id}`, "");
    // get publishers from remote provider
    this.rosTopics = await this.getTopicList([]);
    emitCustomEvent(EVENT_PROVIDER_ROS_TOPICS, new EventProviderRosTopics(this));
  };

  public callbackServicesChanged: (msg: JSONObject) => void = async (msg) => {
    this.log().debugInterface(URI.ROS_SERVICES_CHANGED, msg, "", this.id);
    if (!msg) {
      return;
    }

    this.updateRosServices();
  };

  public callbackTopicsChanged: (msg: JSONObject) => void = async (msg) => {
    this.log().debugInterface(URI.ROS_TOPICS_CHANGED, msg, "", this.id);
    if (!msg) {
      return;
    }

    this.updateRosTopics();
  };

  public callbackChangedFile: (msg: JSONObject) => void = async (msg) => {
    this.log().debugInterface(URI.ROS_PATH_CHANGED, msg, "", this.id);
    if (!msg) {
      return;
    }
    emitCustomEvent(EVENT_PROVIDER_PATH_EVENT, new EventProviderPathEvent(this, msg as unknown as PathEvent));
  };

  /**
   * Update the screen state of each node reported in the list of ScreensMapping.
   */
  public callbackScreensUpdate: (msg: JSONObject) => void = async (msg) => {
    this.log().debugInterface(URI.ROS_SCREEN_LIST, msg, "", this.id);
    if (!msg) {
      return;
    }
    this.screens = msg.screens as unknown as ScreensMapping[];
    emitCustomEvent(EVENT_PROVIDER_SCREENS, new EventProviderScreens(this, this.screens));
    this.mergeNodeStates();
  };

  /**
   * Update diagnostics of each node reported in the list of DiagnosticsArray.
   */
  private callbackDiagnosticsUpdate: (msg: JSONObject) => void = async (msg) => {
    this.log().debugInterface(URI.ROS_PROVIDER_DIAGNOSTICS, msg, "", this.id);
    if (!msg) {
      return;
    }
    this.updateDiagnostics(msg as unknown as DiagnosticArray);
  };

  /**
   * Update system diagnostics reported in the list of DiagnosticsArray.
   */
  private callbackSystemDiagnosticsUpdate: (msg: JSONObject) => void = async (msg) => {
    this.log().debugInterface(URI.ROS_PROVIDER_SYSTEM_DIAGNOSTICS, msg, "", this.id);
    if (!msg) {
      return;
    }
    this.updateSystemDiagnostics(msg as unknown as DiagnosticArray);
  };

  /**
   * Update the provider warnings reported in the list of SystemWarningGroup.
   */
  private callbackProviderWarnings: (msg: JSONObject) => void = async (msg) => {
    this.log().debugInterface(URI.ROS_PROVIDER_WARNINGS, msg, "", this.id);
    if (!msg) {
      return;
    }
    const msgParsed: SystemWarningGroup[] = msg as unknown as SystemWarningGroup[];
    this.warnings = msgParsed;
    emitCustomEvent(EVENT_PROVIDER_WARNINGS, new EventProviderWarnings(this, msgParsed));
  };

  /**
   * Methods to handle lifecycle
   * Uri:
   *  - ros.nodes.get_lifecycle
   *  - ros.nodes.lifecycle
   */

  public getLifecycleForNode(id: string): LifecycleState | undefined {
    // valid only for running nodes
    const status = this.rosNodes.find((node) => node.id === id)?.status ?? RosNodeStatus.UNKNOWN;
    if (![RosNodeStatus.RUNNING, RosNodeStatus.NOT_MONITORED].includes(status)) {
      return undefined;
    }

    return this.lifecycle.find((lc) => lc.id === id);
  }

  public getLifecycle: () => Promise<LifecycleState[]> = async () => {
    this.log().debug(`Trigger get lifecycle for ${this.id}`, "");
    const rawLifecycleList = await this.makeCall(URI.ROS_NODES_GET_LIFECYCLE, [], true).then((value: TResultData) => {
      if (value.result) {
        return value.data as unknown as LifecycleState[];
      }
      this.log().error(`Provider [${this.id}]: Error at getLifecycle()`, `${value.message}`);
      return [];
    });

    this.lifecycle = rawLifecycleList;
    for (const lc of rawLifecycleList) {
      emitCustomEvent(EVENT_NODE_LIFECYCLE, { provider: this, lifecycle: lc } as TEventNodeLifecycle);
    }
    return Promise.resolve(rawLifecycleList);
  };

  public updateLifecycle: (nodeName: string) => Promise<TResult> = async (nodeName) => {
    this.log().debug(`Trigger update lifecycle for ${this.id} - ${nodeName}`, "");
    const updateLifecycleResult = await this.makeCall(URI.ROS_NODES_UPDATE_LIFECYCLE, [nodeName], false).then(
      (value: TResultData) => {
        if (value.result) {
          return { result: value.result, message: value.message };
        }
        this.log().error(`Provider [${this.id}]: Error at updateLifecycle()`, `${value.message}`);
        return { result: value.result, message: value.message };
      }
    );

    return Promise.resolve(updateLifecycleResult);
  };

  private callbackLifecycle: (msg: JSONObject) => void = async (msg) => {
    this.log().debugInterface(URI.ROS_NODES_LIFECYCLE, msg, "", this.id);
    if (!msg) {
      return;
    }

    const lifecycle: LifecycleState[] = msg.lifecycle as unknown as LifecycleState[];
    this.lifecycle = [
      ...this.lifecycle.filter((ci) => lifecycle.filter((nci) => nci.id === ci.id).length === 0),
      ...lifecycle,
    ];
    for (const cl of lifecycle) {
      emitCustomEvent(EVENT_NODE_LIFECYCLE, { provider: this, lifecycle: cl } as TEventNodeLifecycle);
    }
  };

  /**
   * Methods to handle composable nodes
   * Uri:
   *  - ros.nodes.get_composable
   *  - ros.nodes.composable
   */

  public getComposableForNode(id: string, name: string): Composable | undefined {
    for (const ci of this.composable) {
      if (ci.nodeId === id || ci.containerName === name) {
        return ci;
      }
      if (ci.nodes.includes(name)) {
        return ci;
      }
    }
    return undefined;
  }

  public getComposable: () => Promise<Composable[]> = async () => {
    this.log().debug(`Trigger update composable for ${this.id}`, "");
    const rawComposableList = await this.makeCall(URI.ROS_NODES_GET_COMPOSABLE, [], true).then((value: TResultData) => {
      if (value.result) {
        return value.data as unknown as Composable[];
      }
      this.log().error(`Provider [${this.id}]: Error at getComposable()`, `${value.message}`);
      return [];
    });

    this.composable = rawComposableList;
    for (const ci of rawComposableList) {
      emitCustomEvent(EVENT_NODE_COMPOSABLE, { provider: this, composable: ci } as TEventNodeComposable);
    }
    return Promise.resolve(rawComposableList);
  };

  private callbackComposable: (msg: JSONObject) => void = async (msg) => {
    this.log().debugInterface(URI.ROS_NODES_COMPOSABLE, msg, "", this.id);
    if (!msg) {
      return;
    }

    const composable: Composable[] = msg.composable as unknown as Composable[];
    this.composable = [
      ...this.composable.filter((ci) => composable.filter((nci) => nci.nodeId === ci.nodeId).length === 0),
      ...composable,
    ];
    for (const ci of composable) {
      emitCustomEvent(EVENT_NODE_COMPOSABLE, { provider: this, composable: ci } as TEventNodeComposable);
    }
  };

  /**
   * send message to delay ROS update
   */
  public delayRosUpdate: () => Promise<Result> = async () => {
    const delaySec = this.settings().paramDelayROSUpdateAfterAction;
    if (delaySec <= 0) {
      return { result: true, message: "No delay requested" };
    }
    const msg = {
      sec: delaySec,
    };
    this.log().debugInterface(URI.ROS_DELAY_UPDATE_STATE, msg, "", this.id);
    const result = await this.connection.publish(URI.ROS_DELAY_UPDATE_STATE, msg).then((value: Result) => {
      if (value.result) {
        return { result: true, message: "Delay requested" };
      }
      this.log().error(`Provider [${this.id}]: Error at delayRosUpdate()`, `${value.message}`);
      return { result: false, message: value.message };
    });
    return result;
  };

  private registerCallback: (uri: string, callback: (msg: JSONObject) => void) => void = async (uri, callback) => {
    this.log().debug(`Provider: (${this.name()}) Subscribing to: [${uri}]`, "");
    const result = await this.connection.subscribe(uri, callback);
    if (!result.result) {
      this.log().error(`Provider: (${this.name()}) Subscribing to: [${uri}] failed: ${result.message}`, "");
    }
  };

  private registerCallbacks: () => Promise<boolean> = async () => {
    if (!this.isAvailable()) {
      return false;
    }
    try {
      await this.connection.closeSubscriptions();
    } catch (error) {
      this.setConnectionState(ConnectionState.STATES.ERRORED, `${error}`);
      return false;
    }
    this.log().info(`register callbacks for ${this.id}`, "");
    for (const item of this.getCallbacks()) {
      this.log().info(`  register callback for ${item.uri}`, "");
      this.registerCallback(item.uri, item.callback);
    }
    return true;
  };

  /* Generic functions */

  /**
   * Execute a call considering [callAttempts] and [delayCallAttempts]
   */
  private makeCall: (uri: string, args: unknown[], lockRequest: boolean, timeout?: number) => Promise<TResultData> =
    async (uri, args, lockRequest = true, timeout = undefined) => {
      if (!this.isAvailable()) {
        return {
          result: false,
          message: `[${this.id}]: Ignoring request to: [${uri}], provider not yet connected!`,
          data: null,
          error: "not connected",
        };
      }

      if (lockRequest && (await this.lockRequest(uri))) {
        return {
          result: false,
          message: `[${this.id}]: Ignoring request to: [${uri}] with ${JSON.stringify(args)}, request already running!`,
          data: null,
          error: "running",
        };
      }
      const requestId = `${uri}-${generateUniqueId()}`;
      this.currentRequestRunningList.add(requestId);
      emitCustomEvent(EVENT_PROVIDER_ACTIVITY, new EventProviderActivity(this, true, requestId));
      // release the lock only if this call has acquired it
      const unlock = (): void => {
        if (lockRequest) this.unlockRequest(uri);
      };
      const callRequest: (
        _uri: string,
        _args: unknown[],
        currentAttempt?: number,
        _timeout?: number
      ) => Promise<TResultData> = async (_uri, _args, currentAttempt = 0, _timeout = undefined) => {
        try {
          const r = await this.connection.call(_uri, _args, _timeout).catch((err) => {
            // TODO
            // this.log().warn(`failed call ${_uri}@${this.name()}: ${JSON.stringify(err)}`, '');
            if (Object.keys(err).includes("result")) {
              err.data = null;
              return err;
            }
            return { result: false, message: err, data: null, error: "error" } as TResultData;
          });
          return r;
        } catch (err) {
          const errText = `${err}`;
          let errorCode = "";
          if (errText.includes("{")) {
            try {
              errorCode = `${JSON.parse(errText)?.error ?? ""}`;
            } catch {
              // not a JSON text, handle it as a generic error
            }
          }
          if (errorCode.includes("wamp.error.runtime_error")) {
            // do not re-try on runtime errors
            unlock();
            return {
              result: false,
              message: `[${this.id}]: request to [${uri}] failed: ${err}`,
              data: null,
              error: "runtime_error",
            } as TResultData;
          }
          if (errText === "Connection is closed") {
            unlock();
            return {
              result: false,
              message: `[${this.id}]: request to [${uri}] failed: ${err}`,
              data: null,
              error: "connection closed",
            } as TResultData;
          }
          if (currentAttempt >= this.callAttempts) {
            unlock();
            return {
              result: false,
              message: `ws://${uri} [${this.id}]: max call attempts (${this.callAttempts}) reached!`,
              data: null,
              error: "max attempts",
            } as TResultData;
          }

          // didn't work, wait and repeat
          this.log().info(
            `ws://${this.id}?${uri}: waiting (${this.delayCallAttempts} ms) Attempt: [${currentAttempt}/${this.callAttempts}]`,
            ""
          );
          await delay(this.delayCallAttempts);
          return callRequest(_uri, _args, currentAttempt + 1, _timeout);
        }
      };
      this.log().debugInterface(uri, args as unknown as JSONObject, "request", this.id);
      const result = await callRequest(uri, args, undefined, timeout);
      unlock();
      // const result = await this.connection.call(uri, args);
      this.currentRequestRunningList.delete(requestId);
      if (this.currentRequestRunningList.size === 0) {
        emitCustomEvent(EVENT_PROVIDER_ACTIVITY, new EventProviderActivity(this, false, ""));
      }
      this.log().debugInterface(uri, result, "reply", this.id);
      return result;
    };

  private onCloseConnection: (reason: string, details: string) => void = (_reason, details) => {
    this.stopDelayTimer();

    if (this.connectionState !== ConnectionState.STATES.STARTING) {
      this.setConnectionState(ConnectionState.STATES.CLOSED, details);
      emitCustomEvent(EVENT_PROVIDER_ACTIVITY, new EventProviderActivity(this, false, ""));
    }
    // clear all activities
    this.currentRequestList.clear();
    this.executablesCache.clear();
  };

  private onOpenConnection: () => void = () => {
    // connected state is set after all remote connections are registered
    this.daemon = false;
    this.discovery = false;
    this.setConnectionState(ConnectionState.STATES.SERVER_CONNECTED, "");
  };

  /*
  Prevents multiple calls to the same [request]
  Return true when [request has been already locked]
  */
  private lockRequest: (request: string) => Promise<boolean> = async (request) => {
    if (this.currentRequestList.has(request)) {
      this.log().debug(`[${this.id}]: Wait 1 sec for release request to: [${request}]`, "");
      // TODO: wait until release?
      await delay(1000);
      if (this.currentRequestList.has(request)) {
        this.log().debug(`[${this.id}]: Ignoring request to: [${request}]`, "");
        return Promise.resolve(true);
      }
    }
    this.currentRequestList.add(request);
    return Promise.resolve(false);
  };

  /*
  Remove lock for a given [request]
  */
  private unlockRequest: (request: string) => void = (request) => {
    this.currentRequestList.delete(request);
  };
}
