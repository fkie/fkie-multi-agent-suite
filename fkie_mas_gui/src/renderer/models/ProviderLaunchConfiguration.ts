import { parse } from "shell-quote";

import { JSONObject, TEnvEntry, TResult } from "@/types";
import { envEntryToStr, toEnvEntry } from "@/types/TEnvEntry";
import { generateUniqueId } from "../utils";

export const RMW_SELECTIONS = [
  "RMW_IMPLEMENTATION",
  "rmw_connextdds",
  "rmw_cyclonedds_cpp",
  "rmw_fastrtps_cpp",
  "rmw_zenoh_cpp",
] as const;

export const WS_SELECTIONS = [
  "",
  "~/ros/install/setup.bash",
  "/opt/ros/jazzy/setup.bash",
  "/opt/ros/lyrical/setup.bash",
  "/opt/ros/default/setup.bash",
] as const;

export const ZENOH_SELECTIONS = [
  "",
  `ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/0.0.0.0:7447"]'`,
  "multicast",
] as const;
export const ZENOH_DAEMON_SELECTIONS = [
  "",
  `ZENOH_CONFIG_OVERRIDE='mode="router";connect/endpoints=["tcp/0.0.0.0:7447"]'`,
] as const;

export const CYCLONE_SELECTIONS = ["from file", "env"] as const;
export const CYCLONE_MAX_PARTICIPANTS = ["default", "100", "80", "32"] as const;
export const CYCLONE_ALLOW_MULTICAST = ["default", "false", "spdp", "asm", "ssm", "true"] as const;

export type WsSelection = (typeof WS_SELECTIONS)[number];
export type RmwSelection = (typeof RMW_SELECTIONS)[number];
export type ZenohEnvSelection = (typeof ZENOH_SELECTIONS)[number] | string;
export type ZenohDaemonEnvSelection = (typeof ZENOH_DAEMON_SELECTIONS)[number] | string;
export type CycloneEnvSelection = (typeof CYCLONE_SELECTIONS)[number] | string;
export type CycloneMaxParticipants = (typeof CYCLONE_MAX_PARTICIPANTS)[number] | string;
export type CycloneAllowMulticast = (typeof CYCLONE_ALLOW_MULTICAST)[number];

export type TProviderLaunchParams = {
  id: string;

  name: string | undefined;

  /** Name of the provider, usually set after the provider was launched. */
  providerName: string | undefined;

  providerId: string | undefined;

  host: string;

  /** If zero the port is depending on ROS version. */
  port: number;

  /** Currently support websocket */
  type: string;

  /** Use secure connection */
  useSSL: boolean;

  /** ROS version as string of {'1', '2'} */
  rosVersion: string;

  domainId: number;

  networkId?: number; // deprecated

  workspace: WsSelection;

  rmw: {
    current: RmwSelection;
    selected: RmwSelection;
    cyclone: {
      overrideEnv: string;
      maxParticipants: string;
      allowMulticast: CycloneAllowMulticast;
    };
    zenoh: {
      overrideEnv: string;
      remoteHosts: string[];
      startDaemon: boolean;
      overrideDaemonEnv: string;
    };
    fastrtps: {
      overrideEnv: string;
    };
    connext: {
      overrideEnv: string;
    };
  };

  daemon: {
    enable: boolean;
    loadLaunch?: string;
    startLaunch?: string;
  };

  discovery: {
    enable: boolean;
    group?: string;
    heartbeatHz?: number;
    robotHosts?: string[];
    respawn: boolean;
  };

  sync: {
    enable: boolean;
    doNotSync: string[];
    syncTopics: string[];
  };

  terminal: {
    enable: boolean;
    port?: number;
    path?: string;
  };

  force: {
    stop: boolean;
    start: boolean;
  };

  /** Try to connect on start. */
  autoConnect: boolean;

  /** Start system nodes on failed connection */
  autostart: boolean;

  ros1MasterUri: {
    enable: boolean;
    uri: string;
  };

  respawn: boolean;
};

export const envFromSystemEnv: (env: JSONObject) => TEnvEntry[] = (env) => {
  const result: TEnvEntry[] = [];
  if (env.ROS_DOMAIN_ID) {
    result.push({ name: "ROS_DOMAIN_ID", value: `${env.ROS_DOMAIN_ID}` });
  }
  if (env.RMW_IMPLEMENTATION) {
    result.push({ name: "RMW_IMPLEMENTATION", value: `${env.RMW_IMPLEMENTATION}` });
    if (env.RMW_IMPLEMENTATION === "rmw_zenoh_cpp") {
      for (const envVar of Object.keys(env)) {
        if (envVar.startsWith("ZENOH_")) {
          result.push({ name: envVar, value: `${env[envVar]}` });
        }
      }
    }
    if (env.RMW_IMPLEMENTATION === "rmw_cyclonedds_cpp") {
      for (const envVar of Object.keys(env)) {
        if (envVar.startsWith("CYCLONEDDS_")) {
          result.push({ name: envVar, value: `${env[envVar]}` });
        }
      }
    }
    if (env.RMW_IMPLEMENTATION === "rmw_fastrtps_cpp") {
      for (const envVar of Object.keys(env)) {
        if (envVar.startsWith("FASTDDS_") || envVar.startsWith("RMW_FASTRTPS_")) {
          result.push({ name: envVar, value: `${env[envVar]}` });
        }
      }
    }
  }
  return result;
};

/**
 * ProviderLaunchConfiguration models launch configuration to start ROS system nodes
 */
export default class ProviderLaunchConfiguration {
  params: TProviderLaunchParams;

  constructor(
    params: TProviderLaunchParams = {
      id: generateUniqueId(),
      name: undefined,
      providerName: undefined,
      providerId: undefined,
      host: "localhost",
      port: 0,
      domainId: -1,
      type: "websocket",
      useSSL: false,
      rosVersion: "2",
      workspace: "",
      rmw: {
        current: "RMW_IMPLEMENTATION",
        selected: "RMW_IMPLEMENTATION",
        cyclone: {
          overrideEnv: "env",
          maxParticipants: "100",
          allowMulticast: "spdp",
        },
        zenoh: {
          overrideEnv: "",
          remoteHosts: [],
          startDaemon: true,
          overrideDaemonEnv: "",
        },
        fastrtps: {
          overrideEnv: "",
        },
        connext: {
          overrideEnv: "",
        },
      },
      daemon: { enable: true },
      discovery: { enable: true, robotHosts: [], heartbeatHz: 0.5, respawn: false },
      sync: { enable: false, doNotSync: [], syncTopics: [] },
      terminal: { enable: true, path: "ttyd", port: 8681 },
      force: { stop: false, start: false },
      autoConnect: true,
      autostart: false,
      ros1MasterUri: { enable: false, uri: "default" },
      respawn: false,
    }
  ) {
    this.params = params;
  }

  name: () => string = () => {
    return this.params.providerName ? this.params.providerName : this.params.host;
  };

  public terminalStartCmd(): TResult {
    const portNumber = this.params.terminal.port || 8681;
    const ttydPath = this.params.terminal.path || "ttyd";
    const ttydCmd = `${ttydPath} --writable --port ${portNumber} bash`;
    const sourceWs = this.params.workspace ? `source ${this.params.workspace} && ` : "";
    let cmd = "";
    if (this.params.rosVersion === "1") {
      cmd = `${sourceWs}rosrun fkie_mas_daemon mas-remote-node.py --respawn --name=ttyd-${portNumber} --command=${ttydCmd} --pre_check_binary=true;`;
    } else if (this.params.rosVersion === "2") {
      cmd = `${sourceWs}ros2 run fkie_mas_daemon mas-remote-node.py --respawn --name=ttyd-${portNumber} --command=${ttydCmd} --pre_check_binary=true;`;
    } else {
      return {
        result: false,
        message: "Could not start [ttyd], ROS is not available",
      } as TResult;
    }
    return { result: true, message: cmd } as TResult;
  }

  public toRos1MasterUriPrefix(ros1MasterUri: { enable: boolean; uri: string }): string {
    let rosMasterUriPrefix = "";
    if (ros1MasterUri?.enable && ros1MasterUri.uri.length > 0 && ros1MasterUri.uri !== "default") {
      rosMasterUriPrefix = `ROS_MASTER_URI=${ros1MasterUri.uri.replace("{HOST}", this.params.host)} `;
    }
    return rosMasterUriPrefix;
  }

  /** Generate start command for a master discovery node */
  public masterDiscoveryStartCmd(): TResult {
    // Spawn a new Node Manager Master sync node
    const sourceWs = this.params.workspace ? `source ${this.params.workspace} && ` : "";
    const hostSuffix = "{HOST}";
    let dName = this.params.rosVersion === "2" ? `discovery_${hostSuffix}` : "mas_discovery";
    if (this.params.rosVersion === "2") {
      if (!dName.startsWith("_")) {
        dName = `_${dName}`;
      }
    }
    // uses ROS1 method
    let cmdMasterDiscovery: string | null = null;
    const namespace = this.params.rosVersion === "2" ? "/mas" : "";
    const nameArg = `--name=${namespace}/${dName}`;

    const forceArg = this.params.force.start ? "--force " : "";
    if (this.params.rosVersion === "1") {
      const ros1MasterUriPrefix = this.toRos1MasterUriPrefix(this.params.ros1MasterUri);
      // domainId shift the default multicast port (11511)
      const dPort = `${11511 + this.params.domainId || 0}`;
      const dGroup = this.params.discovery.group || "226.0.0.0";
      const dHeartbeat = this.params.discovery.heartbeatHz;
      const dRobotHosts = this.params.discovery.robotHosts ? `_robot_hosts:=[${this.params.discovery.robotHosts}]` : "";
      cmdMasterDiscovery = `${sourceWs}${ros1MasterUriPrefix}${this.domainPrefix()} rosrun fkie_mas_daemon mas-remote-node.py ${
        this.params.respawn ? "--respawn" : ""
      } ${forceArg}${nameArg} --set_name=false --node_type=mas-discovery --package=fkie_mas_discovery _mcast_port:=${dPort} _mcast_group:=${dGroup} ${dRobotHosts} _heartbeat_hz:=${dHeartbeat}`;
    } else if (this.params.rosVersion === "2") {
      cmdMasterDiscovery = `${sourceWs}${this.getEnvPrefix()}ros2 run fkie_mas_daemon mas-remote-node.py ${
        this.params.respawn || this.params.discovery.respawn ? "--respawn" : ""
      } ${forceArg}${nameArg} --set_name=false --node_type=mas-discovery --package=fkie_mas_discovery`;
    } else {
      return {
        result: false,
        message: "Could not start [mas_discovery], ROS is not available",
      } as TResult;
    }

    // combine commands and execute
    const cmd = `${cmdMasterDiscovery}`;
    return { result: true, message: cmd } as TResult;
  }

  public fixStringArray(val: string | number | boolean | string[]): string | number | boolean | string[] {
    if (Array.isArray(val)) {
      return val.map((v) => `'${v}'`).join();
    }
    return val;
  }

  /** Generate start command for a master sync node */
  public masterSyncStartCmd(): TResult {
    if (this.params.rosVersion === "1") {
      const sourceWs = this.params.workspace ? `source ${this.params.workspace} && ` : "";
      // Spawn a new Node Manager Master sync node
      const dName = "mas_sync";
      // uses ROS1 method
      const namespace = "";
      const nameArg = `--name=${namespace}/${dName}`;
      const doNotSyncParam =
        this.params.sync.doNotSync && this.params.sync.doNotSync?.length > 0
          ? `_do_not_sync:=[${this.fixStringArray(this.params.sync.doNotSync)?.toString()}]`
          : " ";
      const syncTopicsParam =
        this.params.sync.syncTopics && this.params.sync.syncTopics?.length > 0
          ? `_sync_topics:=[${this.fixStringArray(this.params.sync.syncTopics)?.toString()}]`
          : " ";
      let cmdMasterSync = "";
      const forceArg = this.params.force.start ? "--force " : "";
      const ros1MasterUriPrefix = this.toRos1MasterUriPrefix(this.params.ros1MasterUri);
      cmdMasterSync = `${ros1MasterUriPrefix}${this.domainPrefix()} rosrun fkie_mas_daemon mas-remote-node.py  ${
        this.params.respawn ? "--respawn" : ""
      } ${forceArg}${nameArg} --set_name=false --node_type=mas-sync --package=fkie_mas_sync ${doNotSyncParam} ${syncTopicsParam}`;
      // combine commands and execute
      const cmd = `${sourceWs}${cmdMasterSync}`;
      return { result: true, message: cmd } as TResult;
    }
    return {
      result: false,
      message: "Could not start [mas_sync], It is available only for ROS1",
    } as TResult;
  }

  /** Generate start command for a Daemon Node */
  public daemonStartCmd(): TResult {
    const sourceWs = this.params.workspace ? `source ${this.params.workspace} && ` : "";
    const hostSuffix = "{HOST}";
    let dName = this.params.rosVersion === "2" ? `daemon_${hostSuffix}` : "mas_daemon";
    if (this.params.rosVersion === "2") {
      if (!dName.startsWith("_")) {
        dName = `_${dName}`;
      }
    }
    let daemonType = "mas-daemon";
    const namespace = this.params.rosVersion === "2" ? "/mas" : "";
    const nameArg = `--name=${namespace}/${dName}`;
    if (this.params.rosVersion === "2") {
      daemonType = "mas-daemon";
    }
    const forceArg = this.params.force.start ? "--force " : "";
    // uses ROS1 method
    let cmdDaemon = `fkie_mas_daemon mas-remote-node.py ${
      this.params.respawn ? "--respawn" : ""
    } ${forceArg}${nameArg} --set_name=false --node_type=${daemonType} --package=fkie_mas_daemon`;

    if (this.params.rosVersion === "1") {
      const ros1MasterUriPrefix = this.toRos1MasterUriPrefix(this.params.ros1MasterUri);
      cmdDaemon = `${sourceWs}${ros1MasterUriPrefix}${this.domainPrefix()} rosrun ${cmdDaemon}`;
    } else if (this.params.rosVersion === "2") {
      const portStr = this.params.port > 0 ? ` --port ${this.params.port}` : "";
      const loadLaunch = this.params.daemon.loadLaunch ? `  -l ${this.params.daemon.loadLaunch}` : "";
      const startLaunch = this.params.daemon.startLaunch ? `  -a ${this.params.daemon.startLaunch}` : "";
      cmdDaemon = `${sourceWs}${this.getEnvPrefix()}ros2 run ${cmdDaemon}${portStr}${startLaunch ? startLaunch : loadLaunch}; `;
    } else {
      return {
        result: false,
        message: "Could not start [mas-daemon], ROS is not available",
      } as TResult;
    }
    return { result: true, message: cmdDaemon } as TResult;
  }

  /** Generate start command for a Zenoh daemon */
  public getZenohDaemonCmd(): TResult {
    if (this.params.rmw.current !== "rmw_zenoh_cpp") {
      return { result: false, message: "" };
    }
    if (!this.params.rmw.zenoh.startDaemon) {
      return { result: false, message: "" };
    }
    const sourceWs = this.params.workspace ? `source ${this.params.workspace} && ` : "";
    const env = this.getZenohRouterOverride();
    const cmd = `${sourceWs}${env} ros2 run fkie_mas_daemon mas-remote-node.py --name='zenoh-daemon' --command='ros2 run rmw_zenoh_cpp rmw_zenohd'`;
    return { result: true, message: cmd } as TResult;
  }

  /** Generate start command for a Dynamic Reconfigure Node */
  public dynamicReconfigureClientCmd(nodeName: string, ros1MasterUri: string): TResult {
    const sourceWs = this.params.workspace ? `source ${this.params.workspace} && ` : "";
    const nameArg = `--name=/dynamic_reconfigure${nodeName}`;
    const envArg = `ROS_MASTER_URI=${ros1MasterUri}`;
    const cmd = `${sourceWs}${envArg}${this.domainPrefix()} rosrun fkie_mas_daemon mas-remote-node.py ${nameArg} --node_type=dynamic-reconfigure.py --package=fkie_mas_daemon ${nodeName} `;
    return { result: true, message: cmd } as TResult;
  }

  public getEnvPrefix() {
    const prefix = this.getEnv()
      .map((entry) => envEntryToStr(entry))
      .join(" ");
    if (!prefix) return "";
    return `${prefix} `;
  }

  splitEnv(envStr: string) {
    // Parse the string into shell-style tokens (respects quotes, spaces, etc.)
    const tokens = parse(envStr).filter((t) => typeof t === "string") as string[];

    // Helper: quote a value safely for Bash using single quotes
    function bashQuote(value: string): string {
      // In Bash, inside single quotes you cannot escape directly,
      // so we close the quote, add an escaped single quote, and reopen it: '\''.
      if (/[\s="]/.test(value)) return `'${value.replace(/'/g, `'\\''`)}'`;
      return value;
    }

    const exportLines = tokens
      .filter((kv) => kv.includes("="))
      .map((kv) => {
        const [name, ...rest] = kv.split("=");
        // Join the rest back in case the value also contains '='
        const value = rest.join("=");
        const result = `${name}=${bashQuote(value)}`;
        return result;
      });
    return exportLines;
  }

  public getEnv() {
    const result: TEnvEntry[] = [toEnvEntry(this.domainPrefix()), toEnvEntry(this.rmwPrefix())];
    if (this.params.rmw.current === "rmw_zenoh_cpp") {
      if (this.params.rmw.zenoh.overrideEnv === "multicast") {
        result.push(toEnvEntry(this.getZenohRouterCheck()));
        result.push(toEnvEntry(this.getZenohMulticast()));
      } else if (this.params.rmw.zenoh.overrideEnv === "remote") {
        result.push(toEnvEntry(this.getZenohNodeOverride()));
      } else if (this.params.rmw.zenoh.overrideEnv === "local") {
        result.push(toEnvEntry(this.getZenohNodeOverride()));
      } else {
        for (const token of this.splitEnv(this.params.rmw.zenoh.overrideEnv)) {
          result.push(toEnvEntry(token));
        }
      }
    }
    if (this.params.rmw.current === "rmw_cyclonedds_cpp") {
      if (!this.params.rmw.cyclone) {
        this.params.rmw.cyclone = {
          overrideEnv: "env",
          maxParticipants: "100",
          allowMulticast: "spdp",
        };
      }
      if (this.params.rmw.cyclone.overrideEnv === "from file") {
        result.push({ name: "CYCLONEDDS_URI", value: "file://$HOME/cyclonedds.xml" });
      }
      if (this.params.rmw.cyclone.overrideEnv === "env") {
        const cycloneEnv = this.getCycloneEnv();
        if (cycloneEnv) {
          result.push(...cycloneEnv);
        }
      }
      for (const token of this.splitEnv(this.params.rmw.cyclone.overrideEnv)) {
        result.push(toEnvEntry(token));
      }
    }
    if (this.params.rmw.current === "rmw_fastrtps_cpp") {
      for (const token of this.splitEnv(this.params.rmw.fastrtps.overrideEnv)) {
        result.push(toEnvEntry(token));
      }
    }
    if (this.params.rmw.current === "rmw_connextdds") {
      for (const token of this.splitEnv(this.params.rmw.connext.overrideEnv)) {
        result.push(toEnvEntry(token));
      }
    }
    return result.filter((entry) => !!entry);
  }

  public domainPrefix(): string {
    if (this.params.domainId >= 0) {
      return `ROS_DOMAIN_ID=${this.params.domainId}`;
    }
    return "";
  }

  public rmwPrefix(): string {
    if (this.params.rmw.selected !== "RMW_IMPLEMENTATION") {
      return `RMW_IMPLEMENTATION=${this.params.rmw.selected}`;
    }
    return "";
  }

  public getZenohRouterCheck(): string {
    if (this.params.rmw.current !== "rmw_zenoh_cpp") return "";
    return "ZENOH_ROUTER_CHECK_ATTEMPTS=-1";
  }

  public getZenohMulticast(): string {
    if (this.params.rmw.current !== "rmw_zenoh_cpp") return "";

    const zenohPort = 7448 + this.params.domainId || 0;
    let envParam = "";
    const ZENOH_CONFIG_OVERRIDE =
      // biome-ignore lint/suspicious/noTemplateCurlyInString: same template as for typescript
      'listen/endpoints=["tcp/0.0.0.0:0"];routing/peer/mode="linkstate";scouting/multicast/enabled=true;scouting/multicast/address="224.0.0.224:${ZENOH_PORT}";scouting/multicast/listen=true';
    // biome-ignore lint/suspicious/noTemplateCurlyInString: same template as for typescript
    envParam = `ZENOH_CONFIG_OVERRIDE=${ZENOH_CONFIG_OVERRIDE.replace("${ZENOH_PORT}", `${zenohPort}`)}`;
    return envParam;
  }

  public getZenohRouterOverride(): string {
    const { current, zenoh } = this.params.rmw;

    // Return empty if Zenoh is not used or no remote hosts are configured
    if (current !== "rmw_zenoh_cpp") return "";
    return zenoh.overrideDaemonEnv;
  }

  public getZenohNodeOverride(): string {
    if (this.params.rmw.current !== "rmw_zenoh_cpp") return "";
    return `ZENOH_CONFIG_OVERRIDE=mode="client";connect/endpoints=["tcp/0.0.0.0:7447"]`;
  }

  public getCycloneEnv(): TEnvEntry[] {
    if (this.params.rmw.current !== "rmw_cyclonedds_cpp") return [];
    if (this.params.rmw.cyclone.overrideEnv === "env") {
      let allowMulticast: string = "";
      if (this.params.rmw.cyclone.allowMulticast !== "default") {
        allowMulticast = `<General><AllowMulticast>${this.params.rmw.cyclone.allowMulticast}</AllowMulticast></General>`;
      }
      let maxParticipants: string = "";
      if (this.params.rmw.cyclone.maxParticipants !== "default") {
        maxParticipants = `<Discovery><MaxAutoParticipantIndex>${this.params.rmw.cyclone.maxParticipants}</MaxAutoParticipantIndex></Discovery>`;
      }
      if (allowMulticast || maxParticipants) {
        return [
          {
            name: "CYCLONEDDS_URI",
            value: `<CycloneDDS><Domain Id="any">${allowMulticast}${maxParticipants}</Domain></CycloneDDS>`,
          },
        ];
      }
    }
    return [];
  }
}
