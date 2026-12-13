import { ISettingsContext } from "@/lib/app-settings/renderer";
import { ILoggingActions } from "../context/LoggingContext";
import { URI } from "../models";
import ConnectionState from "./ConnectionState";
import Provider, { TConCallback } from "./Provider";

/**
 * Provider with reduced subscriptions to handle external terminal needs.
 */
export default class TerminalProvider extends Provider {
  /**
   * constructor that initializes a new instance of a provider object.
   *
   * @param host - IP address or hostname of a remote server on remote host.
   * @param rosVersion - ROS version as string of {'1', '2'}
   * @param port - Port of a remote server on remote host. If zero, it depends on the ros version.
   */
  constructor(
    logCtxRef: React.RefObject<ILoggingActions>,
    settingsCtxRef: React.RefObject<ISettingsContext>,
    host: string,
    rosVersion: string,
    port: number = 0,
    useSSL: boolean = false
  ) {
    super(logCtxRef, settingsCtxRef, host, rosVersion, port, 0, useSSL);
    this.className = "TerminalProvider";
  }

  public getCallbacks: () => TConCallback[] = () => {
    return [
      { uri: URI.ROS_NODES_CHANGED, callback: this.updateRosNodes },
      { uri: URI.ROS_SCREEN_LIST, callback: this.callbackScreensUpdate },
    ];
  };

  public updateDaemonInit: () => void = async () => {
    try {
      const dv = await this.getDaemonVersion();
      if (!this.isAvailable()) return;
      this.daemonVersion = dv;
      // screens must be known before the node list is merged and before CONNECTED is emitted
      await this.updateScreens();
      await this.updateRosNodes({}, false);
      this.setConnectionState(ConnectionState.STATES.CONNECTED, "");
    } catch (error) {
      this.setConnectionState(ConnectionState.STATES.ERRORED, `Daemon not reachable: ${error}`);
    }
  };
}
