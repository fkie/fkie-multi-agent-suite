import actionIcon from "@public/google_start.png?asset";
import serviceCallIcon from "@public/google_sync_alt.png?asset";
import introspectionIcon from "@public/google_troubleshoot.png?asset";
import { ipcMain } from "electron";
import { ServiceCloseCallback, ServiceManagerEvents, TServiceManager } from "@/types";
import { ServiceUnsubscribe, TServiceConfig } from "@/types/ServiceManager";
import { openUrl } from ".";
import ChildWindowManager from "./ChildWindowManager";

/**
 * Class ServiceManager: handle communication with external window
 */

const NOOP_UNSUBSCRIBE: ServiceUnsubscribe = () => {};

export default class ServiceManager extends ChildWindowManager implements TServiceManager {
  protected readonly events = {
    has: ServiceManagerEvents.has,
    close: ServiceManagerEvents.close,
    onClose: ServiceManagerEvents.onClose,
  };

  onClose: (callback: ServiceCloseCallback) => ServiceUnsubscribe = () => {
    // implemented in preload script
    return NOOP_UNSUBSCRIBE;
  };

  public registerHandlers(): void {
    this.registerCommonHandlers();
    ipcMain.handle(ServiceManagerEvents.start, (_event: Electron.IpcMainInvokeEvent, props: TServiceConfig) => {
      return this.start(props);
    });
  }

  public start: (props: TServiceConfig) => Promise<string | null> = async (props) => {
    if (this.focusExisting(props.id)) return null;

    let serviceIcon = actionIcon;
    if (props.htmlName === "serviceCaller") {
      serviceIcon = serviceCallIcon;
    } else if (props.htmlName === "serviceIntrospection" || props.htmlName === "actionIntrospection") {
      serviceIcon = introspectionIcon;
    }

    const window = this.createChildWindow(props.id, {
      stateName: props.htmlName,
      icon: serviceIcon,
    });
    openUrl(window, props.htmlName, props);
    return null;
  };
}
