import subIcon from "@public/google_chat_bubble.png?asset";
import { ipcMain } from "electron";
import { SubscriberCloseCallback, SubscriberManagerEvents, TSubscriberConfig, TSubscriberManager } from "@/types";
import { SubscriberUnsubscribe } from "@/types/SubscriberManager";
import { openUrl } from ".";
import ChildWindowManager from "./ChildWindowManager";

/**
 * Class SubscriberManager: handle communication with external echo window
 */
const NOOP_UNSUBSCRIBE: SubscriberUnsubscribe = () => {};

export default class SubscriberManager extends ChildWindowManager implements TSubscriberManager {
  protected readonly events = {
    has: SubscriberManagerEvents.has,
    close: SubscriberManagerEvents.close,
    onClose: SubscriberManagerEvents.onClose,
  };

  onClose: (callback: SubscriberCloseCallback) => SubscriberUnsubscribe = () => {
    // implemented in preload script
    return NOOP_UNSUBSCRIBE;
  };

  public registerHandlers(): void {
    this.registerCommonHandlers();
    ipcMain.handle(SubscriberManagerEvents.open, (_event: Electron.IpcMainInvokeEvent, props: TSubscriberConfig) => {
      return this.open(props);
    });
  }

  public open: (props: TSubscriberConfig) => Promise<string | null> = async (props) => {
    if (this.focusExisting(props.id)) return null;

    const window = this.createChildWindow(props.id, { stateName: "subscriber", icon: subIcon });
    openUrl(window, "subscriber", props);
    return null;
  };
}
