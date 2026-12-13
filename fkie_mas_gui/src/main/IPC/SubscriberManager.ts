import subIcon from "@public/google_chat_bubble.png?asset";
import { ipcMain } from "electron";
import { SubscriberManagerEvents, TSubscriberConfig, TSubscriberManager } from "@/types";
import { openUrl } from ".";
import ChildWindowManager from "./ChildWindowManager";

/**
 * Class SubscriberManager: handle communication with external echo window
 */

export default class SubscriberManager extends ChildWindowManager implements Omit<TSubscriberManager, "onClose"> {
  protected readonly events = {
    has: SubscriberManagerEvents.has,
    close: SubscriberManagerEvents.close,
    onClose: SubscriberManagerEvents.onClose,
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
