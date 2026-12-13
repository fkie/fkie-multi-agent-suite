import pubIcon from "@public/google_play_circle.png?asset";
import { ipcMain } from "electron";
import { PublishManagerEvents, TPublisherConfig, TPublishManager } from "@/types";
import { openUrl } from ".";
import ChildWindowManager from "./ChildWindowManager";

/**
 * Class PublishManager: handle communication with external publisher window
 */

export default class PublishManager extends ChildWindowManager implements Omit<TPublishManager, "onClose"> {
  protected readonly events = {
    has: PublishManagerEvents.has,
    close: PublishManagerEvents.close,
    onClose: PublishManagerEvents.onClose,
  };

  public registerHandlers(): void {
    this.registerCommonHandlers();
    ipcMain.handle(PublishManagerEvents.start, (_event: Electron.IpcMainInvokeEvent, props: TPublisherConfig) => {
      return this.start(props);
    });
  }

  public start: (props: TPublisherConfig) => Promise<string | null> = async (props) => {
    if (this.focusExisting(props.id)) return null;

    const window = this.createChildWindow(props.id, { stateName: "publisher", icon: pubIcon });
    openUrl(window, "publisher", props);
    return null;
  };
}
