import ioIcon from "@public/google_terminal.png?asset";
import logIcon from "@public/google_text_snippet.png?asset";
import { ipcMain } from "electron";
import { TerminalCloseCallback, TerminalManagerEvents, TTerminalManager } from "@/types";
import { TerminalUnsubscribe, TTerminalConfig } from "@/types/TerminalManager";
import { openUrl } from ".";
import ChildWindowManager from "./ChildWindowManager";
import { ROSInfo } from "./ROSInfo";

/**
 * Class TerminalManager: Allows to create terminal objects to interact with console
 */
const NOOP_UNSUBSCRIBE: TerminalUnsubscribe = () => {};

export default class TerminalManager extends ChildWindowManager implements TTerminalManager {
  rosInfo: ROSInfo;

  protected readonly events = {
    has: TerminalManagerEvents.has,
    close: TerminalManagerEvents.close,
    onClose: TerminalManagerEvents.onClose,
  };

  constructor() {
    super();
    this.rosInfo = new ROSInfo();
  }

  onClose: (callback: TerminalCloseCallback) => TerminalUnsubscribe = () => {
    // implemented in preload script
    return NOOP_UNSUBSCRIBE;
  };

  public registerHandlers(): void {
    this.registerCommonHandlers();
    ipcMain.handle(TerminalManagerEvents.open, (_event: Electron.IpcMainInvokeEvent, props: TTerminalConfig) => {
      return this.open(props);
    });
  }

  public open: (props: TTerminalConfig) => Promise<string | null> = async (props) => {
    if (this.focusExisting(props.id)) return null;

    const window = this.createChildWindow(props.id, {
      stateName: "terminal",
      icon: `${props.cmdType}` === "log" ? logIcon : ioIcon,
    });
    openUrl(window, "terminal", props);
    return null;
  };
}
