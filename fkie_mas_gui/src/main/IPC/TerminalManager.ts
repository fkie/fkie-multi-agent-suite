import ioIcon from "@public/google_terminal.png?asset";
import logIcon from "@public/google_text_snippet.png?asset";
import { ipcMain } from "electron";
import { TerminalManagerEvents } from "@/types";
import { TTerminalConfig, TTerminalManager } from "@/types/TerminalManager";
import { openUrl } from ".";
import ChildWindowManager from "./ChildWindowManager";
import { ROSInfo } from "./ROSInfo";

/**
 * Class TerminalManager: Allows to create terminal objects to interact with console
 */
export default class TerminalManager extends ChildWindowManager implements Omit<TTerminalManager, "onClose"> {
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
