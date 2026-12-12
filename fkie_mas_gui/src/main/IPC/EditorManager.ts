import editorIcon from "@public/google_edit_document.png?asset";
import { ipcMain } from "electron";
import {
  EditorCloseCallback,
  EditorManagerEvents,
  FileRangeCallback,
  TEditorConfig,
  TEditorManager,
  TFileRange,
  TLaunchArg,
  TParameterRequest,
} from "@/types";
import { EditorUnsubscribe } from "@/types/EditorManager";
import { openUrl } from ".";
import ChildWindowManager, { TChildEntry } from "./ChildWindowManager";

type TEditor = TChildEntry & {
  changed: string[];
};

const NOOP_UNSUBSCRIBE: EditorUnsubscribe = () => {};

/**
 * Class EditorManager: handle communication with external editor
 */
export default class EditorManager extends ChildWindowManager<TEditor> implements TEditorManager {
  protected readonly events = {
    has: EditorManagerEvents.has,
    close: EditorManagerEvents.close,
    onClose: EditorManagerEvents.onClose,
  };

  public onFileRange: (callback: FileRangeCallback) => EditorUnsubscribe = () => {
    // implemented in preload script
    return NOOP_UNSUBSCRIBE;
  };
  public onClose: (callback: EditorCloseCallback) => EditorUnsubscribe = () => {
    // implemented in preload script
    return NOOP_UNSUBSCRIBE;
  };

  public registerHandlers(): void {
    this.registerCommonHandlers();
    ipcMain.handle(EditorManagerEvents.open, (_event: Electron.IpcMainInvokeEvent, props: TEditorConfig) => {
      return this.open(props);
    });
    ipcMain.handle(
      EditorManagerEvents.changed,
      (_event: Electron.IpcMainInvokeEvent, id: string, launchFile: string, changed: boolean) => {
        return this.changed(id, launchFile, changed);
      }
    );
    ipcMain.handle(
      EditorManagerEvents.emitFileRange,
      (
        _event: Electron.IpcMainInvokeEvent,
        id: string,
        launchFile: string,
        fileRange: TFileRange,
        launchArgs: TLaunchArg[],
        selectParameter?: TParameterRequest
      ) => {
        return this.emitFileRange(id, launchFile, fileRange, launchArgs, selectParameter);
      }
    );
  }

  private sendFileRange(
    editor: TEditor,
    id: string,
    path: string,
    fileRange: TFileRange | null | undefined,
    launchArgs: TLaunchArg[],
    selectParameter?: TParameterRequest
  ): void {
    editor.window.webContents.send(EditorManagerEvents.onFileRange, id, path, fileRange, launchArgs, selectParameter);
  }

  public emitFileRange: (
    id: string,
    path: string,
    fileRange: TFileRange | null,
    launchArgs: TLaunchArg[],
    selectParameter?: TParameterRequest
  ) => Promise<boolean> = async (id, path, fileRange, launchArgs, selectParameter) => {
    const editor = this.focusExisting(id);
    if (!editor) return false;
    this.sendFileRange(editor, id, path, fileRange, launchArgs, selectParameter);
    return true;
  };

  public changed: (id: string, path: string, changed: boolean) => Promise<boolean> = async (id, path, changed) => {
    const editor = this.instances.get(id);
    if (!editor) return false;
    const known = editor.changed.includes(path);
    if (known && !changed) {
      editor.changed = editor.changed.filter((item) => item !== path);
    } else if (!known && changed) {
      editor.changed.push(path);
    }
    return true;
  };

  public open: (props: TEditorConfig) => Promise<string | null> = async (props) => {
    const existing = this.focusExisting(props.id);
    if (existing) {
      this.sendFileRange(existing, props.id, props.path, props.fileRange, props.launchArgs, props.selectParameter);
      return null;
    }

    const editorWindow = this.createChildWindow(props.id, { stateName: "editor", icon: editorIcon }, { changed: [] });
    openUrl(editorWindow, "editor", props);
    return null;
  };
}
