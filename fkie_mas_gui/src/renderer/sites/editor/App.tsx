import {
  Alert,
  Button,
  Dialog,
  DialogActions,
  DialogContent,
  DialogContentText,
  DialogTitle,
  Stack,
} from "@mui/material";
import * as monaco from "monaco-editor";
import { useCallback, useState } from "react";
import { useCustomEventListener } from "react-custom-events";
import { parseJsonParam, useExternalProvider } from "@/renderer/hooks";
import { useMonacoInitContext } from "@/renderer/hooks/useMonacoInitContext";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { SaveResult } from "@/renderer/monaco/types";
import { TFileRange, TLaunchArg, TParameterRequest } from "@/types";
import { EVENT_CLOSE_COMPONENT } from "../../components/layout/events";
import DraggablePaper from "../../components/UI/DraggablePaper";
import { getBaseName, getFileName } from "../../models";
import FileEditorPanel from "../../pages/NodeManager/panels/FileEditorPanel";
import EditorProvider from "../../providers/EditorProvider";

export default function EditorApp(): React.JSX.Element {
  const rosCtx = useRosContext();
  const monacoInitCtx = useMonacoInitContext();
  const monacoCtx = monacoInitCtx.monacoCtx;
  const [dirtyModels, setDirtyModels] = useState<monaco.editor.ITextModel[]>([]);

  const { ready, connectingHost } = useExternalProvider({
    required: ["path", "rootLaunch"],
    parseExtra: (params, onError) => ({
      fileRange: parseJsonParam<TFileRange | null>(params.get("fileRange"), null, "fileRange", onError),
      launchArgs: parseJsonParam<TLaunchArg[]>(params.get("launchArgs"), [], "launchArgs", onError),
      topLevelLaunchArgs: parseJsonParam<TLaunchArg[]>(
        params.get("topLevelLaunchArgs"),
        [],
        "topLevelLaunchArgs",
        onError
      ),
      selectParameter: parseJsonParam<TParameterRequest | undefined>(
        params.get("selectParameter"),
        undefined,
        "selectParameter",
        onError
      ),
    }),
    title: ({ rootLaunch }) => `Editor - ${getFileName(rootLaunch)}`,
    createProvider: ({ logCtxRef, settingsCtxRef, host, port }) =>
      new EditorProvider(logCtxRef, settingsCtxRef, host, "", port, false),
    beforeInit: () => {
      rosCtx.setShowSnackbarReloadLaunchNotification(false);
      rosCtx.setShowSnackbarBinaryChangedNotification(false);
    },
  });

  useCustomEventListener(EVENT_CLOSE_COMPONENT, (data: { id: string }) => {
    const mTab = monacoCtx.getModifiedFilesByEditor(data.id);
    if (mTab.length > 0) {
      setDirtyModels(mTab);
      return;
    }
    window.editorManager?.close(data.id);
  });

  const saveAllDirty = useCallback(async () => {
    // save all files
    const results: SaveResult[] = await Promise.all(dirtyModels.map((model) => monacoCtx.saveFile(model)));

    // close editor if no errors
    const failed = results.some(({ editorIds = [], result }) => !result && editorIds.length > 0);
    if (ready && !failed) {
      window.editorManager?.close(ready.id);
    }

    setDirtyModels([]);
  }, [dirtyModels, ready, monacoCtx.saveFile]);

  return (
    <Stack sx={{ width: "100%", height: "100vh" }}>
      {connectingHost && (
        <Alert severity="info" style={{ minWidth: 0 }}>
          connecting to {connectingHost}
        </Alert>
      )}
      {ready && (
        <FileEditorPanel
          editorId={ready.id}
          provider={ready.provider}
          rootFilePath={ready.values.rootLaunch}
          currentFilePath={ready.values.path}
          fileRange={ready.extra.fileRange}
          launchArgs={ready.extra.launchArgs}
          topLevelLaunchArgs={ready.extra.topLevelLaunchArgs}
          selectParameter={ready.extra.selectParameter}
        />
      )}
      {ready && dirtyModels.length > 0 && (
        <Dialog
          open={dirtyModels.length > 0}
          onClose={() => setDirtyModels([])}
          fullWidth
          maxWidth="sm"
          PaperComponent={DraggablePaper}
          aria-labelledby="draggable-dialog-title"
        >
          <DialogTitle className="draggable-dialog-title" style={{ cursor: "move" }} id="draggable-dialog-title">
            Changed Files
          </DialogTitle>

          <DialogContent aria-label="list">
            {monacoCtx
              .modelRegistry()
              ?.getEditorsByModels(dirtyModels)
              .map((editorId) => {
                const models = monacoCtx.modelRegistry()?.getByEditor(editorId);
                return (
                  <DialogContentText key={editorId} id="alert-dialog-description">
                    {`There are ${models?.size} unsaved files in "${getBaseName(editorId)}" tab.`}
                  </DialogContentText>
                );
              })}
          </DialogContent>

          <DialogActions>
            <Button
              color="warning"
              onClick={() => {
                const editorIds = monacoCtx.modelRegistry()?.getEditorsByModels(dirtyModels);
                monacoCtx.closeEditors(editorIds);
                setDirtyModels([]);
                window.editorManager?.close(ready.id);
              }}
            >
              Don&apos;t save
            </Button>
            <Button color="primary" onClick={() => setDirtyModels([])}>
              Cancel
            </Button>
            <Button
              autoFocus
              color="primary"
              onClick={async () => {
                saveAllDirty();
              }}
            >
              Save all
            </Button>
          </DialogActions>
        </Dialog>
      )}
    </Stack>
  );
}
