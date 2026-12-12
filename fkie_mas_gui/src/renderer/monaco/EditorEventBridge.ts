import { emitCloseComponent, emitEditorSelectRange } from "@/renderer/components/layout/events";

export function setupEditorWindowBridge(): () => void {
  const unsubscribeFileRange = window.editorManager?.onFileRange(
    (editorId, filePath, fileRange, launchArgs, selectParameter) => {
      if (!fileRange && !selectParameter) return;

      emitEditorSelectRange({
        editorId: editorId,
        filePath: filePath,
        fileRange: fileRange,
        launchArgs: launchArgs,
        selectParameter: selectParameter,
      });
    }
  );

  const unsubscribeClose = window.editorManager?.onClose((editorId) => {
    emitCloseComponent({ id: editorId });
  });

  return (): void => {
    unsubscribeFileRange?.();
    unsubscribeClose?.();
  };
}
