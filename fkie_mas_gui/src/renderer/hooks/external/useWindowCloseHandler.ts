import { useEffect } from "react";
import { useAlwaysCurrentRef } from "../useAlwaysCurrentRef";

export interface ICloseManager {
  onClose(callback: (id: string) => void | Promise<void>): () => void;
  close(id: string): void;
}

export function useWindowCloseHandler(
  manager: ICloseManager | undefined,
  beforeClose?: () => Promise<void> | void
): void {
  // always the latest callback, so no stale closure
  const beforeCloseRef = useAlwaysCurrentRef(beforeClose);

  // biome-ignore lint/correctness/useExhaustiveDependencies: registered once per manager, callback is read via always-current ref
  useEffect(() => {
    const runBeforeClose = async (): Promise<void> => {
      try {
        await beforeCloseRef.current?.();
      } catch (error) {
        console.error("Failed before closing window:", error);
      }
    };

    if (manager) {
      // Electron: the main process asks to close the window
      const unsubscribe = manager.onClose(async (id: string) => {
        await runBeforeClose();
        // always close the window, even if the cleanup failed
        manager.close(id);
      });
      return (): void => unsubscribe();
    }

    // Browser: on tab close
    const handler = (): void => {
      runBeforeClose();
    };
    window.addEventListener("beforeunload", handler);
    return (): void => window.removeEventListener("beforeunload", handler);
  }, [manager]);
}
