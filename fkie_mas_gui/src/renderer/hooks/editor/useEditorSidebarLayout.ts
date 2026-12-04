import { RefObject, useEffect, useState } from "react";

import { useAppState } from "../useAppState";
import { useSetting } from "../useSetting";

interface UseEditorSidebarProps {
  // Same type as in EditorSidebar, the ref itself is never null
  panelRef: RefObject<HTMLDivElement | null>;
  sideBarWidth: number;
  enableExplorer: boolean;
  enableGlobalSearch: boolean;
}

export function useEditorSidebarLayout(props: UseEditorSidebarProps) {
  const { panelRef, sideBarWidth, enableExplorer, enableGlobalSearch } = props;

  const [fontSize] = useSetting<number>("fontSize");
  const { value: savedExplorerBarHeight, set: setSavedExplorerBarHeight } = useAppState<number>(
    "editor",
    "explorer-bar-height",
    fontSize * 20,
    {
      version: 1,
      // The storage key must stay unchanged to keep migrating old values
      migrateFrom: { localStorageKey: "Editor:explorerBarHight" },
    }
  );

  // Store only the height instead of a DOMRect snapshot
  const [panelHeight, setPanelHeight] = useState<number>(fontSize * 2);
  const [explorerBarHeight, _setExplorerBarHeight] = useState<number>(fontSize * 2);

  // Derived values: no extra state and no effects needed
  const explorerBarMinSize = fontSize * 2 + 2;
  const showExplorerName = enableExplorer && sideBarWidth > fontSize * 7;
  // Never negative, otherwise the container gets an invalid height
  const globalSearchHeight = Math.max(0, panelHeight - explorerBarHeight - fontSize * 2 - 8);

  const setExplorerBarHeight = (size: number): void => {
    if (size !== explorerBarHeight && size >= explorerBarMinSize && enableExplorer && enableGlobalSearch) {
      setSavedExplorerBarHeight(size);
    }
    _setExplorerBarHeight(size);
  };

  // biome-ignore lint/correctness/useExhaustiveDependencies: it is not a useCallback
  useEffect(() => {
    // Update the height of the split panel on the left side
    if (enableExplorer) {
      if (enableGlobalSearch) {
        setExplorerBarHeight(savedExplorerBarHeight);
      } else {
        setExplorerBarHeight(panelHeight - explorerBarMinSize);
      }
    } else {
      setExplorerBarHeight(explorerBarMinSize);
    }
    // savedExplorerBarHeight is intentionally not a dependency: it changes while
    // dragging the sash and would reset the height during the drag
  }, [enableExplorer, enableGlobalSearch, panelHeight, explorerBarMinSize]);

  useEffect(() => {
    const panel = panelRef.current;
    if (!panel) return;

    // Local observer: no ref needed. It fires once on observe(), so the initial height is set as well.
    const observer = new ResizeObserver(() => {
      setPanelHeight(panel.getBoundingClientRect().height);
    });
    observer.observe(panel);

    return () => observer.disconnect();
  }, [panelRef]);

  return {
    fontSize,
    explorerBarHeight,
    explorerBarMinSize,
    setExplorerBarHeight,
    globalSearchHeight,
    showExplorerName,
  };
}
