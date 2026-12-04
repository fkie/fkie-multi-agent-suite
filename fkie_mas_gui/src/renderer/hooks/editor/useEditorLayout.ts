import { useEffect, useRef, useState } from "react";

import { useAppState } from "../useAppState";
import { useSetting } from "../useSetting";

export function useEditorLayout() {
  const panelRef = useRef<HTMLDivElement>(null);

  const [fontSize] = useSetting<number>("fontSize");
  const [panelSize, setPanelSize] = useState<DOMRect>();

  const [sideBarWidth, setSideBarWidth] = useState(fontSize * 20);
  const [sideBarMinSize, setSideBarMinSize] = useState(fontSize * 2);

  const [editorWidth, setEditorWidth] = useState(0);
  const [editorHeight, setEditorHeight] = useState(0);

  const toolbarRef = useRef<HTMLDivElement>(null);
  const alertRef = useRef<HTMLDivElement>(null);
  const { value: savedSideBarUserWidth, set: setSavedSideBarUserWidth } = useAppState<number>(
    "editor",
    "sidebar-width",
    fontSize * 20,
    {
      version: 1,
      migrateFrom: {
        localStorageKey: "Editor:sideBarWidth",
      },
    }
  );

  useEffect(() => {
    setSideBarMinSize(fontSize * 2 + 2);
    setSideBarWidth(fontSize * 2 + 2);
  }, [fontSize]);

  useEffect(() => {
    const panel = panelRef.current;
    if (!panel) return;

    // Local observer: no need to keep it in a ref
    const observer = new ResizeObserver(() => {
      const rect = panel.getBoundingClientRect();
      setPanelSize(rect);
      setEditorWidth(rect.width - sideBarWidth);
      setEditorHeight(rect.height);
    });

    observer.observe(panel);

    return () => observer.disconnect();
  }, [sideBarWidth]);

  useEffect(() => {
    if (!panelSize) return;
    const infoHeight: number = toolbarRef.current ? toolbarRef.current?.getBoundingClientRect().height : 0;
    const alertHeight: number = alertRef.current ? alertRef.current?.getBoundingClientRect().height : 0;
    setEditorHeight(panelSize.height - infoHeight - alertHeight);
    setEditorWidth(panelSize.width - sideBarWidth);
  }, [sideBarWidth, panelSize]);

  return {
    panelRef,
    toolbarRef,
    alertRef,

    panelSize,
    fontSize,

    sideBarWidth,
    setSideBarWidth,
    sideBarMinSize,
    setSideBarMinSize,

    editorWidth,
    setEditorWidth,
    editorHeight,

    savedSideBarUserWidth,
    setSavedSideBarUserWidth,
  };
}
