import AccountTreeIcon from "@mui/icons-material/AccountTree";
import AppsIcon from "@mui/icons-material/Apps";
import FeaturedPlayListIcon from "@mui/icons-material/FeaturedPlayList";
import TopicIcon from "@mui/icons-material/Topic";
import { Box, Menu, MenuItem } from "@mui/material";
import * as FlexLayout from "flexlayout-react";
import { useCallback, useEffect, useMemo, useState } from "react";
import { useCustomEventListener } from "react-custom-events";

import {
  EVENT_CLOSE_COMPONENT,
  EVENT_OPEN_COMPONENT,
  EVENT_SELECT_TAB,
  EVENT_TOGGLE_COMPONENT,
  TEventId,
  TEventOpenComponent,
  TEventSelectTab,
} from "@/renderer/components/layout/events";
import { pAddTabStickyButton } from "@/renderer/components/layout/helpers";
import { contentToId, matchesContentId, TContentId } from "@/renderer/components/layout/LayoutTabConfig";
import { useDirtyEditorGuard } from "@/renderer/context/DirtyEditorGuard";
import { useNavigationContext } from "@/renderer/hooks/useNavigationContext";
import { usePersistentLayout } from "@/renderer/hooks/usePersistentLayout";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { DOMAIN_LAYOUT_COMPONENTS, LAYOUT_TABS } from "./LayoutDefines";
import { hasJsonNode, TJsonNode } from "./LayoutPersistance";
import { isMovableTab, TMovableTab, takeOutTab } from "./LayoutTabMove";
import {
  collapseBorderOnLastTab,
  deleteTabAndSelectNodes,
  ensureBorderTabVisible,
  resolveDockTarget,
  selectTabNoToggle,
} from "./LayoutTargets";
import { persistentPanelStore } from "./PersistentPanels";

/** Default layout of a domain sub-layout: one tabset plus bottom/right borders. */
function createDefaultDomainLayout(contentId: TContentId): FlexLayout.IJsonModel {
  return {
    global: {
      tabEnableRename: false,
      tabSetEnableSingleTabStretch: false,
      tabSetEnableTabStrip: true,
      tabSetEnableTabWrap: false,
      tabSetEnableMaximize: true,
    },
    borders: [
      { type: "border", location: "bottom", size: 300, selected: -1, enableAutoHide: true, children: [] },
      { type: "border", location: "right", size: 400, selected: -1, enableAutoHide: true, children: [] },
    ],
    layout: {
      type: "row",
      weight: 100,
      children: [
        {
          type: "tabset",
          weight: 100,
          children: [
            {
              id: `${LAYOUT_TABS.NODES}-${contentToId(contentId)}`,
              type: "tab",
              name: "Nodes",
              enableClose: false,
              component: LAYOUT_TABS.NODES,
              config: { contentId: contentId },
            },
          ],
        },
      ],
    },
  };
}

type DomainFlexLayoutProps = {
  storageKey: string;
  insideTabId?: string;
  contentId: TContentId;
  factory: (tabNode: FlexLayout.TabNode, contentId: TContentId) => React.JSX.Element;
  onRenderTab: (node: FlexLayout.TabNode, renderValues: FlexLayout.ITabRenderValues) => void;
  onCloseTab: (id: string) => void;
  onMoveTabOut: (tab: TMovableTab) => void;
};

export function DomainFlexLayout(props: DomainFlexLayoutProps): React.JSX.Element | null {
  const { contentId, storageKey, factory, onRenderTab, onCloseTab, onMoveTabOut } = props;
  const [tabMenu, setTabMenu] = useState<{ tabId: string; left: number; top: number } | null>(null);

  const rosCtx = useRosContext();
  const { registerLayoutModel, hasLayoutTab } = useNavigationContext();

  const nodesTabId = `${LAYOUT_TABS.NODES}-${contentToId(contentId)}`;
  const defaultLayout = useMemo(() => createDefaultDomainLayout(contentId), [contentId]);
  const { guardTabClose } = useDirtyEditorGuard();

  const keepDomainTab = useCallback((tab: TJsonNode): boolean => {
    return DOMAIN_LAYOUT_COMPONENTS.includes(tab.component ?? "");
  }, []);

  // the nodes tab is mandatory: fall back to the default layout if it got lost
  const repairDomainLayout = useCallback(
    (json: FlexLayout.IJsonModel): FlexLayout.IJsonModel => {
      return hasJsonNode(json.layout as TJsonNode, nodesTabId, "tab") ? json : structuredClone(defaultLayout);
    },
    [nodesTabId, defaultLayout]
  );

  const { model, saveLayout } = usePersistentLayout({
    stateKey: `${storageKey}-${contentToId(contentId)}`,
    defaultLayout,
    version: 2,
    migrateFromLocalStorageKey: `${storageKey}-${contentToId(contentId)}`,
    keepTab: keepDomainTab,
    repairLayout: repairDomainLayout,
  });

  const closeThisTab = useCallback(() => {
    console.log(`DomainFlexLayout: all providers for ${contentToId(contentId)} removed. Close this tab!`);
    onCloseTab(`${LAYOUT_TABS.DOMAIN}-${contentToId(contentId)}`);
  }, [contentId, onCloseTab]);

  useEffect(() => {
    // if no provider is available for this domain, close this tab
    for (const p of rosCtx.providers) {
      if (p.connection.domainId === contentId.domainId || p.id === contentId.providerId) return;
    }
    closeThisTab();
  }, [contentId, rosCtx.providers, closeThisTab]);

  // select the nodes tab when the contentId changes
  useEffect(() => {
    model?.doAction(FlexLayout.Actions.selectTab(nodesTabId));
  }, [model, nodesTabId]);

  useEffect(() => {
    if (!model) return undefined;
    return registerLayoutModel(`domain-${contentToId(contentId)}`, model);
  }, [model, contentId, registerLayoutModel]);

  const nodeFactory = useCallback(
    (tabNode: FlexLayout.TabNode): React.JSX.Element => factory(tabNode, contentId),
    [factory, contentId]
  );

  /** Adds a tab to the resolved tabset/border of this sub-layout. */
  const addTab = useCallback(
    (data: TEventOpenComponent): void => {
      if (!model) return;
      const target = resolveDockTarget(model, data.toNodeId, nodesTabId);
      if (!target) {
        console.warn(`DomainFlexLayout: no target found to add tab ${data.id}`);
        return;
      }
      const tab: FlexLayout.ITabAttributes = {
        id: data.id,
        type: "tab",
        name: data.title,
        component: data.component,
        enableClose: data.closable,
        enablePopout: false,
        config: data.config,
      };
      model.doAction(FlexLayout.Actions.addTab(tab, target.id, FlexLayout.DockLocation.CENTER, -1));
      if (target.isBorder) {
        ensureBorderTabVisible(model, target.location);
      }
    },
    [model, nodesTabId]
  );

  const deleteTab = useCallback(
    (tabId: string): void => {
      if (!model?.getNodeById(tabId)) return;
      if (!guardTabClose(model, tabId)) return;
      deleteTabAndSelectNodes(model, tabId, LAYOUT_TABS.NODES);
      persistentPanelStore.destroy(tabId);
    },
    [model, guardTabClose]
  );

  function onRenderTabSet(
    node: FlexLayout.TabSetNode | FlexLayout.BorderNode,
    renderValues: FlexLayout.ITabSetRenderValues
  ): void {
    if (!model) return;
    const hasNodesTab = node.getChildren().some((child) => child.getId() === nodesTabId);
    if (!hasNodesTab) return;

    const buttons: { id: string; title: string; component: string; icon: React.JSX.Element }[] = [
      {
        id: LAYOUT_TABS.TOPICS,
        title: "Topics",
        component: LAYOUT_TABS.TOPICS,
        icon: <TopicIcon sx={{ fontSize: "inherit" }} />,
      },
      {
        id: LAYOUT_TABS.SERVICES,
        title: "Services",
        component: LAYOUT_TABS.SERVICES,
        icon: <FeaturedPlayListIcon sx={{ fontSize: "inherit" }} />,
      },
      {
        id: LAYOUT_TABS.ACTIONS,
        title: "Actions",
        component: LAYOUT_TABS.ACTIONS,
        icon: <AccountTreeIcon sx={{ fontSize: "inherit" }} />,
      },
      {
        id: LAYOUT_TABS.APPS,
        title: "ROS Apps",
        component: LAYOUT_TABS.APPS,
        icon: <AppsIcon sx={{ fontSize: "inherit" }} />,
      },
    ];

    for (const btn of buttons) {
      pAddTabStickyButton({
        model: model,
        container: renderValues.stickyButtons,
        id: `${btn.id}-${contentToId(contentId)}`,
        title: btn.title,
        component: btn.component,
        setId: node.getId(),
        icon: btn.icon,
        config: { contentId: contentId, insideDomainLayout: true },
      });
    }
  }

  useCustomEventListener(EVENT_SELECT_TAB, (data: TEventSelectTab) => {
    // when the surrounding domain tab becomes active again, force a resize
    model?.doAction(FlexLayout.Actions.selectTab(data.tabId));
  });

  useCustomEventListener(
    EVENT_OPEN_COMPONENT,
    (data: TEventOpenComponent) => {
      if (!model || !data.config?.insideDomainLayout) return;
      if (!matchesContentId(data.config.contentId, contentId)) return;

      if (model.getNodeById(data.id)) {
        // do not use Actions.selectTab directly: it collapses an already selected border tab
        selectTabNoToggle(model, data.id);
        return;
      }
      // tab was moved to another layout (e.g. main) -> that layout handles the event
      if (hasLayoutTab(data.id)) return;
      addTab(data);
    },
    [model, contentId, addTab, hasLayoutTab]
  );

  useCustomEventListener(
    EVENT_TOGGLE_COMPONENT,
    (data: TEventOpenComponent) => {
      if (!model || !data.config?.insideDomainLayout) return;
      if (!matchesContentId(data.config.contentId, contentId)) return;

      const tab = model.getNodeById(data.id) as FlexLayout.TabNode | undefined;
      if (!tab) {
        // tab lives in another layout -> do not create a duplicate
        if (hasLayoutTab(data.id)) return;
        addTab(data);
        return;
      }
      if (!tab.isVisible()) {
        // do not use Actions.selectTab directly: it collapses an already selected border tab
        selectTabNoToggle(model, data.id);
        return;
      }
      deleteTab(data.id);
    },
    [model, contentId, addTab, deleteTab, hasLayoutTab]
  );

  /** Close tabs on signals from the tab itself (e.g. ctrl+d) */
  useCustomEventListener(
    EVENT_CLOSE_COMPONENT,
    (data: TEventId) => {
      deleteTab(data.id);
    },
    [deleteTab]
  );

  useEffect(() => {
    window.dispatchEvent(new Event("resize"));
  }, []);

  if (!model) return null;

  return (
    <Box sx={{ flex: 1, height: "100%", width: "100%", overflow: "hidden", position: "relative" }}>
      <FlexLayout.Layout
        model={model}
        factory={nodeFactory}
        onAction={(action: FlexLayout.Action) => {
          if (action.type === FlexLayout.Actions.DELETE_TAB) {
            if (!guardTabClose(model, action.data.node)) return undefined;
            collapseBorderOnLastTab(model, action.data.node);
            deleteTabAndSelectNodes(model, action.data.node, LAYOUT_TABS.NODES);
            persistentPanelStore.destroy(action.data.node);
            return undefined;
          }
          return action;
        }}
        onModelChange={(_model, _action) => {
          if (![FlexLayout.Actions.SELECT_TAB, FlexLayout.Actions.SET_ACTIVE_TABSET].includes(_action.type)) {
            saveLayout(_model);
          }
        }}
        onRenderTab={onRenderTab}
        onRenderTabSet={onRenderTabSet}
        onContextMenu={(node, event) => {
          if (node.getType() !== "tab" || !isMovableTab(node as FlexLayout.TabNode)) return;
          event.preventDefault();
          setTabMenu({ tabId: node.getId(), left: event.clientX, top: event.clientY });
        }}
        onAuxMouseClick={(node, event) => {
          // close tabs with middle mouse click
          if (
            event?.button === 1 &&
            node.getType() === "tab" &&
            (node as FlexLayout.TabSetNode | FlexLayout.TabNode).isEnableClose()
          ) {
            deleteTab(node.getId());
          }
        }}
      />
      <Menu
        open={!!tabMenu}
        onClose={() => setTabMenu(null)}
        anchorReference="anchorPosition"
        anchorPosition={tabMenu ? { top: tabMenu.top, left: tabMenu.left } : undefined}
      >
        <MenuItem
          onClick={() => {
            const tab = tabMenu ? takeOutTab(model, tabMenu.tabId) : undefined;
            setTabMenu(null);
            // keep contentId in the config so the tab can only return to this domain
            if (tab) onMoveTabOut({ ...tab, config: { ...tab.config, contentId: contentId } });
          }}
        >
          Move to main layout
        </MenuItem>
      </Menu>
    </Box>
  );
}
