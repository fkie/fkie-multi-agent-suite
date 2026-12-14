import { useLoggingActions, useLoggingState } from "@app-logger/renderer";
import { useAppStateNamespace, useSetting } from "@app-settings/renderer";
import AccountTreeIcon from "@mui/icons-material/AccountTree";
import AppsIcon from "@mui/icons-material/Apps";
import BorderColorIcon from "@mui/icons-material/BorderColor";
import ChatBubbleOutlineOutlinedIcon from "@mui/icons-material/ChatBubbleOutlineOutlined";
import CloseIcon from "@mui/icons-material/Close";
import DesktopWindowsIcon from "@mui/icons-material/DesktopWindows";
import DesktopWindowsOutlinedIcon from "@mui/icons-material/DesktopWindowsOutlined";
import DomainIcon from "@mui/icons-material/Domain";
import DvrIcon from "@mui/icons-material/Dvr";
import FeaturedPlayListIcon from "@mui/icons-material/FeaturedPlayList";
import InfoOutlinedIcon from "@mui/icons-material/InfoOutlined";
import LaunchIcon from "@mui/icons-material/Launch";
import PlayCircleOutlinedIcon from "@mui/icons-material/PlayCircleOutlined";
import SettingsIcon from "@mui/icons-material/Settings";
import SettingsInputCompositeOutlinedIcon from "@mui/icons-material/SettingsInputCompositeOutlined";
import StartIcon from "@mui/icons-material/Start";
import SyncAltOutlinedIcon from "@mui/icons-material/SyncAltOutlined";
import TerminalIcon from "@mui/icons-material/Terminal";
import TopicIcon from "@mui/icons-material/Topic";
import TroubleshootIcon from "@mui/icons-material/Troubleshoot";
import TuneIcon from "@mui/icons-material/Tune";
import WysiwygIcon from "@mui/icons-material/Wysiwyg";
import { Badge, Button, IconButton, Menu, MenuItem, Stack, Tooltip, Typography } from "@mui/material";
import { useTheme } from "@mui/material/styles";
import {
  Action,
  Actions,
  BorderNode,
  DockLocation,
  IJsonModel,
  ITabAttributes,
  ITabRenderValues,
  ITabSetRenderValues,
  Layout,
  Model,
  TabNode,
  TabSetNode,
} from "flexlayout-react";
import React, { useCallback, useContext, useEffect, useMemo, useRef, useState } from "react";
import { useCustomEventListener } from "react-custom-events";
import semver from "semver";
// import ExternalAppsModal from "@/renderer/components/ExternalAppsModal/ExternalAppsModal";
import { LAYOUT_TAB_LIST, LAYOUT_TAB_SETS, LAYOUT_TABS } from "@/renderer/components/layout";
import { DomainFlexLayout } from "@/renderer/components/layout/DomainFlexLayout";
import {
  EVENT_CLOSE_COMPONENT,
  EVENT_INFO_STATE,
  EVENT_OPEN_COMPONENT,
  EVENT_SELECT_TAB,
  EVENT_TOGGLE_COMPONENT,
  emitCloseComponent,
  emitOpenComponent,
  emitSelectTab,
  emitToggleComponent,
  TEventId,
  TEventInfoState,
  TEventOpenComponent,
  TEventSelectTab,
} from "@/renderer/components/layout/events";
import { pAddTabStickyButton } from "@/renderer/components/layout/helpers";
import { PERSISTENT_COMPONENTS } from "@/renderer/components/layout/LayoutDefines";
import {
  DEFAULT_LAYOUT,
  LAYOUT_DOMAIN_TAB_SET,
  LAYOUT_NO_RUNNING_DAEMONS,
} from "@/renderer/components/layout/LayoutJson";
import { findJsonNodeById, hasJsonNode, TJsonNode } from "@/renderer/components/layout/LayoutPersistance";
import {
  contentToId,
  TContentId,
  TExtTerminalConfig,
  TLayoutTabConfig,
} from "@/renderer/components/layout/LayoutTabConfig";
import { isMovableTab, originContentId, TMovableTab, takeOutTab } from "@/renderer/components/layout/LayoutTabMove";
import {
  collapseBorderOnLastTab,
  ensureBorderTabVisible,
  resolveDockTarget,
  selectTabNoToggle,
} from "@/renderer/components/layout/LayoutTargets";
import {
  PanelMount,
  PersistentPanelPortals,
  persistentPanelStore,
} from "@/renderer/components/layout/PersistentPanels";
import PasswordDialog from "@/renderer/components/PasswordModal/PasswordDialog";
import ProviderSelectionModal from "@/renderer/components/SelectionModal/ProviderSelectionModal";
import { getInfoStateColor } from "@/renderer/components/UI/Colors";
import { useAutoUpdateContext } from "@/renderer/context/AutoUpdateContext";
import { useDirtyEditorGuard } from "@/renderer/context/DirtyEditorGuard";
import { ElectronContext } from "@/renderer/context/ElectronContext";
import { useMonacoContext } from "@/renderer/hooks/useMonacoContext";
import { useNavigationContext } from "@/renderer/hooks/useNavigationContext";
import { usePersistentLayout } from "@/renderer/hooks/usePersistentLayout";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { Provider } from "@/renderer/providers";
import { EventProviderAuthRequest } from "@/renderer/providers/events";
import { EVENT_PROVIDER_AUTH_REQUEST } from "@/renderer/providers/eventTypes";
import { basename } from "@/renderer/utils";
import { isElectron, openBrowserSite } from "@/renderer/utils/popout";
import { CmdTypes, InfoStateLevel, TInfoState } from "@/types";
import packageJson from "../../../../package.json";
import AboutPanel from "./panels/AboutPanel";
import ActionIntrospectionPanel from "./panels/ActionIntrospectionPanel";
import ActionPanel from "./panels/ActionPanel";
import ActionsPanel from "./panels/ActionsPanel";
import DetailsPanel from "./panels/DetailsPanel";
import ExternalAppsPanel from "./panels/ExternalAppsPanel";
import FileEditorPanel from "./panels/FileEditorPanel";
import HostTreeViewPanel from "./panels/HostTreeViewPanel";
import InfoNoRunningDaemons from "./panels/InfoNoRunningDaemons";
import LoggingPanel from "./panels/LoggingPanel";
import NodeLoggerPanel from "./panels/NodeLoggerPanel";
import PackageExplorerPanel from "./panels/PackageExplorerPanel";
import ParameterPanel from "./panels/ParameterPanel";
import ProviderLaunchConfigPanel from "./panels/ProviderLaunchConfigPanel";
import ProviderPanel from "./panels/ProviderPanel";
import RunNodePanel from "./panels/RunNodePanel";
import ServiceCallerPanel from "./panels/ServiceCallerPanel";
import ServiceIntrospectionPanel from "./panels/ServiceIntrospectionPanel";
import ServicesPanel from "./panels/ServicesPanel";
import SettingsPanel from "./panels/SettingsPanel";
import SingleTerminalPanel from "./panels/SingleTerminalPanel";
import TopicEchoPanel from "./panels/TopicEchoPanel";
import TopicPublishPanel from "./panels/TopicPublishPanel";
import TopicsPanel from "./panels/TopicsPanel";

interface ITabAttributesExt extends ITabAttributes {
  toNodeId: string;
}

export default function NodeManager(): React.JSX.Element {
  const auCtx = useAutoUpdateContext();
  const electronCtx = useContext(ElectronContext);
  const rosCtx = useRosContext();
  const logCtx = useLoggingActions();
  const logStateCtx = useLoggingState();
  const monacoCtx = useMonacoContext();
  const navCtx = useNavigationContext();
  const theme = useTheme();

  const { registerLayoutModel } = navCtx; // useState setter -> stable reference

  const [tabFullName] = useSetting<boolean>("tabFullName");
  const useDarkMode = useTheme().palette.mode === "dark";
  const [openAsPopout] = useSetting<boolean>("openAsPopout");
  const [resetLayout, setResetLayout] = useSetting<boolean>("resetLayout");
  const [dedicatedTabsFor, setDedicatedTabsFor] = useSetting<string>("dedicatedTabsFor");
  const [fontSize, setFontSize] = useSetting<number>("fontSize");
  const [ignoreProcessesOnShutdown] = useSetting<string>("ignoreProcessesOnShutdown");

  const { removeAll: clearLayoutState } = useAppStateNamespace("layouts");
  const layoutRef = useRef<React.ComponentRef<typeof Layout> | null>(null);
  const [addToLayout, setAddToLayout] = useState<ITabAttributesExt[]>([]);
  const [passwordRequests, setPasswordRequests] = useState<React.ReactNode[]>([]);

  const [infoStates, setInfoStates] = useState<TInfoState[]>([]);
  const [infoStateTimer, setInfoStateTimer] = useState<NodeJS.Timeout | undefined>();
  const [currentInfoState, setCurrentInfoState] = useState<TInfoState | undefined>();

  const { guardTabClose, requestCloseEditors, hasPending } = useDirtyEditorGuard();
  const [tabMenu, setTabMenu] = useState<{
    tabId: string;
    domainTabId: string;
    domainName: string;
    contentId: TContentId;
    left: number;
    top: number;
  } | null>(null);

  // const [enablePopout, setEnablePopout] = useState<boolean>(!window.commandExecutor);

  // --- keep only well known main-layout tabs ---
  const keepMainTab = useCallback((tab: TJsonNode): boolean => {
    const id = tab.id ?? "";
    if ([LAYOUT_TABS.ABOUT, LAYOUT_TABS.SETTINGS, LAYOUT_TABS.PARAMETER, LAYOUT_TABS.NODES].includes(id)) return false;
    return LAYOUT_TAB_LIST.includes(id);
  }, []);

  // --- make sure the center tabset exists and is never empty ---
  const repairMainLayout = useCallback((json: IJsonModel): IJsonModel => {
    const center = findJsonNodeById(json.layout as TJsonNode, LAYOUT_TAB_SETS.CENTER);
    if (!center) {
      json.layout.children?.push(structuredClone(LAYOUT_DOMAIN_TAB_SET));
    } else if ((center.children?.length ?? 0) === 0) {
      center.children = [structuredClone(LAYOUT_NO_RUNNING_DAEMONS) as TJsonNode];
    }
    return json;
  }, []);

  const { model, layoutJson, saveLayout, replaceLayout } = usePersistentLayout({
    stateKey: "main",
    defaultLayout: DEFAULT_LAYOUT,
    version: 2,
    migrateFromLocalStorageKey: "layout",
    keepTab: keepMainTab,
    repairLayout: repairMainLayout,
  });

  const modelRef = useRef<Model>(model);
  useEffect(() => {
    modelRef.current = model;
  }, [model]);

  /**
   * @deprecated will be removed with TLayoutTabConfig.reactNode
   */
  const layoutComponentsRef = useRef<Record<string, React.ReactNode>>({});

  // enable/disable popout depending on environment
  // useEffect(() => {
  //   setEnablePopout(!window.commandExecutor);
  // }, []);

  // info state queue handling
  useEffect(() => {
    if (!infoStateTimer && infoStates.length > 0) {
      setCurrentInfoState(infoStates[0]);
      setInfoStateTimer(
        setTimeout(() => {
          setInfoStates((prev) => prev.slice(1));
          setInfoStateTimer(undefined);
        }, 1500)
      );
    } else if (infoStates.length === 0) {
      setCurrentInfoState(undefined);
    }
  }, [infoStates, infoStateTimer]);

  useCustomEventListener(
    EVENT_INFO_STATE,
    (data: TEventInfoState) => {
      setInfoStates((prev) => {
        const exists = prev.some((item) => item.level === data.level && item.message === data.message);
        if (exists) return prev;
        return [...prev, { level: data.level, message: data.message } as TInfoState];
      });
    },
    []
  );

  useEffect(() => {
    if (!model) return undefined;
    return registerLayoutModel("main", model);
  }, [model, registerLayoutModel]);

  // layout reset
  useEffect(() => {
    const needsReset = resetLayout || !hasJsonNode(layoutJson.layout as TJsonNode, LAYOUT_TABS.DETAILS, "tab");
    if (needsReset) {
      clearLayoutState();
      replaceLayout(structuredClone(DEFAULT_LAYOUT));
      setResetLayout(false);
      logCtx.success("Layout reset!", "", "layout reset");
    }
  }, [resetLayout, layoutJson, replaceLayout, setResetLayout, clearLayoutState, logCtx]);

  /** Hide bottom panel when last terminal is closed and handle editor tabs with unsaved changes */
  const deleteTab = useCallback(
    (tabId: string, fromEvent: boolean = false, force: boolean = false): void => {
      if (!model) return;
      // ask user about unsaved editor changes
      if (!force && !guardTabClose(model, tabId, (id) => deleteTabRef.current?.(id, fromEvent, true))) return;

      const nodeBId = model.getNodeById(tabId);
      if (!nodeBId) {
        if (!fromEvent) {
          // does the tab exists in domain flex layout? If yes, let it handle the close event
          emitCloseComponent({ id: tabId });
        }
        return;
      }
      const parentNode = nodeBId.getParent();
      if (!parentNode) {
        // delete tab
        model.doAction(Actions.deleteTab(tabId));
        // Cleanup React node reference
        delete layoutComponentsRef.current[tabId];
        return;
      }

      // handle tabs in bottom border
      collapseBorderOnLastTab(model, tabId);

      // if closing last domain/hosts tab, add info tab first to hide border
      if (
        parentNode.getId() === LAYOUT_TAB_SETS.CENTER &&
        parentNode.getChildren().length === 1 &&
        parentNode.getChildren()[0].getId() !== LAYOUT_TABS.NO_RUNNING_DAEMONS
      ) {
        model.doAction(
          Actions.addTab(structuredClone(LAYOUT_NO_RUNNING_DAEMONS), LAYOUT_TAB_SETS.CENTER, DockLocation.CENTER, 0)
        );
      }

      // inform domain flex layout to re-render the content to avoid a delay before the content becomes visible
      if (parentNode && parentNode.getType() === "tabset") {
        const selectedNode = (parentNode as TabSetNode).getSelectedNode();
        if (selectedNode) {
          console.log(`After delete, emit select for: ${selectedNode.getId()}`);
          emitSelectTab({ tabId: selectedNode.getId(), forSubLayoutOnly: true });
        }
      }

      // delete tab
      model.doAction(Actions.deleteTab(tabId));
      // panel is closed for good -> destroy the persistent react tree
      persistentPanelStore.destroy(tabId);
      // Cleanup React node reference
      delete layoutComponentsRef.current[tabId];
    },
    [model, guardTabClose]
  );

  // stable ref so the guard callback never uses a stale closure
  const deleteTabRef = useRef(deleteTab);
  useEffect(() => {
    deleteTabRef.current = deleteTab;
  }, [deleteTab]);

  /** Select the owning domain/host tab so its sub-layout is mounted, then re-emit the event once. */
  const revealDomainTab = useCallback((data: TEventOpenComponent, reemit: (d: TEventOpenComponent) => void): void => {
    const domainTabId = `${LAYOUT_TABS.DOMAIN}-${contentToId(data.config?.contentId)}`;
    const domainTab = modelRef.current.getNodeById(domainTabId) as TabNode | undefined;
    if (!domainTab) {
      console.warn(`Domain tab ${domainTabId} not found for ${data.id}`);
      return;
    }
    const parent = domainTab.getParent() as TabSetNode | undefined;
    if (parent?.getSelectedNode()?.getId() === domainTabId) return; // already mounted -> sub-layout handles it
    modelRef.current.doAction(Actions.selectTab(domainTabId));
    setTimeout(() => reemit(data), 100); // wait until the sub-layout is mounted
  }, []);

  /** Activate an existing tab. Border tabs are never toggled (collapsed) by a repeated select. */
  const activateExistingTab = useCallback((tabId: string): void => {
    const m = modelRef.current;
    const node = m.getNodeById(tabId);
    if (!node) return;

    const parent = node.getParent();
    if (parent?.getType() === "border") {
      const selectedNode = (parent as BorderNode).getSelectedNode();
      // HOSTS tab is selected -> keep it
      if (selectedNode?.getId() === LAYOUT_TABS.HOSTS) return;
      // logging tab: activate only if the border shows nothing
      if (tabId === LAYOUT_TABS.LOGGING && selectedNode?.isVisible()) return;
      // already selected is handled by selectTabNoToggle
      selectTabNoToggle(m, tabId);
      return;
    }

    // domain tabs are selected by their own logic
    if (tabId.startsWith(`${LAYOUT_TABS.DOMAIN}-`)) return;
    selectTabNoToggle(m, tabId);
  }, []);

  useCustomEventListener(
    EVENT_OPEN_COMPONENT,
    (data: TEventOpenComponent) => {
      const node = modelRef.current.getNodeById(data.id);

      // tabs with insideDomainLayout are handled by DomainFlexLayout, unless they live in the main layout
      if (data.config?.insideDomainLayout && !node) {
        revealDomainTab(data, emitOpenComponent);
        return;
      }

      if (node) {
        activateExistingTab(data.id);
        if (data.toNodeId === LAYOUT_TAB_SETS.CENTER && data.id.startsWith(LAYOUT_TABS.DOMAIN)) {
          // hide info tab if domain tab was added
          deleteTabRef.current?.(LAYOUT_TABS.NO_RUNNING_DAEMONS);
        }
        return;
      }

      // create a new tab
      const tab: ITabAttributesExt = {
        id: data.id,
        type: "tab",
        name: data.title,
        component: data.component,
        toNodeId: data.toNodeId,
        enableClose: data.closable,
        enablePopout: false,
        config: data.config,
      };
      // store react node and return it in factory()
      if (data.config?.reactNode) {
        layoutComponentsRef.current[data.id] = data.config.reactNode;
      }
      // store tab in state; will be added in a later effect
      setAddToLayout((prev) => [tab, ...prev]);
    },
    [revealDomainTab, activateExistingTab]
  );

  useCustomEventListener(EVENT_SELECT_TAB, (data: TEventSelectTab) => {
    if (!data.forSubLayoutOnly) {
      selectTabNoToggle(model, data.tabId);
    }
  });

  /** Close tabs on signals from the tab itself (e.g. ctrl+d) */
  useCustomEventListener(
    EVENT_CLOSE_COMPONENT,
    (data: TEventId) => {
      deleteTab(data.id, true);
    },
    [deleteTab]
  );

  useCustomEventListener(
    EVENT_TOGGLE_COMPONENT,
    (data: TEventOpenComponent) => {
      // tabs moved to the main layout must be toggled here, not in the domain layout
      if (data.config?.insideDomainLayout && !modelRef.current.getNodeById(data.id)) {
        revealDomainTab(data, emitToggleComponent);
        return;
      }
      const tab = modelRef.current.getNodeById(data.id);
      const createTab = tab === undefined;
      if (tab && !(tab as TabNode)?.isVisible()) {
        selectTabNoToggle(modelRef.current, data.id);
        return;
      }
      deleteTab(data.id);
      if (createTab) {
        // create a new tab
        const tab: ITabAttributesExt = {
          id: data.id,
          type: "tab",
          name: data.title,
          component: data.component,
          toNodeId: data.toNodeId,
          enableClose: data.closable,
          enablePopout: false,
          config: data.config,
        };
        if (data.config?.reactNode) {
          layoutComponentsRef.current[data.id] = data.config.reactNode;
        }
        // store new tabs using useEffect so dockMove() can create panels if events comes to fast
        setAddToLayout((oldValue) => [tab, ...oldValue]);
      }
    },
    [deleteTab]
  );

  useCustomEventListener(
    EVENT_PROVIDER_AUTH_REQUEST,
    (data: EventProviderAuthRequest) => {
      setPasswordRequests((prev) => [
        ...prev,
        <PasswordDialog
          key={data.provider.id}
          provider={data.provider}
          connectConfig={data.connectConfig}
          launchConfig={data.launchConfig}
          onClose={(prov) => {
            setPasswordRequests((prevInner) => prevInner.filter((item) => prov.id !== (item as { key: string })?.key));
          }}
        />,
      ]);
    },
    []
  );

  // Add tabs to layout after EVENT_OPEN_COMPONENT was received
  useEffect(() => {
    if (addToLayout.length === 0) return;
    const tab = addToLayout[addToLayout.length - 1];
    // always remove the entry first, otherwise an early return blocks the queue forever
    setAddToLayout((prev) => prev.filter((t) => t !== tab));
    if (!tab?.id) return;
    if (modelRef.current.getNodeById(tab.id)) return;

    const target = resolveDockTarget(modelRef.current, tab.toNodeId);
    if (!target) {
      console.warn(`No dock target found for tab ${tab.id}`);
      return;
    }

    // store current selected tab in CENTER
    const isDomainCenterTab = tab.component === LAYOUT_TABS.DOMAIN && target.id === LAYOUT_TAB_SETS.CENTER;
    let previouslySelectedTabId: string | undefined;
    if (isDomainCenterTab) {
      const ts = modelRef.current.getNodeById(LAYOUT_TAB_SETS.CENTER) as TabSetNode | undefined;
      previouslySelectedTabId = ts?.getSelectedNode()?.getId();
      if (previouslySelectedTabId === LAYOUT_TABS.NO_RUNNING_DAEMONS) previouslySelectedTabId = undefined;
    }

    modelRef.current.doAction(Actions.addTab(tab, target.id, DockLocation.CENTER, -1));
    if (target.isBorder) ensureBorderTabVisible(modelRef.current, target.location);
    if (isDomainCenterTab && previouslySelectedTabId) {
      modelRef.current.doAction(Actions.selectTab(previouslySelectedTabId));
    }
    if (tab.toNodeId === LAYOUT_TAB_SETS.CENTER) {
      // hide info tab if domain tab was added
      deleteTab(LAYOUT_TABS.NO_RUNNING_DAEMONS);
    }
  }, [addToLayout, deleteTab]);

  function factory(node: TabNode, contentId?: TContentId): React.JSX.Element {
    const component = node.getComponent();
    const config: TLayoutTabConfig = node.getConfig();
    const custom = layoutComponentsRef.current[node.getId()];
    if (custom) {
      return custom as React.ReactElement;
    }
    // moved tabs carry their content id in the config -> keep the domain context
    const effectiveContentId = contentId ?? (config?.contentId as TContentId | undefined);
    if (PERSISTENT_COMPONENTS.includes(component || "")) {
      persistentPanelStore.ensure(node.getId(), () => renderPanel(node, effectiveContentId));
      return <PanelMount id={node.getId()} />;
    }
    return renderPanel(node, effectiveContentId);
  }

  function renderPanel(node: TabNode, contentId?: TContentId): React.JSX.Element {
    const component = node.getComponent();
    const config: TLayoutTabConfig = node.getConfig();

    const flexId = contentId?.domainId || contentId?.providerId;

    switch (component) {
      case LAYOUT_TABS.NODES:
        return <HostTreeViewPanel key={`nodes-panel-${flexId}`} contentId={contentId} />;
      case LAYOUT_TABS.HOSTS:
        return <ProviderPanel key="hosts-panel" />;
      case LAYOUT_TABS.PACKAGES:
        return <PackageExplorerPanel key="pkg-panel" />;
      case LAYOUT_TABS.DETAILS:
        return <DetailsPanel key="node-details-panel" />;
      case LAYOUT_TABS.LOGGING:
        return <LoggingPanel key="logging-panel" />;
      case LAYOUT_TABS.TOPICS:
        return <TopicsPanel key={`topics-panel-${flexId}`} contentId={contentId} />;
      case LAYOUT_TABS.SERVICES:
        return <ServicesPanel key={`services-panel-${flexId}`} contentId={contentId} />;
      case LAYOUT_TABS.ACTIONS:
        return <ActionsPanel key={`actions-panel-${flexId}`} contentId={contentId} />;
      case LAYOUT_TABS.SETTINGS:
        return <SettingsPanel key="settings-panel" />;
      case LAYOUT_TABS.RUN_NODE:
        return <RunNodePanel providerId={config?.runNodeConfig?.providerId} />;
      case LAYOUT_TABS.EDITOR: {
        if (!config.editorConfig) {
          return <Typography>Invalid editor configuration {JSON.stringify(config.editorConfig)}</Typography>;
        }
        const prov = rosCtx.getProviderById(config.editorConfig.providerId);
        if (prov)
          return (
            <FileEditorPanel
              key={config.editorConfig.id}
              editorId={config.editorConfig.id}
              provider={prov}
              currentFilePath={config.editorConfig.path}
              rootFilePath={config.editorConfig.rootLaunch}
              fileRange={config.editorConfig.fileRange}
              launchArgs={config.editorConfig.launchArgs}
              topLevelLaunchArgs={config.editorConfig.topLevelLaunchArgs}
              selectParameter={config.editorConfig.selectParameter}
            />
          );
        return <Typography>Provider with ID {config.editorConfig.providerId} not found</Typography>;
      }
      case LAYOUT_TABS.TERMINAL: {
        if (!config.terminalConfig) {
          return <Typography>Invalid terminal configuration {JSON.stringify(config.terminalConfig)}</Typography>;
        }
        const prov = rosCtx.getProviderById(config.terminalConfig.providerId);
        if (prov)
          return (
            <SingleTerminalPanel
              key={config.terminalConfig.id}
              id={config.terminalConfig.id}
              type={config.terminalConfig.cmdType}
              provider={prov}
              nodeName={config.terminalConfig.node}
              screen={config.terminalConfig.screen}
              cmd={config.terminalConfig.cmd}
              env={config.terminalConfig.env}
            />
          );
        return <Typography>Provider with ID {config.terminalConfig.providerId} not found</Typography>;
      }
      case LAYOUT_TABS.TOPIC_ECHO: {
        if (!config.subscriberConfig) {
          return <Typography>Invalid subscriber configuration {JSON.stringify(config.subscriberConfig)}</Typography>;
        }
        const prov = rosCtx.getProviderById(config.subscriberConfig.providerId);
        if (prov)
          return (
            <TopicEchoPanel
              key={config.subscriberConfig.id}
              provider={prov}
              showOptions={config.subscriberConfig.showOptions}
              defaultTopic={config.subscriberConfig.topic}
              defaultNoData={config.subscriberConfig.noData}
            />
          );
        return <Typography>Provider with ID {config.subscriberConfig.providerId} not found</Typography>;
      }
      case LAYOUT_TABS.TOPIC_PUBLISHER: {
        if (!config.publisherConfig) {
          return <Typography>Invalid publisher configuration {JSON.stringify(config.publisherConfig)}</Typography>;
        }
        return (
          <TopicPublishPanel
            key={config.publisherConfig.id}
            providerId={config.publisherConfig.providerId}
            topicName={config.publisherConfig.topicName}
            topicType={config.publisherConfig.topicType}
          />
        );
      }
      case LAYOUT_TABS.SERVICE_CALLER: {
        if (!config.serviceCallerConfig) {
          return (
            <Typography>Invalid service caller configuration {JSON.stringify(config.serviceCallerConfig)}</Typography>
          );
        }
        return (
          <ServiceCallerPanel
            key={config.serviceCallerConfig.id}
            providerId={config.serviceCallerConfig.providerId}
            serviceName={config.serviceCallerConfig.serviceName}
            serviceType={config.serviceCallerConfig.serviceType}
          />
        );
      }
      case LAYOUT_TABS.SERVICE_INTROSPECTION: {
        if (!config.serviceIntrospectionConfig) {
          return (
            <Typography>
              Invalid service introspection configuration {JSON.stringify(config.serviceIntrospectionConfig)}
            </Typography>
          );
        }
        return (
          <ServiceIntrospectionPanel
            key={config.serviceIntrospectionConfig.id}
            providerId={config.serviceIntrospectionConfig.providerId}
            serviceName={config.serviceIntrospectionConfig.serviceName}
            serviceType={config.serviceIntrospectionConfig.serviceType}
          />
        );
      }
      case LAYOUT_TABS.ACTION_SEND_GOAL: {
        if (!config.actionConfig) {
          return <Typography>Invalid action configuration {JSON.stringify(config.actionConfig)}</Typography>;
        }
        return (
          <ActionPanel
            key={config.actionConfig.id}
            showOptions={true}
            providerId={config.actionConfig.providerId}
            actionName={config.actionConfig.serviceName}
            actionType={config.actionConfig.serviceType}
          />
        );
      }
      case LAYOUT_TABS.ACTION_INTROSPECTION: {
        if (!config.actionIntrospectionConfig) {
          return (
            <Typography>
              Invalid action introspection configuration {JSON.stringify(config.actionIntrospectionConfig)}
            </Typography>
          );
        }
        return (
          <ActionIntrospectionPanel
            key={config.actionIntrospectionConfig.id}
            providerId={config.actionIntrospectionConfig.providerId}
            actionName={config.actionIntrospectionConfig.serviceName}
            actionType={config.actionIntrospectionConfig.serviceType}
          />
        );
      }
      case LAYOUT_TABS.NODE_LOGGER:
        if (!config.nodeLoggerConfig) {
          return <Typography>Invalid node logger configuration {JSON.stringify(config.nodeLoggerConfig)}</Typography>;
        }
        return <NodeLoggerPanel key={config.nodeLoggerConfig.id} node={config.nodeLoggerConfig.node} />;
      case LAYOUT_TABS.ABOUT:
        return <AboutPanel key="about-panel" />;
      case LAYOUT_TABS.PARAMETER:
        return (
          <ParameterPanel
            key="parameter-panel"
            nodes={config.parameterConfig?.nodes || []}
            providers={config.parameterConfig?.providers || []}
          />
        );
      case LAYOUT_TABS.APPS:
        return <ExternalAppsPanel key={`apps-panel-${flexId}`} contentId={contentId} />;

      case LAYOUT_TABS.PROVIDER_LAUNCH_CONTROL:
        if (!config.providerLaunchConfig) {
          return (
            <Typography>Invalid provider launch configuration {JSON.stringify(config.providerLaunchConfig)}</Typography>
          );
        }
        return (
          <ProviderLaunchConfigPanel key={config.providerLaunchConfig.id} config={config.providerLaunchConfig.config} />
        );
      case LAYOUT_TABS.NO_RUNNING_DAEMONS:
        return <InfoNoRunningDaemons key="info-no-running-daemons" />;
      case LAYOUT_TABS.DOMAIN:
        if (config?.contentId === undefined) {
          return <InfoNoRunningDaemons key="info-no-running-daemons" />;
        }
        return (
          <DomainFlexLayout
            key={`domain-flex-layout-${contentToId(config.contentId)}`}
            storageKey="layout-domain"
            contentId={config.contentId}
            insideTabId={node.getId()}
            factory={(node, contentId) => {
              return factory(node, contentId);
            }}
            onRenderTab={(node, renderValues) => {
              onRenderTab(node, renderValues);
            }}
            onCloseTab={(id: string) => deleteTab(id)}
            onMoveTabOut={moveTabToMain}
          />
        );
      default:
        return <Typography>unknown component: {component}</Typography>;
    }
  }

  async function openExternalTerminal(config: TExtTerminalConfig, tabNodeId: string): Promise<void> {
    // create terminal command
    const provider = rosCtx.getProviderById(config.providerId);
    if (!provider) return;

    const terminalCmd = await provider.cmdForType(
      config.type,
      config.nodeName,
      config.topicName,
      config.screen,
      config.cmd,
      config.env
    );

    if (!isElectron()) {
      openBrowserSite("terminal", tabNodeId, terminalCmd, openAsPopout);
    } else {
      try {
        window.commandExecutor?.execTerminal(
          provider.isLocalHost ? null : { host: provider.host() },
          `"${config.type} ${config.nodeName}@${provider.host()}"`,
          terminalCmd.cmd
        );
        deleteTab(tabNodeId);
      } catch (error) {
        logCtx.error(
          `Can't open external terminal for ${config.nodeName}`,
          JSON.stringify(error),
          "not external terminal"
        );
      }
    }
  }

  function onRenderTab(node: TabNode, renderValues: ITabRenderValues): void {
    const renderNameValues = renderValues as ITabRenderValues & { name: string };
    // add tooltip to abbreviations
    if (
      ![
        "Hosts",
        "Details",
        "Packages",
        "Nodes",
        "Topics",
        "Services",
        "Parameter",
        "Logging",
        "Settings",
        "About",
      ].includes(renderNameValues.name)
    ) {
      renderNameValues.content = (
        <Tooltip title={renderNameValues.name} placement="bottom" disableInteractive>
          <Typography>{tabFullName ? renderNameValues.name : basename(renderNameValues.name)}</Typography>
        </Tooltip>
      );
    }

    switch (node.getId()) {
      case LAYOUT_TABS.LOGGING:
        renderNameValues.content = "";
        renderNameValues.leading = (
          <Tooltip title="Logging (mas gui)" placement="top" disableInteractive>
            <Badge
              badgeContent={`${logStateCtx.countErrors}`}
              invisible
              sx={{
                color: "info",
                "& .MuiBadge-badge": {
                  fontSize: "inherit",
                  height: 12,
                  minWidth: 12,
                },
              }}
            >
              <DesktopWindowsOutlinedIcon sx={{ fontSize: "inherit" }} />
            </Badge>
          </Tooltip>
        );
        renderNameValues.name = "Option";
        break;
      default:
        // add leading icons depending on tab type
        switch (node.getComponent()) {
          case LAYOUT_TABS.SETTINGS:
            renderNameValues.leading = <SettingsIcon sx={{ fontSize: (theme) => theme.typography.fontSize }} />;
            break;
          case LAYOUT_TABS.TERMINAL:
            switch (node.getConfig()?.terminalType) {
              case CmdTypes.LOG:
                renderNameValues.leading = <WysiwygIcon sx={{ fontSize: (theme) => theme.typography.fontSize }} />;
                break;
              case CmdTypes.SCREEN:
                renderNameValues.leading = <DvrIcon sx={{ fontSize: (theme) => theme.typography.fontSize }} />;
                break;
              case CmdTypes.TERMINAL:
                renderNameValues.leading = <TerminalIcon sx={{ fontSize: (theme) => theme.typography.fontSize }} />;
                break;
            }
            break;
          case LAYOUT_TABS.TOPIC_ECHO:
            renderNameValues.leading = (
              <ChatBubbleOutlineOutlinedIcon sx={{ fontSize: (theme) => theme.typography.fontSize }} />
            );
            break;
          case LAYOUT_TABS.TOPIC_PUBLISHER:
            renderNameValues.leading = (
              <PlayCircleOutlinedIcon sx={{ fontSize: (theme) => theme.typography.fontSize }} />
            );
            break;
          case LAYOUT_TABS.ACTION_SEND_GOAL:
            renderNameValues.leading = <StartIcon sx={{ fontSize: (theme) => theme.typography.fontSize }} />;
            break;
          case LAYOUT_TABS.SERVICE_CALLER:
            renderNameValues.leading = <SyncAltOutlinedIcon sx={{ fontSize: (theme) => theme.typography.fontSize }} />;
            break;
          case LAYOUT_TABS.SERVICE_INTROSPECTION:
          case LAYOUT_TABS.ACTION_INTROSPECTION:
            renderNameValues.leading = <TroubleshootIcon sx={{ fontSize: (theme) => theme.typography.fontSize }} />;
            break;
          case LAYOUT_TABS.ABOUT:
            renderNameValues.leading = <InfoOutlinedIcon sx={{ fontSize: (theme) => theme.typography.fontSize }} />;
            break;
          case LAYOUT_TABS.PARAMETER:
            renderNameValues.leading = <TuneIcon sx={{ fontSize: (theme) => theme.typography.fontSize }} />;
            break;
          case LAYOUT_TABS.EDITOR:
            renderNameValues.leading = <BorderColorIcon sx={{ fontSize: (theme) => theme.typography.fontSize }} />;
            break;
          case LAYOUT_TABS.NODE_LOGGER:
            renderNameValues.leading = (
              <SettingsInputCompositeOutlinedIcon
                sx={{ fontSize: (theme) => theme.typography.fontSize, rotate: "90deg" }}
              />
            );
            break;
          case LAYOUT_TABS.TOPICS:
            renderNameValues.leading = <TopicIcon sx={{ fontSize: (theme) => theme.typography.fontSize }} />;
            break;
          case LAYOUT_TABS.SERVICES:
            renderNameValues.leading = <FeaturedPlayListIcon sx={{ fontSize: (theme) => theme.typography.fontSize }} />;
            break;
          case LAYOUT_TABS.ACTIONS:
            renderNameValues.leading = <AccountTreeIcon sx={{ fontSize: (theme) => theme.typography.fontSize }} />;
            break;
          case LAYOUT_TABS.APPS:
            renderNameValues.leading = <AppsIcon sx={{ fontSize: (theme) => theme.typography.fontSize }} />;
            break;
          default:
            break;
        }

        // add "open externally" button if supported
        if (node.getConfig()?.openExternal) {
          renderNameValues.buttons.push(
            <Tooltip
              key={`button-close-${node.getId()}`}
              title={
                <Stack spacing={0.5}>
                  <Typography variant="body2" sx={{ fontWeight: "bold", fontSize: "inherit" }}>
                    Open in external new window
                  </Typography>
                  <Typography variant="caption" sx={{ display: "block", fontSize: "inherit" }}>
                    The window state is not preserved
                  </Typography>
                </Stack>
              }
              placement="bottom"
              disableInteractive
            >
              <IconButton
                sx={{ padding: "1px" }}
                onMouseDown={(event) => {
                  if (event?.button === 1) return;

                  const cfg: TLayoutTabConfig = node.getConfig();

                  if (cfg.extTerminalConfig) {
                    openExternalTerminal(cfg.extTerminalConfig, node.getId());
                  }
                  if (cfg.editorConfig) {
                    if (!isElectron()) {
                      openBrowserSite("editor", node.getId(), cfg.editorConfig, openAsPopout);
                    } else {
                      window.editorManager?.open(cfg.editorConfig);
                    }
                    deleteTab(node.getId());
                  }
                  if (cfg.publisherConfig) {
                    if (!isElectron()) {
                      openBrowserSite("publisher", node.getId(), cfg.publisherConfig, openAsPopout);
                    } else {
                      window.publishManager?.start(cfg.publisherConfig);
                    }
                    deleteTab(node.getId());
                  }
                  if (cfg.subscriberConfig) {
                    if (!isElectron()) {
                      openBrowserSite("subscriber", node.getId(), cfg.subscriberConfig, openAsPopout);
                    } else {
                      window.subscriberManager?.open(cfg.subscriberConfig);
                    }
                    deleteTab(node.getId());
                  }
                  if (cfg.serviceCallerConfig) {
                    if (!isElectron()) {
                      openBrowserSite(
                        cfg.serviceCallerConfig.htmlName,
                        node.getId(),
                        cfg.serviceCallerConfig,
                        openAsPopout
                      );
                    } else {
                      window.serviceManager?.start(cfg.serviceCallerConfig);
                    }
                    deleteTab(node.getId());
                  }
                  if (cfg.serviceIntrospectionConfig) {
                    if (!isElectron()) {
                      openBrowserSite(
                        cfg.serviceIntrospectionConfig.htmlName,
                        node.getId(),
                        cfg.serviceIntrospectionConfig,
                        openAsPopout
                      );
                    } else {
                      window.serviceManager?.start(cfg.serviceIntrospectionConfig);
                    }
                    deleteTab(node.getId());
                  }
                  if (cfg.actionConfig) {
                    if (!isElectron()) {
                      openBrowserSite(cfg.actionConfig.htmlName, node.getId(), cfg.actionConfig, openAsPopout);
                    } else {
                      window.serviceManager?.start(cfg.actionConfig);
                    }
                    deleteTab(node.getId());
                  }
                  if (cfg.actionIntrospectionConfig) {
                    if (!isElectron()) {
                      openBrowserSite(
                        cfg.actionIntrospectionConfig.htmlName,
                        node.getId(),
                        cfg.actionIntrospectionConfig,
                        openAsPopout
                      );
                    } else {
                      window.serviceManager?.start(cfg.actionIntrospectionConfig);
                    }
                    deleteTab(node.getId());
                  }
                  if (cfg.terminalConfig) {
                    if (!isElectron()) {
                      openBrowserSite("terminal", node.getId(), cfg.terminalConfig, openAsPopout);
                    } else {
                      window.terminalManager?.open(cfg.terminalConfig);
                    }
                    deleteTab(node.getId());
                  }

                  event.stopPropagation();
                }}
              >
                <LaunchIcon sx={{ fontSize: (theme) => theme.typography.fontSize }} />
              </IconButton>
            </Tooltip>
          );
        }
        break;
    }
  }

  // true if the offered version is older than the installed one
  const isDowngrade = useMemo(() => {
    const v = auCtx.updateAvailable?.version;
    return !!v && !!semver.valid(v) && semver.lt(v, packageJson.version);
  }, [auCtx.updateAvailable?.version]);

  function onRenderTabSet(node: TabSetNode | BorderNode, renderValues: ITabSetRenderValues): void {
    if (node.getId() === LAYOUT_TAB_SETS.CENTER) {
      renderValues.leading =
        dedicatedTabsFor === "HOSTS" ? (
          <Tooltip
            key="tooltip-log"
            title="Use a dedicated tab for each host. Click to switch to domains."
            disableInteractive
          >
            <IconButton
              sx={{
                padding: "0em",
                color: useDarkMode ? "#fff" : "rgba(0, 0, 0, 0.54)",
              }}
              onClick={() => {
                setDedicatedTabsFor("DOMAINS");
              }}
            >
              <DesktopWindowsIcon sx={{ fontSize: "inherit" }} />
            </IconButton>
          </Tooltip>
        ) : (
          <Tooltip
            key="tooltip-log"
            title="Use a dedicated tab for each domain. Click to switch to hosts."
            disableInteractive
          >
            <IconButton
              sx={{
                padding: "0em",
                color: useDarkMode ? "#fff" : "rgba(0, 0, 0, 0.54)",
              }}
              onClick={() => {
                setDedicatedTabsFor("HOSTS");
              }}
            >
              <DomainIcon sx={{ fontSize: "inherit" }} />
            </IconButton>
          </Tooltip>
        );
    }

    // Workaround: When tabSetEnableSingleTabStretch is enabled, the close button
    // of a single closable tab is hidden. This manually adds a close button to
    // the tabset toolbar to restore that functionality.
    if (node.getId() === LAYOUT_TAB_SETS.CENTER && node.getChildren().length === 1) {
      const tab = node.getChildren()[0] as TabNode;
      if (tab.isEnableClose()) {
        renderValues.buttons.push(
          <IconButton
            key="close"
            size="small"
            // className="flexlayout__tab_button_trailing"
            onClick={() => deleteTab(tab.getId())}
          >
            <CloseIcon fontSize="inherit" />
          </IconButton>
        );
      }
    }

    if (node.getId() === LAYOUT_TAB_SETS.BORDER_BOTTOM) {
      if (currentInfoState) {
        renderValues.buttons.push(
          <Tooltip key="tooltip-log" title="" disableInteractive>
            <Typography style={{ color: getInfoStateColor(currentInfoState.level, theme) }}>
              {currentInfoState.message}
            </Typography>
          </Tooltip>
        );
      }

      if (model) {
        // add settings tab button in bottom border
        pAddTabStickyButton({
          model: model,
          container: renderValues.buttons,
          id: LAYOUT_TABS.SETTINGS,
          title: "Settings",
          component: LAYOUT_TABS.SETTINGS,
          setId: LAYOUT_TAB_SETS.CENTER,
          icon: <SettingsIcon sx={{ fontSize: "inherit" }} />,
          force: true,
        });

        // add about tab button in bottom border
        pAddTabStickyButton({
          model: model,
          container: renderValues.buttons,
          id: LAYOUT_TABS.ABOUT,
          title: "About",
          component: LAYOUT_TABS.ABOUT,
          setId: LAYOUT_TAB_SETS.CENTER,
          icon: <InfoOutlinedIcon sx={{ fontSize: "inherit" }} />,
          force: true,
        });
      }

      // add update button in bottom border
      if (auCtx.updateAvailable) {
        renderValues.buttons.push(
          <Tooltip
            key="update-available"
            title={`new version ${auCtx.updateAvailable.version} available`}
            placement="top"
          >
            <Button
              style={{ textTransform: "none" }}
              onClick={() => {
                emitToggleComponent({
                  id: LAYOUT_TABS.ABOUT,
                  title: "About",
                  component: LAYOUT_TABS.ABOUT,
                  closable: true,
                  toNodeId: LAYOUT_TAB_SETS.CENTER,
                });
              }}
              variant="text"
              sx={{ color: "info" }}
              size="small"
            >
              <Typography noWrap variant="body2">
                {isDowngrade
                  ? `downgrade to ${auCtx.updateAvailable?.version} available`
                  : `update to ${auCtx.updateAvailable?.version} available`}
              </Typography>
            </Button>
          </Tooltip>
        );
      }
    }
  }

  /** Move a tab back into the domain layout it originally came from. */
  const moveTabToDomain = useCallback((tabId: string, domainTabId: string, contentId: TContentId): void => {
    const tab = takeOutTab(modelRef.current, tabId);
    if (!tab) return;
    // the sub-layout must be mounted to receive the event
    modelRef.current.doAction(Actions.selectTab(domainTabId));
    emitOpenComponent({
      id: tab.id,
      title: tab.name,
      component: tab.component,
      closable: tab.closable,
      toNodeId: tab.toNodeId,
      config: { ...tab.config, contentId: contentId, insideDomainLayout: true },
    });
  }, []);

  /** Move a tab out of a domain layout into the main layout (origin is preserved in config). */
  const moveTabToMain = useCallback((tab: TMovableTab): void => {
    emitOpenComponent({
      id: tab.id,
      title: tab.name,
      component: tab.component,
      closable: tab.closable,
      toNodeId: tab.toNodeId,
      config: { ...tab.config, insideDomainLayout: false },
    });
  }, []);

  const isInstallUpdateRequested = useCallback(() => {
    return auCtx.requestedInstallUpdate;
  }, [auCtx.requestedInstallUpdate]);

  useEffect(() => {
    // do not ask for shutdown in some situations
    if (electronCtx.terminateSubprocesses) {
      if (isInstallUpdateRequested()) {
        electronCtx.shutdownManager?.quitGui();
      }
      if (rosCtx.providers.length <= 0) {
        electronCtx.shutdownManager?.quitGui();
      }
      const dirtyModels = monacoCtx.dirtyManager()?.getDirtyModels();
      if (!dirtyModels) return;
      requestCloseEditors(model, monacoCtx.modelRegistry()?.getEditorsByModels(dirtyModels) || [], (id) =>
        deleteTabRef.current?.(id, false, true)
      );
    }
  }, [
    model,
    requestCloseEditors,
    electronCtx.shutdownManager,
    electronCtx.terminateSubprocesses,
    isInstallUpdateRequested,
    monacoCtx,
    rosCtx.providers.length,
  ]);

  const shutdownProviders = useCallback(
    async (providers: Provider[]) => {
      if (providers && providers.length > 0) {
        await Promise.all(
          providers.map(async (prov) => {
            console.log(`shutdown ${prov.id}`);
            const result = await prov.shutdown(true, ignoreProcessesOnShutdown.split(","));
            console.log(`finished shutdown ${prov.id} ${JSON.stringify(result)}`);
          })
        );
      }
      console.log("Quit app");
      electronCtx.shutdownManager?.quitGui();
    },
    [electronCtx, ignoreProcessesOnShutdown]
  );

  function onKeyDown(event: React.KeyboardEvent): void {
    if (event.ctrlKey && event.key === "+") {
      setFontSize(fontSize + 1);
    }
    if (event.ctrlKey && event.key === "-") {
      setFontSize(fontSize - 1);
    }
    if (event.ctrlKey && event.key === "0") {
      setFontSize(14);
    }
  }

  return (
    <Stack
      onKeyDown={onKeyDown}
      tabIndex={0} // required for onKeyDown
      style={{
        position: "absolute",
        left: 2,
        top: 2,
        right: 2,
        bottom: 2,
      }}
    >
      <Layout
        key="node-manager-layout"
        ref={layoutRef}
        model={model}
        factory={factory}
        onAction={(action: Action) => {
          // hide bottom panel when last terminal is closed
          if (action.type === Actions.DELETE_TAB) {
            deleteTab(action.data.node);
            return undefined;
          }
          if (action.type === Actions.SELECT_TAB) {
            const tabId = action.data.tabNode as string;
            emitSelectTab({ tabId: tabId, forSubLayoutOnly: true });
          }
          return action;
        }}
        onRenderTab={onRenderTab}
        onRenderTabSet={onRenderTabSet}
        onModelChange={(model, _action) => {
          if (![Actions.SELECT_TAB, Actions.SET_ACTIVE_TABSET].includes(_action.type)) {
            saveLayout(model);
          }
        }}
        onContextMenu={(node, event) => {
          if (node.getType() !== "tab" || !isMovableTab(node as TabNode)) return;
          const origin = originContentId(node as TabNode);
          if (!origin) return; // tab never belonged to a domain layout
          const domainTabId = `${LAYOUT_TABS.DOMAIN}-${contentToId(origin)}`;
          const domainTab = modelRef.current.getNodeById(domainTabId) as TabNode | undefined;
          if (!domainTab) return; // origin domain is not open anymore
          event.preventDefault();
          setTabMenu({
            tabId: node.getId(),
            domainTabId,
            domainName: domainTab.getName(),
            contentId: origin,
            left: event.clientX,
            top: event.clientY,
          });
        }}
        onAuxMouseClick={(node, event) => {
          // close tabs with middle mouse click
          if (event?.button === 1 && node.getType() === "tab" && (node as TabSetNode | TabNode).isEnableClose()) {
            deleteTab(node.getId());
          }
        }}
      />

      <PersistentPanelPortals />
      <Menu
        open={!!tabMenu}
        onClose={() => setTabMenu(null)}
        anchorReference="anchorPosition"
        anchorPosition={tabMenu ? { top: tabMenu.top, left: tabMenu.left } : undefined}
      >
        <MenuItem
          onClick={() => {
            if (tabMenu) moveTabToDomain(tabMenu.tabId, tabMenu.domainTabId, tabMenu.contentId);
            setTabMenu(null);
          }}
        >
          {`Move back to "${tabMenu?.domainName}"`}
        </MenuItem>
      </Menu>

      {electronCtx.terminateSubprocesses && !hasPending && rosCtx.providers.length > 0 && (
        // ask for provider shutdown before quitting GUI
        <ProviderSelectionModal
          title="Select providers to shut down"
          providers={rosCtx.providers}
          onCloseCallback={() => {
            electronCtx.cancelCloseApp();
          }}
          onConfirmCallback={(providers) => {
            shutdownProviders(providers);
          }}
          onForceCloseCallback={() => electronCtx.shutdownManager?.quitGui()}
          onToggle={() => electronCtx.cancelCloseTimer()}
        />
      )}

      {passwordRequests.map((item) => item)}

      {currentInfoState?.level === InfoStateLevel.ERROR && (
        <div
          style={{
            position: "fixed",
            inset: 0,
            display: "flex",
            alignItems: "center",
            justifyContent: "center",
            pointerEvents: "none",
            zIndex: 9999,
          }}
        >
          <div
            style={{
              pointerEvents: "auto",
              padding: "8px 14px",
              borderRadius: 8,
              background: "rgba(0, 0, 0, 0.75)",
              color: "#fff",
              fontSize: 13,
              maxWidth: 400,
              textAlign: "center",
              boxShadow: "0 4px 12px rgba(0,0,0,0.3)",
            }}
          >
            {currentInfoState?.message}
          </div>
        </div>
      )}
    </Stack>
  );
}
