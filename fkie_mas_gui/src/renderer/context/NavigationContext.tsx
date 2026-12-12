import { Model } from "flexlayout-react";
import React, { createContext, useCallback, useMemo, useRef, useState } from "react";
import { useSetting } from "@/lib/app-settings/renderer";
import { LAYOUT_TAB_SETS, LAYOUT_TABS } from "@/renderer/components/layout";
import { emitEditorSelectRange, emitOpenComponent } from "@/renderer/components/layout/events";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { getBaseName, LaunchNodeInfo } from "@/renderer/models";
import { generateUniqueId, xor } from "@/renderer/utils/index";
import {
  CmdType,
  CmdTypes,
  TEditorConfig,
  TFileRange,
  TLaunchArg,
  TParameterRequest,
  TPublisherConfig,
  TSubscriberConfig,
} from "@/types";
import { TServiceConfig } from "@/types/ServiceManager";
import { TTerminalConfig } from "@/types/TerminalManager";
import { TContentId } from "../components/layout/LayoutTabConfig";
import { createEditorId } from "../monaco/utils";
import { Provider } from "../providers";
import { isElectron, openBrowserSite } from "../utils/popout";
import { useLoggingActions } from "./LoggingContext";

export type TNavSelection = {
  triggerId: string;
  selected: string[];
  selectedNodes: string[];
  selectedProviders: string[];
};

const NO_SELECTION = {
  triggerId: "",
  selected: [],
  selectedNodes: [],
  selectedProviders: [],
};

type TOpenEditor = {
  providerId: string;
  rootLaunch: string;
  path: string;
  fileRange: TFileRange | null;
  launchArgs: TLaunchArg[];
  topLevelLaunchArgs: TLaunchArg[];
  externalKeyModifier: boolean;
  selectParameter?: TParameterRequest;
};

type TOpenEditorForParameter = {
  providerId: string;
  nodeName: string;
  paramName: string;
  paramValue?: string;
  paramType?: string;
  externalKeyModifier?: boolean;
};

type TStartPublisher = {
  providerId: string;
  topicName: string | undefined;
  topicType: string | undefined;
  externalKeyModifier: boolean;
  forceOpenTerminal: boolean;
};

type TOpenSubscriberProps = {
  providerId: string;
  topic: string;
  showOptions: boolean;
  defaultNoData: boolean;
  externalKeyModifier?: boolean;
  forceOpenTerminal?: boolean;
};

export type TServiceCallerProps = {
  providerId: string;
  serviceName: string | undefined;
  serviceType: string | undefined;
  externalKeyModifier: boolean;
  forceOpenTerminal: boolean;
};

type TOpenTerminal = {
  type: CmdType;
  providerId: string;
  node?: string;
  screen?: string;
  cmd?: string;
  externalKeyModifier?: boolean;
  forceOpenTerminal?: boolean;
  insideDomainLayout?: boolean;
  noPopout?: boolean;
  anonymous?: boolean;
};

export interface INavigationContext {
  selection: TNavSelection;
  setSelected: (triggerId: string, nodes: string[], addToHistory?: boolean) => void;
  history: TNavSelection[];
  setSelectedFromHistory: (triggerId: string) => TNavSelection;
  openEditor: (args: TOpenEditor) => void;
  openEditorForParameter: (args: TOpenEditorForParameter) => Promise<void>;
  startPublisher: (args: TStartPublisher) => void;
  openSubscriber: (args: TOpenSubscriberProps) => void;
  openServiceCaller: (args: TServiceCallerProps) => void;
  openServiceIntrospection: (args: TServiceCallerProps) => void;
  openActionSendGoal: (args: TServiceCallerProps) => void;
  openActionIntrospection: (args: TServiceCallerProps) => void;
  openTerminal: (args: TOpenTerminal) => Promise<void>;
  registerLayoutModel: (key: string, model: Model) => () => void;
  hasLayoutTab: (id: string) => boolean;
}

export const NavigationContext = createContext<INavigationContext | null>(null);

interface INavigationProvider {
  children: React.ReactNode;
}

export function NavigationProvider({ children }: INavigationProvider): React.JSX.Element {
  const logCtx = useLoggingActions();
  const rosCtx = useRosContext();
  const [editorOpenExternal] = useSetting<boolean>("editorOpenExternal");
  const [editorOpenLocation] = useSetting<string>("editorOpenLocation");
  const [publisherOpenExternal] = useSetting<boolean>("publisherOpenExternal");
  const [publisherOpenLocation] = useSetting<string>("publisherOpenLocation");
  const [subscriberOpenExternal] = useSetting<boolean>("subscriberOpenExternal");
  const [subscriberOpenLocation] = useSetting<string>("subscriberOpenLocation");
  const [serviceOpenExternal] = useSetting<boolean>("serviceOpenExternal");
  const [screenOpenExternal] = useSetting<boolean>("screenOpenExternal");
  const [logOpenExternal] = useSetting<boolean>("logOpenExternal");
  const [openAsPopout] = useSetting<boolean>("openAsPopout");
  const [dedicatedTabsFor] = useSetting<string>("dedicatedTabsFor");

  const [selection, setSelection] = useState<TNavSelection>(NO_SELECTION);
  const selectionRef = useRef<TNavSelection>(NO_SELECTION);

  const [history, setHistory] = useState<TNavSelection[]>([]);
  const layoutModelsRef = useRef<Map<string, Model>>(new Map());

  const isProviderId = useCallback(
    (id: string) => {
      return !!rosCtx.getProviderById(id);
    },
    [rosCtx]
  );

  /** Register a layout model (main or domain). Returns an unregister function. */
  const registerLayoutModel = useCallback((key: string, m: Model): (() => void) => {
    layoutModelsRef.current.set(key, m);
    return () => {
      // only remove if the entry was not replaced in the meantime
      if (layoutModelsRef.current.get(key) === m) {
        layoutModelsRef.current.delete(key);
      }
    };
  }, []);

  /** True if a tab with this id exists in any registered layout. */
  const hasLayoutTab = useCallback((id: string): boolean => {
    for (const m of layoutModelsRef.current.values()) {
      if (m.getNodeById(id)) return true;
    }
    return false;
  }, []);

  // useCallback keeps stable function references for context consumers
  const setSelected = useCallback(
    (triggerId: string, ids: string[], addToHistory = true): void => {
      const prev = selectionRef.current;
      // nothing changed -> no re-render of all context consumers
      if (
        prev.triggerId === triggerId &&
        prev.selected.length === ids.length &&
        prev.selected.every((value, index) => value === ids[index])
      ) {
        return;
      }
      const providerIds = ids.filter((id) => isProviderId(id));
      const nodeIds = ids.filter((id) => rosCtx.nodeMap.has(id));
      const next: TNavSelection = {
        triggerId,
        selected: ids,
        selectedNodes: nodeIds,
        selectedProviders: providerIds,
      };
      selectionRef.current = next;
      if (providerIds.length === 0 && addToHistory) {
        setHistory((h) => [...h, prev]);
      }
      setSelection(next);
    },
    [isProviderId, rosCtx.nodeMap]
  );

  const setSelectedFromHistory = useCallback(
    (triggerId: string): TNavSelection => {
      if (!history.length) {
        setSelected(triggerId, []);
        return NO_SELECTION;
      }
      const newHistory = history.slice(0, -1);
      const last = history[history.length - 1];
      setHistory(newHistory);
      setSelected(triggerId, last.selected, false);
      return last;
    },
    [history, setSelected]
  );

  /** Content id of the layout tab that owns this provider (host tab or domain tab). */
  const contentIdFor = useCallback(
    (provider: Provider): TContentId =>
      dedicatedTabsFor === "HOSTS" ? { providerId: provider.id } : { domainId: provider.connection.domainId },
    [dedicatedTabsFor]
  );

  const openEditor = useCallback(
    async (args: TOpenEditor): Promise<void> => {
      const {
        providerId,
        rootLaunch,
        path,
        fileRange = null,
        launchArgs,
        topLevelLaunchArgs,
        externalKeyModifier = false,
        selectParameter,
      } = args;
      const provider = rosCtx.getProviderById(providerId);
      if (!provider) return;

      const id = createEditorId(rootLaunch, provider.id);
      const openExternal = xor(editorOpenExternal, externalKeyModifier) && !hasLayoutTab(id);

      const hasExtEditor = await window.editorManager?.has(id);
      if (hasExtEditor) {
        window.editorManager?.emitFileRange(id, path, fileRange, launchArgs, selectParameter);
        return;
      }
      const editorProps: TEditorConfig = {
        id,
        providerId: provider.id,
        host: provider.connection.host,
        port: provider.connection.port,
        path,
        rootLaunch,
        fileRange,
        launchArgs,
        topLevelLaunchArgs,
        selectParameter,
      };

      if (openExternal && !isElectron()) {
        openBrowserSite("editor", id, editorProps, openAsPopout);
        return;
      }

      if (openExternal && window.editorManager) {
        window.editorManager.open(editorProps);
        return;
      }
      emitEditorSelectRange({
        editorId: id,
        filePath: path,
        fileRange: fileRange,
        launchArgs: launchArgs,
        selectParameter: selectParameter,
      });
      emitOpenComponent({
        id: id,
        title: getBaseName(rootLaunch),
        closable: true,
        component: LAYOUT_TABS.EDITOR,
        toNodeId: LAYOUT_TAB_SETS[editorOpenLocation],
        config: {
          contentId: contentIdFor(provider),
          insideDomainLayout: true,
          openExternal: true,
          editorConfig: editorProps,
        },
      });
    },
    [rosCtx, editorOpenExternal, editorOpenLocation, hasLayoutTab, openAsPopout, contentIdFor]
  );

  /** open the launch file of a node and select/insert one of its parameters */
  const openEditorForParameter = useCallback(
    async (args: TOpenEditorForParameter): Promise<void> => {
      const { providerId, nodeName, paramName, paramValue, paramType, externalKeyModifier = false } = args;
      const provider = rosCtx.getProviderById(providerId);
      if (!provider) return;

      const node = provider.rosNodes.find((n) => n.name === nodeName);
      if (!node || node.launchInfo.size === 0) {
        logCtx.error(`Could not find launch file for node: [${nodeName}]`, "", "no launch files");
        return;
      }

      // Prefer the launch file recorded on the node; otherwise fall back to the
      // first available launch file that provides this node.
      // TODO: ask user if multiple launch files provide this node
      const direct = node.launchPath ? node.launchInfo.get(node.launchPath) : undefined;
      const [rootLaunch, launchInfo]: [string | null, LaunchNodeInfo | undefined] = direct
        ? [direct.launch_name, direct]
        : Array.from(node.launchInfo.entries())[0];

      if (!rootLaunch || !launchInfo) {
        logCtx.error(`Could not find launch file for node: [${nodeName}]`, "", "no launch files");
        return;
      }

      await openEditor({
        providerId: provider.id,
        rootLaunch: rootLaunch,
        path: launchInfo.file_name || "",
        fileRange: launchInfo.file_range,
        launchArgs: launchInfo.launch_context_arg || [],
        topLevelLaunchArgs: launchInfo.topLevelArgs,
        externalKeyModifier: externalKeyModifier,
        selectParameter: {
          nodeName: node.name,
          paramName,
          paramValue,
          paramType,
          // location of the node definition - used instead of the node name lookup
          fileRange: launchInfo.file_range,
        },
      });
    },
    [rosCtx, logCtx, openEditor]
  );

  const startPublisher = useCallback(
    async (args: TStartPublisher): Promise<void> => {
      const { providerId, topicName, topicType, externalKeyModifier, forceOpenTerminal } = args;
      const provider = rosCtx.getProviderById(providerId) || rosCtx.getLocalProvider()[0];
      if (!provider) return;

      const topic = topicName || "";
      const type = topicType || "";
      const id = `pub-${provider.connection.host}-${provider.connection.port}-${topic}`;
      const openExternal = xor(publisherOpenExternal, externalKeyModifier) && !hasLayoutTab(id);

      if (forceOpenTerminal) {
        try {
          const env = provider.createRosEnv();
          const terminalCmd = await provider.cmdForType(CmdTypes.PUB, "", topic, "", "", env);
          const result = await window.commandExecutor?.execTerminal(null, `"pub ${topic}"`, terminalCmd.cmd);
          if (!result?.result) {
            logCtx.error(
              `Can't start publisher in external terminal for ${topic}`,
              `${result?.message}`,
              "publisher not started"
            );
          }
        } catch (error) {
          logCtx.error(`Can't start publisher in external terminal for ${topic}`, `${error}`, "publisher not started");
        }
        return;
      }

      const publisherProps: TPublisherConfig = {
        id,
        providerId: provider.id,
        host: provider.connection.host,
        port: provider.connection.port,
        topicName: topic,
        topicType: type,
      };

      if (openExternal && !isElectron()) {
        openBrowserSite("publisher", id, publisherProps, openAsPopout);
        return;
      }

      if (window.publishManager && (openExternal || (await window.publishManager?.has(id)))) {
        window.publishManager.start(publisherProps);
        return;
      }

      emitOpenComponent({
        id: id,
        title: topic || "unknown",
        closable: true,
        component: LAYOUT_TABS.TOPIC_PUBLISHER,
        toNodeId: LAYOUT_TAB_SETS[publisherOpenLocation],
        config: {
          insideDomainLayout: true,
          contentId: contentIdFor(provider),
          openExternal: true,
          publisherConfig: publisherProps,
        },
      });
    },
    [rosCtx, publisherOpenExternal, publisherOpenLocation, hasLayoutTab, logCtx, openAsPopout, contentIdFor]
  );

  const openSubscriber = useCallback(
    async (args: TOpenSubscriberProps): Promise<void> => {
      const {
        providerId,
        topic,
        showOptions,
        defaultNoData,
        externalKeyModifier = false,
        forceOpenTerminal = false,
      } = args;
      const provider = rosCtx.getProviderById(providerId);
      if (!provider) return;

      const id = `echo-${provider.connection.host}-${provider.connection.port}-${topic}`;
      const openExternal = xor(subscriberOpenExternal, externalKeyModifier) && !hasLayoutTab(id);

      if (forceOpenTerminal) {
        try {
          const env = provider.createRosEnv();
          const terminalCmd = await provider.cmdForType(CmdTypes.ECHO, "", topic, "", "", env);
          const result = await window.commandExecutor?.execTerminal(null, `"echo ${topic}"`, terminalCmd.cmd);
          if (!result?.result) {
            logCtx.error(
              `Can't open subscriber in external terminal for ${topic}`,
              `${result?.message};\nLook for details into terminal output of this GUI.`,
              "subscriber not started"
            );
          }
        } catch (error) {
          logCtx.error(`Can't open subscriber in external terminal for ${topic}`, `${error}`, "subscriber not started");
        }
        return;
      }

      const subscriberProps: TSubscriberConfig = {
        id,
        providerId: provider.id,
        host: provider.connection.host,
        port: provider.connection.port,
        topic,
        showOptions,
        noData: defaultNoData,
      };

      if (openExternal && !isElectron()) {
        openBrowserSite("subscriber", id, subscriberProps, openAsPopout);
        return;
      }

      if (window.subscriberManager && (openExternal || (await window.subscriberManager?.has(id)))) {
        window.subscriberManager.open(subscriberProps);
        return;
      }

      emitOpenComponent({
        id: id,
        title: topic || "unknown",
        closable: true,
        component: LAYOUT_TABS.TOPIC_ECHO,
        toNodeId: LAYOUT_TAB_SETS[subscriberOpenLocation],
        config: {
          insideDomainLayout: true,
          contentId: contentIdFor(provider),
          openExternal: true,
          subscriberConfig: subscriberProps,
        },
      });
    },
    [rosCtx, subscriberOpenExternal, subscriberOpenLocation, hasLayoutTab, logCtx, openAsPopout, contentIdFor]
  );

  const openServiceCaller = useCallback(
    async (args: TServiceCallerProps): Promise<void> => {
      const provider = rosCtx.getProviderById(args.providerId) || rosCtx.getLocalProvider()[0];
      if (!provider) return;

      const topic = args.serviceName || "";
      const type = args.serviceType || "";
      const id = `service-call-${provider.connection.host}-${provider.connection.port}-${topic}`;
      const openExternal = xor(serviceOpenExternal, args.externalKeyModifier) && !hasLayoutTab(id);

      // if (forceOpenTerminal) {
      //   try {
      //     const env = provider.createRosEnv();
      //     const terminalCmd = await provider.cmdForType(CmdTypes.SERVICE_CALL, "", topic, "", "", env);
      //     const result = await window.commandExecutor?.execTerminal(null, `"pub ${topic}"`, terminalCmd.cmd);
      //     if (!result?.result) {
      //       logCtx.error(
      //         `Can't call service in external terminal for ${topic}`,
      //         `${result?.message}`,
      //         "service not started"
      //       );
      //     }
      //   } catch (error) {
      //     logCtx.error(`Can't start service in external terminal for ${topic}`, `${error}`, "service not started");
      //   }
      //   return;
      // }

      const serviceProps: TServiceConfig = {
        id,
        providerId: provider.id,
        host: provider.connection.host,
        port: provider.connection.port,
        serviceName: topic,
        serviceType: type,
        htmlName: "serviceCaller",
      };

      if (openExternal && !isElectron()) {
        openBrowserSite(serviceProps.htmlName, id, serviceProps, openAsPopout);
        return;
      }

      if (window.serviceManager && (openExternal || (await window.serviceManager?.has(id)))) {
        window.serviceManager.start(serviceProps);
        return;
      }

      emitOpenComponent({
        id: id,
        title: topic || "unknown",
        closable: true,
        component: LAYOUT_TABS.SERVICE_CALLER,
        toNodeId: LAYOUT_TAB_SETS.BORDER_RIGHT,
        config: {
          insideDomainLayout: true,
          contentId: contentIdFor(provider),
          openExternal: true,
          serviceCallerConfig: serviceProps,
        },
      });
    },
    [rosCtx, serviceOpenExternal, hasLayoutTab, openAsPopout, contentIdFor]
  );

  const openServiceIntrospection = useCallback(
    async (args: TServiceCallerProps): Promise<void> => {
      const provider = rosCtx.getProviderById(args.providerId) || rosCtx.getLocalProvider()[0];
      if (!provider) return;

      const topic = args.serviceName || "";
      const type = args.serviceType || "";
      const id = `service-introspection-${provider.connection.host}-${provider.connection.port}-${topic}`;
      const openExternal = xor(serviceOpenExternal, args.externalKeyModifier) && !hasLayoutTab(id);

      const serviceProps: TServiceConfig = {
        id,
        providerId: provider.id,
        host: provider.connection.host,
        port: provider.connection.port,
        serviceName: topic,
        serviceType: type,
        htmlName: "serviceIntrospection",
      };

      if (openExternal && !isElectron()) {
        openBrowserSite(serviceProps.htmlName, id, serviceProps, openAsPopout);
        return;
      }
      if (window.serviceManager && (openExternal || (await window.serviceManager?.has(id)))) {
        window.serviceManager.start(serviceProps);
        return;
      }

      emitOpenComponent({
        id: id,
        title: topic || "unknown",
        closable: true,
        component: LAYOUT_TABS.SERVICE_INTROSPECTION,
        toNodeId: LAYOUT_TAB_SETS.BORDER_RIGHT,
        config: {
          insideDomainLayout: true,
          contentId: contentIdFor(provider),
          openExternal: true,
          serviceIntrospectionConfig: serviceProps,
        },
      });
    },
    [rosCtx, serviceOpenExternal, hasLayoutTab, openAsPopout, contentIdFor]
  );

  const openActionSendGoal = useCallback(
    async (args: TServiceCallerProps): Promise<void> => {
      const provider = rosCtx.getProviderById(args.providerId) || rosCtx.getLocalProvider()[0];
      if (!provider) return;

      const topic = args.serviceName || "";
      const type = args.serviceType || "";
      const id = `action-get-goal-${provider.connection.host}-${provider.connection.port}-${topic}`;
      const openExternal = xor(serviceOpenExternal, args.externalKeyModifier) && !hasLayoutTab(id);

      const serviceProps: TServiceConfig = {
        id,
        providerId: provider.id,
        host: provider.connection.host,
        port: provider.connection.port,
        serviceName: topic,
        serviceType: type,
        htmlName: "actionSendGoal",
      };

      if (openExternal && !isElectron()) {
        openBrowserSite(serviceProps.htmlName, id, serviceProps, openAsPopout);
        return;
      }
      if (window.serviceManager && (openExternal || (await window.serviceManager?.has(id)))) {
        window.serviceManager.start(serviceProps);
        return;
      }

      emitOpenComponent({
        id: id,
        title: topic || "unknown",
        closable: true,
        component: LAYOUT_TABS.ACTION_SEND_GOAL,
        toNodeId: LAYOUT_TAB_SETS.BORDER_RIGHT,
        config: {
          insideDomainLayout: true,
          contentId: contentIdFor(provider),
          openExternal: true,
          actionConfig: serviceProps,
        },
      });
    },
    [rosCtx, serviceOpenExternal, hasLayoutTab, openAsPopout, contentIdFor]
  );

  const openActionIntrospection = useCallback(
    async (args: TServiceCallerProps): Promise<void> => {
      const provider = rosCtx.getProviderById(args.providerId) || rosCtx.getLocalProvider()[0];
      if (!provider) return;

      const topic = args.serviceName || "";
      const type = args.serviceType || "";
      const id = `action-introspection-${provider.connection.host}-${provider.connection.port}-${topic}`;
      const openExternal = xor(serviceOpenExternal, args.externalKeyModifier) && !hasLayoutTab(id);

      const serviceProps: TServiceConfig = {
        id,
        providerId: provider.id,
        host: provider.connection.host,
        port: provider.connection.port,
        serviceName: topic,
        serviceType: type,
        htmlName: "actionIntrospection",
      };

      if (openExternal && !isElectron()) {
        openBrowserSite(serviceProps.htmlName, id, serviceProps, openAsPopout);
        return;
      }
      if (window.serviceManager && (openExternal || (await window.serviceManager?.has(id)))) {
        window.serviceManager.start(serviceProps);
        return;
      }

      emitOpenComponent({
        id: id,
        title: topic || "unknown",
        closable: true,
        component: LAYOUT_TABS.ACTION_INTROSPECTION,
        toNodeId: LAYOUT_TAB_SETS.BORDER_RIGHT,
        config: {
          insideDomainLayout: true,
          contentId: contentIdFor(provider),
          openExternal: true,
          actionIntrospectionConfig: serviceProps,
        },
      });
    },
    [rosCtx, serviceOpenExternal, hasLayoutTab, openAsPopout, contentIdFor]
  );

  const openTerminal = useCallback(
    async (args: TOpenTerminal): Promise<void> => {
      const {
        type,
        providerId,
        node = "",
        screen = "",
        cmd = "",
        externalKeyModifier = false,
        forceOpenTerminal = false,
        insideDomainLayout = true,
        noPopout,
        anonymous = false,
      } = args;
      logCtx.debug(`Start terminal ${type}@${providerId} for ${node || screen || cmd}`);
      const provider = rosCtx.getProviderById(providerId);
      if (!provider) return;

      const id = `terminal-${type}-${provider.connection.host}-${provider.connection.port}-${screen || node || (anonymous ? generateUniqueId() : "")}`;
      console.log(`ID: ${id}`);
      console.log(`exists: ${hasLayoutTab(id)}`);
      const openExternal =
        (type === CmdTypes.SCREEN
          ? xor(screenOpenExternal, externalKeyModifier)
          : xor(logOpenExternal, externalKeyModifier)) && !hasLayoutTab(id);

      logCtx.debug(`openExternal ${openExternal}`);
      const env = provider.createRosEnv();
      if (forceOpenTerminal) {
        try {
          const terminalCmd = await provider.cmdForType(type, node, "", screen, cmd, env);
          logCtx.debug(`terminalCmd ${JSON.stringify(terminalCmd)}`);
          const result = await window.commandExecutor?.execTerminal(
            provider.isLocalHost ? null : { host: provider.host() },
            `"${type.toLocaleUpperCase()} ${node}@${provider.host()}"`,
            terminalCmd.cmd
          );
          if (!result?.result) {
            logCtx.error(
              `Can't open external terminal on ${provider.host()}`,
              `${result?.message}`,
              "no external terminal"
            );
          }
        } catch (error) {
          logCtx.error(`Can't open external terminal on ${provider.host()}`, `${error}`, "no external terminal");
        }
        return;
      }

      const terminalProps: TTerminalConfig = {
        id,
        providerId: provider.id,
        host: provider.connection.host,
        port: provider.connection.port,
        cmdType: type,
        node,
        screen,
        cmd,
        env,
      };
      if (openExternal && !isElectron()) {
        logCtx.debug(`openBrowserSite ${openExternal}`);
        openBrowserSite("terminal", id, terminalProps, openAsPopout);
        return;
      }

      if (window.terminalManager && (openExternal || (await window.terminalManager?.has(id)))) {
        logCtx.debug(`window.terminalManager ${JSON.stringify(terminalProps)}`);
        window.terminalManager.open(terminalProps);
        return;
      }

      logCtx.debug(`emitOpenComponent ${JSON.stringify(terminalProps)}`);
      emitOpenComponent({
        id: id,
        title: node || `${type}_${provider.connection.host}`,
        closable: true,
        component: LAYOUT_TABS.TERMINAL,
        toNodeId: LAYOUT_TAB_SETS.BORDER_BOTTOM,
        config: {
          insideDomainLayout: insideDomainLayout,
          contentId: contentIdFor(provider),
          openExternal: !noPopout,
          terminalType: type,
          terminalConfig: terminalProps,
        },
      });
    },
    [rosCtx, hasLayoutTab, logCtx, logOpenExternal, screenOpenExternal, openAsPopout, contentIdFor]
  );

  const value = useMemo<INavigationContext>(
    () => ({
      selection,
      setSelected,
      history,
      setSelectedFromHistory,
      openEditor,
      openEditorForParameter,
      openSubscriber,
      openServiceCaller,
      openServiceIntrospection,
      openActionSendGoal,
      openActionIntrospection,
      openTerminal,
      startPublisher,
      registerLayoutModel,
      hasLayoutTab,
    }),
    [
      selection,
      setSelected,
      history,
      setSelectedFromHistory,
      openEditor,
      openEditorForParameter,
      openSubscriber,
      openServiceCaller,
      openServiceIntrospection,
      openActionSendGoal,
      openActionIntrospection,
      openTerminal,
      startPublisher,
      registerLayoutModel,
      hasLayoutTab,
    ]
  );

  return <NavigationContext.Provider value={value}>{children}</NavigationContext.Provider>;
}

export default NavigationContext;
