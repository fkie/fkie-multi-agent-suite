import { Alert, AlertTitle, Box } from "@mui/material";
import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { useCustomEventListener } from "react-custom-events";
import { useSetting } from "@/lib/app-settings/renderer";
import TerminalClient from "@/renderer/components/TerminalClient/TerminalClient";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { TCmdTerminal } from "@/renderer/providers";
import { ConnectionState, EventProviderState } from "@/renderer/providers/events";
import { EVENT_PROVIDER_STATE } from "@/renderer/providers/eventTypes";
import Provider from "@/renderer/providers/Provider";
import { CmdType, CmdTypes, TEnvEntry } from "@/types";
import { emitCloseComponent } from "../../../components/layout/events";

interface SingleTerminalPanelProps {
  id: string;
  type: CmdType;
  provider: Provider;
  nodeName?: string;
  screen?: string;
  cmd?: string;
  env?: TEnvEntry[];
}

export default function SingleTerminalPanel(props: SingleTerminalPanelProps): React.JSX.Element {
  const { id, type, provider, nodeName = "", screen = "", cmd = "", env = [] } = props;

  const rosCtx = useRosContext();
  const [initialCommands, setInitialCommands] = useState<TCmdTerminal[]>([]);
  const [providerId, setProviderId] = useState("");
  const [currentHost, setCurrentHost] = useState<string>();
  const [ttydPort, setTtydPort] = useState<number>(8681);
  const [lastScreenUsed, setLastScreenUsed] = useState("");
  const [sessionId, setSessionId] = useState(provider.id);
  const [errorHighlighting, setErrorHighlighting] = useState(false);
  const [colorizeHosts] = useSetting<boolean>("colorizeHosts");
  const [error, setError] = useState<string | undefined>();
  const initRequestRef = useRef(0);
  const [connected, setConnected] = useState(provider.connectionState === ConnectionState.STATES.CONNECTED);

  const initializeTerminal = useCallback(
    async (newScreen = "") => {
      // newer calls invalidate older ones
      const requestId = ++initRequestRef.current;
      if (!provider) {
        setCurrentHost(undefined);
        return;
      }
      setProviderId(provider.id);
      setCurrentHost(provider.host());

      const sid = `${provider.id}-${nodeName.replaceAll("/", "")}-${cmd}`;
      setSessionId(sid);

      const terminalCmd = await provider.cmdForType(type, nodeName, "", newScreen, cmd, env);
      // ignore outdated result
      if (requestId !== initRequestRef.current) return;

      if (!terminalCmd.success) {
        setError(terminalCmd.error);
      }
      if (type !== CmdTypes.SET_TIME && terminalCmd.cmd) {
        setInitialCommands([terminalCmd]);
      }
      if (type === CmdTypes.SCREEN) {
        setLastScreenUsed(terminalCmd.screen);
        // no screen available -> log is shown instead: highlight errors
        setErrorHighlighting(!terminalCmd.screen);
      }
    },
    [cmd, nodeName, provider, type, env]
  );

  useCustomEventListener(EVENT_PROVIDER_STATE, (data: EventProviderState) => {
    if (data.provider.id === provider.id && data.newState === ConnectionState.STATES.CONNECTED) {
      setConnected(true);
      setError("");
      initializeTerminal(screen);
    }
  });

  const updateScreenName = useCallback(() => {
    // screens are only valid after the provider finished its initial update
    if (!connected) return;
    if (nodeName && type === CmdTypes.SCREEN) {
      const nodes = rosCtx.mapProviderRosNodes.get(provider.id);
      const screens: string[] = [];
      if (nodes) {
        for (const n of nodes) {
          if (n.name === nodeName && n.screens) {
            screens.push(...n.screens);
          }
        }
      }
      if (!screens.includes(screen) && !screens.includes(lastScreenUsed)) {
        if (screens.length > 0) {
          // screen changed, reload the component
          // [lastScreenUsed] prevents unnecessary reloads
          setInitialCommands(() => []);
          initializeTerminal(screens[0]);
        } else if (lastScreenUsed) {
          // Open Log if no screen is available
          setInitialCommands(() => []);
          initializeTerminal("");
        }
      }
    }
  }, [initializeTerminal, lastScreenUsed, connected, nodeName, provider, rosCtx.mapProviderRosNodes, screen, type]);

  const updateTTYDPort = useCallback(() => {
    const ttydNodes = rosCtx.mapProviderRosNodes.get(provider.id)?.filter((n) => {
      return n.name.startsWith("/ttyd-");
    });
    if (ttydNodes && ttydNodes?.length > 0) {
      const splits = ttydNodes[0].name.split("-");
      if (splits && splits.length > 1) {
        setTtydPort(Number.parseInt(splits[1], 10));
      }
    }
  }, [provider, rosCtx.mapProviderRosNodes]);

  // load commands initially
  // biome-ignore lint/correctness/useExhaustiveDependencies: should run on mount
  useEffect(() => {
    initializeTerminal(screen);
  }, []);

  // update the terminal every time the node screen changes
  // biome-ignore lint/correctness/useExhaustiveDependencies: nodes map and connected state are triggers
  useEffect(() => {
    updateScreenName();
    updateTTYDPort();
  }, [rosCtx.mapProviderRosNodes, connected]);

  const getHostStyle = useCallback(
    function getHostStyle(): object {
      const base = {
        flexGrow: 1,
        minHeight: 0,
        // border must not add to height: 100%
        boxSizing: "border-box",
      };
      if (providerId && colorizeHosts) {
        return {
          ...base,
          borderTopStyle: "solid",
          borderTopColor: rosCtx.providerColor(providerId),
          borderTopWidth: "0.3em",
        };
      }
      return base;
    },
    [providerId, colorizeHosts, rosCtx.providerColor]
  );

  const createTerminalView = useMemo(() => {
    return (
      <Box
        key={id}
        // scrolling is owned by xterm's viewport, an outer scrollbar would not match the buffer
        sx={{
          width: "100%",
          height: "100%",
          display: "flex",
          flexDirection: "column",
          overflow: "hidden",
          minHeight: 0,
        }}
        style={getHostStyle()}
      >
        {!nodeName && type !== CmdTypes.CMD && type !== CmdTypes.TERMINAL && (
          <Alert severity="info">
            <AlertTitle>Please select a node</AlertTitle>
          </Alert>
        )}
        {error && (
          <Alert severity="error">
            <AlertTitle>{error}</AlertTitle>
          </Alert>
        )}

        {!currentHost && <Alert severity="info">Wait until the provider is initialized: [{provider.id}]</Alert>}

        {currentHost && nodeName && initialCommands.length > 0 && type !== CmdTypes.CMD && (
          <TerminalClient
            key={`term-${id}`}
            sessionId={sessionId}
            wsUrl={`ws://${currentHost}:${ttydPort}/ws`}
            type={type}
            initialCommands={initialCommands}
            name={`${nodeName}`}
            errorHighlighting={errorHighlighting}
            onCtrlD={() => {
              window.terminalManager?.close(id);
              emitCloseComponent({ id: id });
            }}
          />
        )}
        {currentHost && cmd && initialCommands.length > 0 && (
          <TerminalClient
            key={`term-cmd-${id}`}
            sessionId={sessionId}
            wsUrl={`ws://${currentHost}:${ttydPort}/ws`}
            type={type}
            initialCommands={initialCommands}
            name={`${cmd.replaceAll("/", " ")}`}
            errorHighlighting={errorHighlighting}
            onCtrlD={() => {
              window.terminalManager?.close(id);
              emitCloseComponent({ id: id });
            }}
          />
        )}
        {currentHost && type === CmdTypes.TERMINAL && (
          <TerminalClient
            key={`term-terminal-${id}`}
            sessionId={sessionId}
            wsUrl={`ws://${currentHost}:${ttydPort}/ws`}
            type={type}
            initialCommands={initialCommands}
            name={"bash"}
            errorHighlighting={errorHighlighting}
            onCtrlD={() => {
              window.terminalManager?.close(id);
              emitCloseComponent({ id: id });
            }}
          />
        )}
        {currentHost && type === CmdTypes.SET_TIME && (
          <TerminalClient
            key={`set-time-${id}`}
            type={type}
            sessionId={sessionId}
            provider={rosCtx.getProviderById(cmd)}
            remoteProvider={rosCtx.getProviderById(provider.id)}
            wsUrl={`ws://${currentHost}:${ttydPort}/ws`}
            initialCommands={initialCommands}
            name={"bash"}
            errorHighlighting={errorHighlighting}
            onCtrlD={() => {
              window.terminalManager?.close(id);
              emitCloseComponent({ id: id });
            }}
          />
        )}
      </Box>
    );
  }, [
    error,
    cmd,
    currentHost,
    id,
    initialCommands,
    nodeName,
    provider,
    sessionId,
    type,
    ttydPort,
    errorHighlighting,
    getHostStyle,
    rosCtx.getProviderById,
  ]);

  return createTerminalView;
}
