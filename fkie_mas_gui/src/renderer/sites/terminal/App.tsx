import { Alert, Stack } from "@mui/material";
import { parseJsonParam, useExternalProvider, useWindowCloseHandler } from "@/renderer/hooks";
import { cmdTypeFromString, TEnvEntry } from "@/types";
import SingleTerminalPanel from "../../pages/NodeManager/panels/SingleTerminalPanel";
import TerminalProvider from "../../providers/TerminalProvider";

export default function TerminalApp(): React.JSX.Element {
  const { ready, connectingHost } = useExternalProvider({
    parseExtra: (params, onError) => ({
      cmdType: params.get("cmdType"),
      info: cmdTypeFromString(params.get("cmdType")),
      node: params.get("node") ?? "",
      screen: params.get("screen") ?? "",
      cmd: params.get("cmd") ?? "",
      env: parseJsonParam<TEnvEntry[]>(params.get("env"), [], "env", onError),
    }),
    title: (_values, extra) => `${extra.cmdType} - ${extra.node || "bash"}`,
    createProvider: ({ logCtxRef, settingsCtxRef, host, port }) =>
      new TerminalProvider(logCtxRef, settingsCtxRef, host, "", port, false),
  });

  // nothing to stop, the window is just closed
  useWindowCloseHandler(window.terminalManager);

  return (
    <Stack sx={{ width: "100%", height: "100%", flexGrow: 1, minHeight: 0, overflow: "hidden" }}>
      {connectingHost && (
        <Alert severity="info" style={{ minWidth: 0 }}>
          connecting to {connectingHost}
        </Alert>
      )}
      {ready && (
        <SingleTerminalPanel
          id={ready.id}
          type={ready.extra.info}
          provider={ready.provider}
          nodeName={ready.extra.node}
          screen={ready.extra.screen}
          cmd={ready.extra.cmd}
          env={ready.extra.env}
        />
      )}
    </Stack>
  );
}
