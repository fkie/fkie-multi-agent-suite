import { Alert, Stack } from "@mui/material";
import { useEffect, useState } from "react";

import { useAlwaysCurrentRef } from "@/renderer/hooks/useAlwaysCurrentRef";
import { useLoggingContext } from "@/renderer/hooks/useLoggingContext";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { useSettingsContext } from "@/renderer/hooks/useSettingsContext";
import { CmdType, cmdTypeFromString, TEnvEntry } from "@/types";
import SingleTerminalPanel from "../../pages/NodeManager/panels/SingleTerminalPanel";
import TerminalProvider from "../../providers/TerminalProvider";

interface ITerminalInfo {
  id: string;
  provider: TerminalProvider;
  info: CmdType;
  node: string;
  screen: string;
  cmd: string;
  env: TEnvEntry[];
}

export default function TerminalApp(): React.JSX.Element {
  const logCtx = useLoggingContext();
  const rosCtx = useRosContext();
  const settingsCtx = useSettingsContext();
  const logCtxRef = useAlwaysCurrentRef(logCtx);
  const settingsCtxRef = useAlwaysCurrentRef(settingsCtx);
  const [connectingHost, setConnectingHost] = useState<string>("");
  const [paramInfo, setParamInfo] = useState<ITerminalInfo | null>(null);

  async function initProvider(): Promise<void> {
    const queryString = window.location.search;
    console.log(`queryString: ${queryString}`);
    const urlParams = new URLSearchParams(queryString);
    const id = urlParams.get("id");
    const host = urlParams.get("host");
    const port = urlParams.get("port");
    const info = urlParams.get("cmdType");
    const node = urlParams.get("node");
    const screen = urlParams.get("screen");
    const cmd = urlParams.get("cmd");
    const envParam = urlParams.get("env");
    const env = envParam ? JSON.parse(envParam) : [];
    console.log(`ENV from url params: ${JSON.stringify(env)}`);
    if (!host || !port) {
      logCtx.error(`invalid address ${host}:${port}`, "");
      return;
    }
    if (!id) {
      logCtx.error(`no id found ${id}`, "");
      return;
    }
    const nodeName = node ? node : "bash";
    document.title = `${info} - ${nodeName}`;
    const prov = new TerminalProvider(logCtxRef, settingsCtxRef, host, "", Number.parseInt(port, 10), false);
    setConnectingHost(`${prov.connection.uri}`);
    if (await prov.init()) {
      rosCtx.addProvider(prov);
      setConnectingHost("");
      setParamInfo({
        id: id,
        provider: prov,
        info: cmdTypeFromString(info),
        node: node ? node : "",
        screen: screen ? screen : "",
        cmd: cmd || "",
        env: env || [],
      });
    } else {
      logCtx.error(`connection to ${host}:${port} failed`, "");
    }
  }

  // biome-ignore lint/correctness/useExhaustiveDependencies: initProvider should only be called once on mount
  useEffect(() => {
    // Anything in here is fired on component mount.
    window.terminalManager?.onClose((id: string) => {
      // close window on stop request
      window.terminalManager?.close(id);
    });
    initProvider();
    return (): void => {
      // Anything in here is fired on component unmount.
    };
  }, []);

  return (
    <Stack sx={{ width: "100%", height: "100vh" }}>
      {connectingHost && (
        <Alert severity="info" style={{ minWidth: 0 }}>
          connecting to {connectingHost}
        </Alert>
      )}

      {paramInfo && rosCtx.mapProviderRosNodes.size > 0 && (
        <SingleTerminalPanel
          id={paramInfo.id}
          type={paramInfo.info}
          provider={paramInfo.provider}
          nodeName={paramInfo.node}
          screen={paramInfo.screen}
          cmd={paramInfo.cmd}
          env={paramInfo.env}
        />
      )}
    </Stack>
  );
}
