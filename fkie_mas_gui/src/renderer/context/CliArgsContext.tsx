import { CliArgsProvider as BaseProvider, type CliArgsDefinitions } from "@app-cli/renderer";
import React from "react";
import CliArgs from "../assets/cliArgs.json";

export { CliArgsContext, type ICliArgsContext } from "@app-cli/renderer";

// module constant: the provider reloads when the reference changes
const DEFINITIONS = CliArgs as CliArgsDefinitions;

export function CliArgsProvider({ children }: { children: React.ReactNode }): React.ReactElement {
  return <BaseProvider definitions={DEFINITIONS}>{children}</BaseProvider>;
}

export default CliArgsProvider;
