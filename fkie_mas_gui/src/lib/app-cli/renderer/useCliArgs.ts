import { useContext } from "react";
import { CliArgsContext, type ICliArgsContext } from "./CliArgsContext";

export function useCliArgs(): ICliArgsContext {
  const context = useContext(CliArgsContext);
  if (!context) throw new Error("useCliArgs must be used inside CliArgsProvider");
  return context;
}
