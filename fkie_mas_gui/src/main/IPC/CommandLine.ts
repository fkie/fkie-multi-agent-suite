import { CommandLine as BaseCommandLine } from "@app-cli/main";
import { CliArgsDefinitions } from "@app-cli/shared";
import CliArgs from "../../renderer/assets/cliArgs.json";

export default class CommandLine extends BaseCommandLine {
  constructor() {
    super({ definitions: CliArgs as CliArgsDefinitions });
  }
}
