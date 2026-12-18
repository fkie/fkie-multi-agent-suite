export const DialogManagerEvents = {
  openFile: "dialog:openFile",
  openDirectory: "dialog:openDirectory",
  readTextFile: "dialog:readTextFile",
  listDirectory: "dialog:listDirectory",
  openYamlFile: "dialog:openYamlFile",
};

/** The part of the dialog manager that is exposed to the renderer by the preload script. */
export type TDialogManagerApi = Omit<TDialogManager, "registerHandlers" | "quit">;
export type TTextFileResult = { result: boolean; content: string; message: string };
/** canceled: the user closed the dialog (no error). */
export type TYamlFileResult = { result: boolean; canceled: boolean; content: string; message: string };
export type TDirectoryEntry = { name: string; path: string };
export type TDirectoryListing = { result: boolean; entries: TDirectoryEntry[]; message: string };

export type TDialogManager = {
  openFile: (defaultPath: string) => Promise<string | null>;
  openDirectory: (defaultPath: string) => Promise<string | null>;
  /** Reads a small text file. The main process only allows whitelisted extensions (.ron). */
  readTextFile: (filePath: string) => Promise<TTextFileResult>;
  /** Lists files with the given (whitelisted) extension. A missing folder returns an empty list. */
  listDirectory: (dirPath: string, extension: string) => Promise<TDirectoryListing>;
  /** Lets the user pick a YAML file and returns its content. The renderer cannot choose the path. */
  openYamlFile: () => Promise<TYamlFileResult>;
  registerHandlers: () => void;
  quit: () => void;
};
