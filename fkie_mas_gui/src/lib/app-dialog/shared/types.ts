export const DialogManagerEvents = {
  openFile: "dialog:openFile",
  openDirectory: "dialog:openDirectory",
  readTextFile: "dialog:readTextFile",
  listDirectory: "dialog:listDirectory",
};

/** The part of the dialog manager that is exposed to the renderer by the preload script. */
export type TDialogManagerApi = Omit<TDialogManager, "registerHandlers" | "quit">;
export type TTextFileResult = { result: boolean; content: string; message: string };
export type TDirectoryEntry = { name: string; path: string };
export type TDirectoryListing = { result: boolean; entries: TDirectoryEntry[]; message: string };

export type TDialogManager = {
  openFile: (defaultPath: string) => Promise<string | null>;
  openDirectory: (defaultPath: string) => Promise<string | null>;
  /** Reads a small text file. The main process only allows whitelisted extensions (.ron). */
  readTextFile: (filePath: string) => Promise<TTextFileResult>;
  /** Lists files with the given (whitelisted) extension. A missing folder returns an empty list. */
  listDirectory: (dirPath: string, extension: string) => Promise<TDirectoryListing>;
  registerHandlers: () => void;
  quit: () => void;
};
