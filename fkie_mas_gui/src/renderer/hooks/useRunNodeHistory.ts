import { useCallback, useMemo } from "react";

import { useAppState } from "@/renderer/hooks/useAppState";

export type TRunNodeHistoryEntry = {
  id: number;
  /** Optional user label (not the ROS node name) */
  label: string;
  favorite: boolean;
  packageName: string;
  binary: string;
  nodeName: string;
  namespace: string;
  args: string;
  rosArgs: string;
  prefix: string;
  createdAt: number;
};

export interface RunNodeHistoryActions {
  entries: TRunNodeHistoryEntry[];
  addEntry: (entry: Omit<TRunNodeHistoryEntry, "id">) => void;
  updateMeta: (id: number, updates: { label?: string; favorite?: boolean }) => void;
  deleteEntry: (id: number) => void;
  deleteNonFavorites: () => void;
}

const NAMESPACE = "run-node";
/** Hard limit of stored entries, oldest non-favorites are trimmed first */
export const RUN_NODE_HISTORY_MAX = 10;
const EMPTY: TRunNodeHistoryEntry[] = [];

/** Identity of an entry, used to avoid duplicates */
function entryKey(e: Omit<TRunNodeHistoryEntry, "id">): string {
  return JSON.stringify([e.packageName, e.binary, e.nodeName, e.namespace, e.args, e.rosArgs, e.prefix]);
}

/** History of manually started ROS 2 nodes, stored in the app state. */
export function useRunNodeHistory(): RunNodeHistoryActions {
  const { value: all, set: setAll } = useAppState<TRunNodeHistoryEntry[]>(NAMESPACE, "history", EMPTY, {
    version: 1,
  });

  const entries = useMemo(
    () =>
      [...all].sort((a, b) => {
        if (a.favorite !== b.favorite) return a.favorite ? -1 : 1;
        return b.id - a.id;
      }),
    [all]
  );

  const addEntry = useCallback(
    (entry: Omit<TRunNodeHistoryEntry, "id">): void => {
      setAll((prev) => {
        const key = entryKey(entry);
        const existing = prev.find((e) => entryKey(e) === key);
        const rest = prev.filter((e) => e !== existing);
        const maxId = prev.reduce((max, e) => Math.max(max, e.id), 0);
        // an identical start moves to the top and keeps label and favorite flag
        const next: TRunNodeHistoryEntry[] = [
          ...rest,
          {
            ...entry,
            id: maxId + 1,
            label: existing?.label ?? entry.label,
            favorite: existing?.favorite ?? entry.favorite,
          },
        ];
        // trim: non-favorites first, oldest first
        next.sort((a, b) => {
          if (a.favorite !== b.favorite) return a.favorite ? 1 : -1;
          return a.id - b.id;
        });
        while (next.length > RUN_NODE_HISTORY_MAX) next.shift();
        return next;
      });
    },
    [setAll]
  );

  const updateMeta = useCallback(
    (id: number, updates: { label?: string; favorite?: boolean }): void => {
      setAll((prev) => prev.map((e) => (e.id === id ? { ...e, ...updates } : e)));
    },
    [setAll]
  );

  const deleteEntry = useCallback(
    (id: number): void => {
      setAll((prev) => prev.filter((e) => e.id !== id));
    },
    [setAll]
  );

  const deleteNonFavorites = useCallback((): void => {
    setAll((prev) => prev.filter((e) => e.favorite));
  }, [setAll]);

  return { entries, addEntry, updateMeta, deleteEntry, deleteNonFavorites };
}
