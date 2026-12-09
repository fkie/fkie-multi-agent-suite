import { useMemo } from "react";

import { useAutoUpdateContext } from "@/renderer/context/AutoUpdateContext";
import { useAppState } from "@/renderer/hooks/useAppState";

// valid unix user names, prevents shell injection in the copied command
export const USER_NAME_REGEX = /^[a-z_][a-z0-9_-]{0,31}$/i;

/** Returns a valid user name or undefined (empty input means root) */
export function resolveRunAsUser(asOther: boolean, user: string | null | undefined): string | undefined {
  if (!asOther) return undefined;
  const trimmed = (user ?? "").trim() || "root";
  return USER_NAME_REGEX.test(trimmed) ? trimmed : undefined;
}

export interface IUpdateRunAs {
  updateWithGui: boolean;
  setUpdateWithGui: (value: boolean) => void;
  updateAsOther: boolean;
  setUpdateAsOther: (value: boolean) => void;
  updateUser: string;
  setUpdateUser: (value: string) => void;
  /** Is the entered user name valid? (empty = root = valid) */
  userValid: boolean;
  /** Normalized user name, "root" if the field is empty */
  trimmedUser: string;
  /** User for "su <user> -c", undefined if sudo is used or the name is invalid */
  runAsUser: string | undefined;
}

/** Persistent settings for the manual update command, usable in any component */
export function useUpdateRunAs(): IUpdateRunAs {
  const { value: updateWithGui, set: setUpdateWithGui } = useAppState<boolean>("updater", "updateWithGui", true);
  const { value: updateAsOther, set: setUpdateAsOther } = useAppState<boolean>("updater", "updateAsOther", false);
  const { value: updateUser, set: setUpdateUser } = useAppState<string>("updater", "updateUser", "root");

  return useMemo(() => {
    const trimmedUser = (updateUser ?? "").trim() || "root";
    return {
      updateWithGui,
      setUpdateWithGui,
      updateAsOther,
      setUpdateAsOther,
      updateUser: updateUser ?? "",
      setUpdateUser,
      trimmedUser,
      userValid: USER_NAME_REGEX.test(trimmedUser),
      runAsUser: resolveRunAsUser(updateAsOther, updateUser),
    };
  }, [updateWithGui, setUpdateWithGui, updateAsOther, setUpdateAsOther, updateUser, setUpdateUser]);
}

/** Ready-to-use update command, based on the persistent settings. Needs AutoUpdateProvider. */
export function useUpdateCli(ros = true): string {
  const auCtx = useAutoUpdateContext();
  const { updateWithGui, runAsUser } = useUpdateRunAs();
  return auCtx.getUpdateCli(updateWithGui, ros, runAsUser);
}
