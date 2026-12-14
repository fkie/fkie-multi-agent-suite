import { useLoggingActions } from "@app-logger/renderer";
import { useAppState, useSetting } from "@app-settings/renderer";
import { JSONObject } from "@app-settings/shared";
import { ProgressInfo, UpdateInfo } from "electron-updater";
import { createContext, useCallback, useContext, useEffect, useMemo, useRef, useState } from "react";
import semver from "semver";
import GithubCredentialsDialog from "@/renderer/components/PasswordModal/GithubCredentialsDialog";
import { useNavigationContext } from "@/renderer/hooks/useNavigationContext";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { CmdTypes, TAutoUpdateManager } from "@/types";
import packageJson from "../../../package.json";

export type TAvailableVersion = {
  version: string;
  prerelease: boolean;
};

/**
 * Context providing automatic update management for both AppImage and Debian builds.
 */
export interface IAutoUpdateContext {
  autoUpdateManager: TAutoUpdateManager | null;
  checkedThisRun: boolean;
  checkForUpdate: () => void;
  updateChannel: string;
  checkTimestamp: number;
  setUpdateChannel: (channelType: "prerelease" | "release" | string) => void;
  checkingForUpdate: boolean;
  updateAvailable: UpdateInfo | null;
  downloadProgress: ProgressInfo | null;
  updateError: string;
  requestInstallUpdate: () => void;
  requestedInstallUpdate: boolean;
  isAppImage: boolean | null;
  // runAsUser: if set, the command is wrapped into "su <user> -c"
  getUpdateCli: (gui: boolean, ros: boolean, runAsUser?: string) => string;
  installDebian: (gui: boolean, ros: boolean, runAsUser?: string) => void;
  installing: boolean;
  setLocalProviderId: (providerId: string) => void;
  availableVersions: TAvailableVersion[];
}

export const AutoUpdateContext = createContext<IAutoUpdateContext | null>(null);

const MIN_DELAY_AUTO_CHECK = 86400; // 1 day (in seconds)

/** Check whether enough time has passed since the last auto update check */
function autoCheckAllowed(timestamp: number): boolean {
  return Math.floor(Date.now() / 1000) - timestamp > MIN_DELAY_AUTO_CHECK;
}

/** A pinned version looks like "1.2.3" (valid semver, not a channel name) */
function isPinnedVersion(channel: string): boolean {
  return semver.valid(channel) !== null;
}

/** Stored update info, tagged with the channel it was found for */
type TStoredUpdate = UpdateInfo & { channel?: string };

/** True if both versions are valid semver and differ (newer OR older) */
function isOtherVersion(candidate: string | undefined, current: string): boolean {
  if (!candidate || !semver.valid(candidate) || !semver.valid(current)) return false;
  return !semver.eq(candidate, current);
}

interface IAutoUpdateProviderProps {
  children: React.ReactNode;
}

export const AutoUpdateProvider = ({
  children,
}: IAutoUpdateProviderProps): ReturnType<React.FC<IAutoUpdateProviderProps>> => {
  const logCtx = useLoggingActions();
  const navCtx = useNavigationContext();
  const rosCtx = useRosContext();

  const [checkForUpdates] = useSetting<boolean>("checkForUpdates");

  // ==== State ====
  // Channel for which the automatic check already ran in this app session
  const autoCheckChannelRef = useRef<string | null>(null);
  const [autoUpdateManager, setAutoUpdateManager] = useState<TAutoUpdateManager | null>(null);
  const [checkingForUpdate, setCheckingForUpdate] = useState(false);
  const [checkedThisRun, setCheckedThisRun] = useState(false);
  const { value: storedUpdateAvailable, set: setStoredUpdateAvailable } = useAppState<TStoredUpdate | null>(
    "updater",
    "update-available",
    null
  );
  const [updateAvailable, setUpdateAvailable] = useState<UpdateInfo | null>(null);
  const [downloadProgress, setDownloadProgress] = useState<ProgressInfo | null>(null);
  const [updateError, setUpdateError] = useState("");
  const [requestedInstallUpdate, setRequestedInstallUpdate] = useState(false);
  const [installing, setInstalling] = useState(false);
  const [localProviderId, setLocalProviderId] = useState("");
  const [isAppImage, setIsAppImage] = useState<null | boolean>(null);
  const { value: updateChannel, set: setStoredChannel } = useAppState<"prerelease" | "release" | string>(
    "updater",
    "update-channel",
    "release",
    {
      version: 1,
      migrateFrom: {
        localStorageKey: "AutoUpdate:updateChannel",
      },
    }
  );
  const { value: checkTimestamp, set: setCheckTimestamp } = useAppState<number>("updater", "check-timestamp", 0);
  const { value: availableVersions, set: setAvailableVersions } = useAppState<TAvailableVersion[]>(
    "updater",
    "available-versions",
    [],
    {
      version: 1,
    }
  );
  // ==== Credentials Dialog State ====
  const [showCredentialsDialog, setShowCredentialsDialog] = useState(false);
  const credentialsResolverRef = useRef<{
    resolve: (value: { username: string; token: string } | null) => void;
  } | null>(null);

  // Stored credentials (persisted in db if user opted in)
  const { value: storedCredentials, set: setStoredCredentials } = useAppState<{
    username: string;
    token: string;
  } | null>("updater", "github-credentials", null, {
    version: 1,
    migrateFrom: {
      localStorageKey: "AutoUpdate:githubCredentials",
    },
  });

  /** Opens the credentials dialog and returns a promise with the result */
  const requestCredentials = useCallback((): Promise<{ username: string; token: string } | null> => {
    return new Promise((resolve) => {
      credentialsResolverRef.current = { resolve };
      setShowCredentialsDialog(true);
    });
  }, []);

  const handleCredentialsSubmit = useCallback(
    (username: string, token: string, remember: boolean) => {
      setShowCredentialsDialog(false);
      const creds = { username, token };

      if (remember) {
        setStoredCredentials(creds);
      } else {
        setStoredCredentials(null);
      }

      credentialsResolverRef.current?.resolve(creds);
      credentialsResolverRef.current = null;
    },
    [setStoredCredentials]
  );

  const handleCredentialsCancel = useCallback(() => {
    setShowCredentialsDialog(false);
    credentialsResolverRef.current?.resolve(null);
    credentialsResolverRef.current = null;
  }, []);

  // ─── Helper: Authenticated fetch ──────────────────────────────────────────

  /** Fetches from GitHub, optionally with provided or stored credentials */
  const fetchWithAuth = useCallback(
    async (url: string, credentials?: { username: string; token: string } | null): Promise<Response> => {
      const headers: HeadersInit = { Accept: "application/vnd.github+json" };
      const creds = credentials || storedCredentials;
      const finalHeaders = {
        ...headers,
        ...(creds && {
          Authorization: `Basic ${btoa(`${creds.username}:${creds.token}`)}`,
        }),
      };
      return fetch(url, { headers: finalHeaders });
    },
    [storedCredentials]
  );

  // ─── Core Logic ────────────────────────────────────────────────────────────

  /** Builds CLI command for updating MAS */
  const getUpdateCli = useCallback(
    (gui: boolean, ros: boolean, runAsUser?: string): string => {
      const channelOpt =
        updateChannel === "prerelease" ? " -p" : updateChannel !== "release" ? ` -s ${updateChannel}` : "";
      const args = `${!gui ? " -r" : ""}${!ros ? " -g" : ""}`;
      const branch = updateChannel === "prerelease" ? "devel" : "master";
      const installUrl = `https://raw.githubusercontent.com/fkie/fkie-multi-agent-suite/refs/heads/${branch}/scripts/install_mas_debs.sh`;
      const download = `wget -O /tmp/install_mas_debs.sh ${installUrl}`;
      if (runAsUser) {
        // -n: daemon/gui are restarted by the normal user afterwards
        // $ROS_DISTRO is expanded by the user's shell and handed over to the other shell
        const script = `bash /tmp/install_mas_debs.sh -n${channelOpt}${args}`;
        return `${download} && su ${runAsUser} -c "ROS_DISTRO=$ROS_DISTRO ${script}"`;
      }
      return `${download} && bash /tmp/install_mas_debs.sh${channelOpt}${args}`;
    },
    [updateChannel]
  );
  const getTitle = useCallback((release: JSONObject) => {
    return `Changes in version ${release.name} (${(release.published_at as string).split("T")[0]})${release.prerelease ? " prerelease" : ""}:`;
  }, []);

  /** Fetches release info directly from GitHub (with 403 handling) */
  const fetchRelease = useCallback(
    async (channel: "prerelease" | "release" | string): Promise<void> => {
      const url = "https://api.github.com/repos/fkie/fkie-multi-agent-suite/releases";

      try {
        setUpdateError("");

        // First attempt (with stored credentials if available)
        let response = await fetchWithAuth(url);

        // On 403/401: show credentials dialog and retry
        if (response.status === 403 || response.status === 401) {
          logCtx.warn("GitHub API rate limit reached or auth failed. Requesting credentials...", "", "update");

          const credentials = await requestCredentials();
          if (!credentials) {
            throw new Error("Authentication canceled");
          }

          // Retry with credentials
          response = await fetchWithAuth(url, credentials);

          if (response.status === 401 || response.status === 403) {
            // Invalid credentials — clear stored ones
            setStoredCredentials(null);
            throw new Error("Invalid credentials. Please try again.");
          }
        }

        if (!response.ok) {
          throw new Error(`HTTP ${response.status}`);
        }

        const data = await response.json();
        if (!Array.isArray(data)) throw new Error(`Unexpected GitHub API response: ${JSON.stringify(data)}`);

        // store all released versions incl. prerelease flag to allow pinning a specific one
        const versions: TAvailableVersion[] = [];
        for (const r of data) {
          const version = (r.name || r.tag_name) as string;
          if (!version || !semver.valid(version)) continue;
          if (versions.some((v) => v.version === version)) continue; // skip duplicates
          versions.push({ version: version, prerelease: !!r.prerelease || !!semver.prerelease(version) });
        }
        setAvailableVersions(versions.sort((a, b) => semver.rcompare(a.version, b.version)));

        let release: JSONObject | undefined;
        if (channel === "release") release = data.find((r) => !r.prerelease);
        else if (channel === "prerelease") release = data[0];
        else release = data.find((r) => r.name === channel);

        if (!release) throw new Error(`No ${channel} release found`);
        const pkgVersion = packageJson.version;
        console.log("Latest release:", release.name, "Current version:", pkgVersion, " data:", JSON.stringify(release));
        const target = release.name as string;
        if (isOtherVersion(target, pkgVersion)) {
          const isDowngrade = semver.lt(target, pkgVersion);
          // newer: changelog of all newer versions; older: notes of the target release only
          const sources: JSONObject[] = isDowngrade
            ? [release]
            : data.filter(
                (r: JSONObject) => !!r.name && semver.valid(r.name as string) && semver.gt(r.name as string, pkgVersion)
              );
          const changes: string[] = sources
            .map((r) => (r.body as string | undefined)?.replace("Changes", getTitle(r)))
            .filter((c): c is string => !!c);
          // GitHub data only fills a subset of UpdateInfo (files, path, sha512 are not available)
          setStoredUpdateAvailable({
            version: target,
            releaseDate: release.published_at as string,
            releaseNotes: changes,
            channel, // bind the result to the channel it was found for
          } as unknown as TStoredUpdate);
        } else {
          // target equals installed version -> drop a stale entry
          setStoredUpdateAvailable(null);
        }
      } catch (e) {
        setUpdateError(e instanceof Error ? e.message : "Unknown error during fetchRelease()");
      } finally {
        setCheckingForUpdate(false);
        setCheckedThisRun(true);
      }
    },
    [
      fetchWithAuth,
      requestCredentials,
      autoUpdateManager,
      setAvailableVersions,
      logCtx,
      setStoredCredentials,
      setStoredUpdateAvailable,
      getTitle,
    ]
  );

  /** Checks for new release versions on GitHub or via AppImage updater */
  const checkForUpdate = useCallback(
    (channelParam?: "prerelease" | "release" | string): void => {
      const channel = channelParam || updateChannel;
      logCtx.info(`Checking for new ${channel} ${isAppImage ? "AppImage" : "Debian"} update`, "", "check update");

      setUpdateAvailable(null);
      setUpdateError("");
      setDownloadProgress(null);
      setCheckingForUpdate(true);
      setCheckTimestamp(Math.floor(Date.now() / 1000));

      if (isAppImage && autoUpdateManager) {
        if (["prerelease", "release"].includes(channel)) {
          autoUpdateManager.setChannel(channel as "prerelease" | "release");
        }
        autoUpdateManager.checkForUpdate();
        setCheckedThisRun(true);
      } else {
        fetchRelease(channel);
      }
    },
    [autoUpdateManager, isAppImage, updateChannel, fetchRelease, logCtx, setCheckTimestamp]
  );

  const getLocalProviderId = useCallback(() => {
    return rosCtx.getLocalProvider()[0]?.id || "";
  }, [rosCtx]);

  const installDebian = useCallback(
    async (gui: boolean, ros: boolean, runAsUser?: string): Promise<void> => {
      logCtx.info(`Starting Debian update to ${updateAvailable?.version}`, "", "install update");
      setUpdateError("");
      const providerId = getLocalProviderId();

      if (!providerId && !window.commandExecutor) {
        return setUpdateError("Could not connect to the local TTYD. Please start it first.");
      }

      setInstalling(true);
      if (providerId) {
        await navCtx.openTerminal({
          type: CmdTypes.CMD,
          providerId,
          cmd: getUpdateCli(gui, ros, runAsUser),
          externalKeyModifier: false,
          forceOpenTerminal: false,
          insideDomainLayout: false,
        });
      } else {
        const result = await window.commandExecutor?.execTerminal(
          null,
          "update mas",
          `${getUpdateCli(gui, ros, runAsUser)} -w`
        );
        if (result) {
          if (!result.result) setUpdateError(result.message);
        } else {
          setUpdateError("commandExecutor not available");
        }
      }
      setInstalling(false);
    },
    [getUpdateCli, navCtx, logCtx, updateAvailable, getLocalProviderId]
  );

  const requestInstallUpdate = useCallback(() => {
    setUpdateError("");
    setRequestedInstallUpdate(true);
    autoUpdateManager?.quitAndInstall();
  }, [autoUpdateManager]);

  const setUpdateChannel = useCallback(
    (channel: "prerelease" | "release" | string): void => {
      if (updateChannel === channel) return;
      setStoredChannel(channel);
      // the stored update belongs to the old channel -> discard it
      setStoredUpdateAvailable(null);
      setUpdateAvailable(null);
      if (["prerelease", "release"].includes(channel))
        autoUpdateManager?.setChannel(channel as "prerelease" | "release");
    },
    [updateChannel, autoUpdateManager, setStoredChannel, setStoredUpdateAvailable]
  );

  /** Determine if we are using AppImage and maybe trigger background check */
  // const updateIsAppImage = useCallback(
  //   async (manager: TAutoUpdateManager): Promise<void> => {
  //     const result = await manager.isAppImage();
  //     setIsAppImage(result);
  //     if (checkForUpdates && result && autoCheckAllowed(checkTimestamp)) {
  //       checkForUpdate(updateChannel);
  //     }
  //   },
  //   [checkForUpdates, checkTimestamp, updateChannel, checkForUpdate]
  // );

  // ==== Effects ====
  useEffect(() => {
    if (window.autoUpdate) setAutoUpdateManager(window.autoUpdate);
  }, []);

  const updateChannelRef = useRef(updateChannel);
  useEffect(() => {
    updateChannelRef.current = updateChannel;
  }, [updateChannel]);

  // Latest refs: the IPC listeners stay registered while the callbacks always see current values
  const logCtxRef = useRef(logCtx);
  const setStoredUpdateAvailableRef = useRef(setStoredUpdateAvailable);
  useEffect(() => {
    logCtxRef.current = logCtx;
    setStoredUpdateAvailableRef.current = setStoredUpdateAvailable;
  }, [logCtx, setStoredUpdateAvailable]);

  // Register the IPC listeners exactly once per manager and remove them on cleanup
  useEffect(() => {
    if (!autoUpdateManager) return;

    const unsubscribers = [
      autoUpdateManager.onCheckingForUpdate(setCheckingForUpdate),
      autoUpdateManager.onUpdateAvailable((info) => {
        setStoredUpdateAvailableRef.current({ ...info, channel: updateChannelRef.current });
        logCtxRef.current.info(`Version ${info.version} available`, "", "update available");
      }),
      autoUpdateManager.onUpdateNotAvailable(() => setStoredUpdateAvailableRef.current(null)),
      autoUpdateManager.onDownloadProgress(setDownloadProgress),
      autoUpdateManager.onUpdateDownloaded((info) =>
        setStoredUpdateAvailableRef.current({ ...info, channel: updateChannelRef.current })
      ),
      autoUpdateManager.onUpdateError((msg) => {
        setUpdateError(msg);
        if (msg.includes("APPIMAGE")) setIsAppImage(false);
      }),
    ];

    return () => {
      for (const unsubscribe of unsubscribers) unsubscribe?.();
    };
  }, [autoUpdateManager]);

  // Detect the package type once per manager
  useEffect(() => {
    if (!autoUpdateManager) return;
    let cancelled = false;

    autoUpdateManager
      .isAppImage()
      .then((result) => {
        if (!cancelled) setIsAppImage(result);
      })
      .catch((e) => {
        console.error("isAppImage() failed:", e);
        if (!cancelled) setIsAppImage(false);
      });

    return () => {
      cancelled = true;
    };
  }, [autoUpdateManager]);

  const updateLocalProviderId = useCallback(() => {
    if (!localProviderId) {
      const local = rosCtx.getLocalProvider();
      if (local.length > 0) setLocalProviderId(local[0].id);
    }
  }, [localProviderId, rosCtx]);

  useEffect(() => {
    void rosCtx.providers;
    updateLocalProviderId();
  }, [rosCtx.providers, updateLocalProviderId]);

  useEffect(() => {
    // only show entries found for the currently selected channel and differing from the installed version
    const valid =
      !!storedUpdateAvailable &&
      storedUpdateAvailable.channel === updateChannel &&
      isOtherVersion(storedUpdateAvailable.version, packageJson.version);
    setUpdateAvailable(valid ? storedUpdateAvailable : null);
  }, [storedUpdateAvailable, updateChannel]);

  // Single automatic check: runs once per channel, after the package type is known
  useEffect(() => {
    if (!autoUpdateManager || isAppImage === null) return;
    if (autoCheckChannelRef.current === updateChannel) return;

    const allowed = autoCheckAllowed(checkTimestamp);
    const pinned = isPinnedVersion(updateChannel);

    // AppImage: background check if enabled in the settings
    const appImageCheck = isAppImage && checkForUpdates && allowed;
    // Fetch via GitHub: needs the local provider
    const providerCheck = !!localProviderId && (allowed || pinned);

    if (!appImageCheck && !providerCheck) return;

    // Mark before the call: checkForUpdate() changes checkTimestamp and re-triggers this effect
    autoCheckChannelRef.current = updateChannel;
    checkForUpdate(updateChannel);
  }, [autoUpdateManager, isAppImage, checkForUpdates, localProviderId, updateChannel, checkTimestamp, checkForUpdate]);

  const contextValue = useMemo(
    () => ({
      autoUpdateManager,
      checkForUpdate,
      checkedThisRun,
      updateChannel,
      checkTimestamp,
      setUpdateChannel,
      checkingForUpdate,
      updateAvailable,
      downloadProgress,
      updateError,
      requestedInstallUpdate,
      requestInstallUpdate,
      isAppImage,
      getUpdateCli,
      installDebian,
      installing,
      setLocalProviderId,
      availableVersions,
    }),
    [
      autoUpdateManager,
      checkedThisRun,
      updateChannel,
      checkTimestamp,
      checkingForUpdate,
      updateAvailable,
      downloadProgress,
      updateError,
      requestedInstallUpdate,
      isAppImage,
      installing,
      availableVersions,
      checkForUpdate,
      getUpdateCli,
      installDebian,
      requestInstallUpdate,
      setUpdateChannel,
    ]
  );

  return (
    <AutoUpdateContext.Provider value={contextValue}>
      {children}
      <GithubCredentialsDialog
        open={showCredentialsDialog}
        onSubmit={handleCredentialsSubmit}
        onCancel={handleCredentialsCancel}
      />
    </AutoUpdateContext.Provider>
  );
};

/** Hook to access the auto-update context. Throws if used outside provider. */
export const useAutoUpdateContext = (): IAutoUpdateContext => {
  const ctx = useContext(AutoUpdateContext);
  if (!ctx) throw new Error("useAutoUpdateContext must be used inside AutoUpdateProvider");
  return ctx;
};
