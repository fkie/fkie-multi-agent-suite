import ErrorOutlinedIcon from "@mui/icons-material/ErrorOutlined";
import {
  Autocomplete,
  Box,
  Button,
  FormControlLabel,
  IconButton,
  Link,
  Stack,
  Switch,
  TextField,
  Tooltip,
  Typography,
  useTheme,
} from "@mui/material";
import CircularProgress from "@mui/material/CircularProgress";
import LinearProgress from "@mui/material/LinearProgress";
import PropTypes from "prop-types";
import { useMemo, useState } from "react";
import semver from "semver";

import { useAutoUpdateContext } from "@/renderer/context/AutoUpdateContext";
import licenses from "@/renderer/deps-licenses.json";
import { useUpdateRunAs } from "@/renderer/hooks/useUpdateRunAs";
import packageJson from "../../../../package.json";
import CopyButton from "../UI/CopyButton";

type LicenseEntry = {
  name: string;
  licenseType?: string;
  installedVersion?: string;
  author?: string;
  link?: string;
};

function LinearProgressWithLabel({ value, ...props }): React.JSX.Element {
  return (
    <Box sx={{ display: "flex", alignItems: "center" }}>
      <Box sx={{ width: "100%", mr: 1 }}>
        <LinearProgress variant="determinate" {...props} />
      </Box>
      <Box sx={{ minWidth: 35 }}>
        <Typography variant="body2" sx={{ color: "text.secondary" }}>
          {`${Math.round(value)}%`}
        </Typography>
      </Box>
    </Box>
  );
}
LinearProgressWithLabel.propTypes = {
  value: PropTypes.number.isRequired,
};

const CHANNELS = ["prerelease", "release"];

export default function About(): React.JSX.Element {
  const auCtx = useAutoUpdateContext();
  const theme = useTheme();
  const [openErrorTooltip, setOpenErrorTooltip] = useState(!!auCtx.updateError);
  const {
    updateWithGui,
    setUpdateWithGui,
    updateAsOther,
    setUpdateAsOther,
    updateUser,
    setUpdateUser,
    trimmedUser,
    userValid,
    runAsUser,
  } = useUpdateRunAs();
  const updateCli = auCtx.getUpdateCli(updateWithGui, true, runAsUser);

  const channelOptions = useMemo(
    () => [...CHANNELS, ...(auCtx.availableVersions || []).map((v) => v.version).filter((v) => !CHANNELS.includes(v))],
    [auCtx.availableVersions]
  );
  // true if the offered version is older than the installed one
  const isDowngrade = useMemo(() => {
    const v = auCtx.updateAvailable?.version;
    return !!v && !!semver.valid(v) && semver.lt(v, packageJson.version);
  }, [auCtx.updateAvailable?.version]);

  function changelog(data: string[]) {
    return (
      <Box>
        {data.map((entry) => {
          const [header, ...lines] = entry.split("\r\n").filter(Boolean);

          const match = header.match(/\*\*Changes in version (.+) \((.+)\) (.+):\*\*/);

          const version = match?.[1] ?? "unknown";
          const date = match?.[2] ?? "unknown";
          const type = match?.[3] ?? "unknown";

          return (
            <Box key={`${version}-${date}`} sx={{ mb: 3 }}>
              <Typography variant="h6" sx={{ fontWeight: "bold" }}>
                Version {version}
              </Typography>

              <Typography variant="caption" sx={{ color: "text.secondary" }}>
                {date} • {type}
              </Typography>

              <Box sx={{ mt: 1, pl: 2 }}>
                {lines.map((line) => (
                  <Typography key={line} variant="body2">
                    • {line}
                  </Typography>
                ))}
              </Box>
            </Box>
          );
        })}
      </Box>
    );
  }

  /** true if a license-report field contains usable data */
  function hasValue(value?: string): boolean {
    const v = (value || "").trim();
    return !!v && v.toLowerCase() !== "n/a";
  }

  /** Convert repository fields like "git+https://github.com/u/r.git" into a browsable https URL */
  function toRepoUrl(entry: LicenseEntry): string {
    if (!hasValue(entry.link)) return "";
    const url = (entry.link as string)
      .trim()
      .replace(/^git\+/, "")
      .replace(/\.git$/, "")
      .replace(/^git:\/\//, "https://")
      .replace(/^ssh:\/\/git@/, "https://")
      .replace(/^git@([^:]+):/, "https://$1/");
    if (/^https?:\/\//.test(url)) return url;
    const shorthand = url.match(/^(?:github:)?([\w.-]+\/[\w.-]+)$/);
    return shorthand ? `https://github.com/${shorthand[1]}` : "";
  }

  /** npm page of the exact installed version (falls back to the package page) */
  function toNpmUrl(entry: LicenseEntry): string {
    const base = `https://www.npmjs.com/package/${entry.name}`;
    return hasValue(entry.installedVersion) ? `${base}/v/${entry.installedVersion}` : base;
  }

  /** Split author string "Name <mail@host> (https://url)" into name and contact parts */
  function splitAuthor(author?: string): { name: string; contact: string } {
    if (!hasValue(author)) return { name: "", contact: "" };
    const value = (author as string).trim();
    const match = value.match(/^([^<(]*)(.*)$/);
    return { name: (match?.[1] || value).trim(), contact: (match?.[2] || "").trim() };
  }

  // sort dependencies alphabetically by name (case-insensitive, natural number order)
  const sortedLicenses = useMemo(() => {
    const collator = new Intl.Collator(undefined, { sensitivity: "base", numeric: true });
    return [...(licenses as LicenseEntry[])].sort(
      (a, b) => collator.compare(a.name, b.name) || collator.compare(a.installedVersion || "", b.installedVersion || "")
    );
  }, []);

  return (
    <Stack sx={{ height: "100%", padding: "0.3em", overflow: "auto" }}>
      {/** Version */}
      <Stack direction="column" sx={{ justifyItems: "center" }}>
        <Stack spacing={1} direction="row" sx={{ justifyItems: "center", alignItems: "center" }}>
          <Typography variant="body1" sx={{ fontWeight: "bold" }}>
            Version:
          </Typography>
          <Typography variant="body1">{packageJson.version}</Typography>
          {auCtx.autoUpdateManager && !auCtx.checkingForUpdate && (
            <Button color="primary" variant="outlined" onClick={() => auCtx.checkForUpdate()}>
              check for updates
            </Button>
          )}
          {auCtx.updateError.length > 0 && (
            <IconButton
              edge="start"
              aria-label="error message"
              onClick={() => {
                setOpenErrorTooltip(!openErrorTooltip);
              }}
            >
              <ErrorOutlinedIcon
                sx={{
                  fontSize: "inherit",
                  color: "red",
                }}
              />
            </IconButton>
          )}
          {auCtx.checkTimestamp > 0 && (
            <Typography variant="body1" sx={{ color: "grey", fontSize: "0.8em" }}>
              last check: {new Date(auCtx.checkTimestamp * 1000).toLocaleString()}
            </Typography>
          )}
        </Stack>
        <Stack direction="column" sx={{ ml: "1em" }}>
          {auCtx.checkedThisRun && !auCtx.checkingForUpdate && !auCtx.updateAvailable && !auCtx.updateError && (
            <Typography variant="body1" sx={{ color: theme.palette.success.main }}>
              Your version is up to date!
            </Typography>
          )}
        </Stack>
        {auCtx.autoUpdateManager && (
          <Stack spacing={0.2} direction="row" sx={{ ml: "1em", alignItems: "center" }}>
            <Autocomplete
              handleHomeEndKeys={false}
              disablePortal
              disableClearable
              freeSolo
              id="auto-complete-au-channel"
              size="small"
              options={channelOptions}
              groupBy={(option) => (CHANNELS.includes(option) ? "Channel" : "Version")}
              renderOption={(props, option) => {
                const info = auCtx.availableVersions?.find((v) => v.version === option);
                return (
                  <Box {...props} key={option} component="li" sx={{ display: "flex", gap: "0.5em" }}>
                    <Typography variant="body2">{option}</Typography>
                    {info?.prerelease && (
                      <Typography variant="body2" sx={{ fontStyle: "italic", opacity: 0.6 }}>
                        {" "}
                        - prerelease
                      </Typography>
                    )}
                  </Box>
                );
              }}
              sx={{ margin: 0, width: "16em" }}
              renderInput={(params) => <TextField {...params} label="Update channel / version" />}
              value={auCtx.updateChannel}
              onChange={(_event: unknown, newValue: string | null) => {
                if (!newValue) return;
                // accept known channels, listed versions or a manually typed semver value
                const isVersion = newValue.split(".").length === 3;
                if (channelOptions.includes(newValue) || isVersion) {
                  auCtx.setUpdateChannel(newValue);
                }
              }}
            />

            {auCtx.checkingForUpdate && (
              <Box sx={{ display: "flex" }}>
                <CircularProgress size="1em" />
              </Box>
            )}
            {auCtx.downloadProgress && (
              <Stack spacing={0.2} direction="row">
                <Typography variant="body1">downloading {auCtx?.updateAvailable?.version}</Typography>
                {auCtx.downloadProgress.percent < 100 && (
                  <Box sx={{ width: "100%" }}>
                    <LinearProgressWithLabel value={auCtx.downloadProgress.percent} />
                  </Box>
                )}
              </Stack>
            )}
          </Stack>
        )}

        {auCtx?.updateAvailable?.version && (
          <Stack direction="column" sx={{ alignItems: "left" }}>
            <Typography
              variant="body1"
              sx={{ color: isDowngrade ? theme.palette.warning.main : theme.palette.success.main }}
            >
              {isDowngrade
                ? `Older version ${auCtx.updateAvailable?.version} available (downgrade)`
                : `Version ${auCtx.updateAvailable?.version} available`}
            </Typography>
            {auCtx.autoUpdateManager ? (
              <Stack direction="row" sx={{ alignItems: "center" }}>
                {auCtx.isAppImage ? (
                  <Button sx={{ color: "primary" }} onClick={() => auCtx.requestInstallUpdate()} variant="text">
                    Restart required
                  </Button>
                ) : auCtx?.installing ? (
                  <CircularProgress style={{ marginLeft: "0.5em" }} size="1em" />
                ) : (
                  <Button
                    color="warning"
                    variant="outlined"
                    size="small"
                    onClick={() => auCtx.installDebian(true, true, runAsUser)}
                  >
                    {isDowngrade
                      ? `Downgrade to ${auCtx.updateAvailable?.version}`
                      : `Install ${auCtx.updateAvailable?.version}`}
                  </Button>
                )}
              </Stack>
            ) : (
              <Typography variant="body1" sx={{ color: "orange" }}>
                {auCtx.autoUpdateManager ? "" : "Update from browser is not available! "}
                Please use the command line instructions below to update.
              </Typography>
            )}
          </Stack>
        )}
        {auCtx.autoUpdateManager && auCtx.isAppImage && auCtx.updateChannel === "prerelease" && (
          <Typography variant="body1" sx={{ ml: "1em", color: "orange" }}>
            You must switch to the &lsquo;prerelease&rsquo; branch for Daemon and Discovery
          </Typography>
        )}
        {openErrorTooltip && auCtx.isAppImage && (
          <Stack direction="row" sx={{ ml: "1em", alignItems: "center" }}>
            <CopyButton value={auCtx.updateError} />
            <Typography variant="body1" sx={{ color: "red" }}>
              {auCtx.updateError}
            </Typography>
          </Stack>
        )}
        {openErrorTooltip && !auCtx.isAppImage && (
          <Stack direction="column" sx={{ ml: "1em", justifyItems: "left" }}>
            <Typography variant="body1" sx={{ color: "red" }}>
              {auCtx.updateError}
            </Typography>
            <Stack direction="column" sx={{ ml: "1em", mb: "0.5em", mt: "0.5em" }}>
              <Typography variant="body1" sx={{ color: theme.palette.success.main }}>
                You can try to change the default terminal using the following command and run the update again:
              </Typography>
              <Stack direction="row" sx={{ ml: "1em", alignItems: "center" }}>
                <Typography variant="body1" sx={{ color: "grey" }}>
                  sudo update-alternatives --config x-terminal-emulator
                </Typography>
                <CopyButton value={"sudo update-alternatives --config x-terminal-emulator"} />
              </Stack>
              <Typography variant="body1" sx={{ color: theme.palette.success.main }}>
                Or try to start the local TTYD.
              </Typography>
            </Stack>
          </Stack>
        )}
        {!auCtx.isAppImage && (
          <Stack direction="column" sx={{ ml: "1em", justifyItems: "left" }}>
            <Typography variant="body1">Manual update in the terminal of your choice:</Typography>
            <Stack direction="row" spacing={2} sx={{ ml: "1em", alignItems: "center" }}>
              <FormControlLabel
                control={
                  <Switch size="small" checked={updateWithGui} onChange={(e) => setUpdateWithGui(e.target.checked)} />
                }
                label={<Typography variant="body2">with mas gui</Typography>}
              />
              <Tooltip title="Use 'su' if sudo is not installed or not permitted for your user" disableInteractive>
                <FormControlLabel
                  control={
                    <Switch size="small" checked={updateAsOther} onChange={(e) => setUpdateAsOther(e.target.checked)} />
                  }
                  label={<Typography variant="body2">without sudo (su)</Typography>}
                />
              </Tooltip>
              {updateAsOther && (
                <TextField
                  size="small"
                  label="User"
                  value={updateUser}
                  onChange={(e) => setUpdateUser(e.target.value)}
                  error={!userValid}
                  helperText={!userValid ? "Invalid user name" : "root or a user with sudo rights"}
                  sx={{ width: "14em" }}
                />
              )}
            </Stack>
            {(!updateAsOther || userValid) && (
              <Stack direction="row" sx={{ ml: "1em", alignItems: "center" }}>
                <CopyButton value={updateCli} />
                <Typography variant="body1" sx={{ color: "grey" }}>
                  {updateCli}
                </Typography>
              </Stack>
            )}
            {updateAsOther && userValid && (
              <Typography variant="caption" sx={{ ml: "1em", color: "text.secondary" }}>
                You will be asked for the password of &apos;{trimmedUser}&apos;. Afterwards restart the mas daemon and
                the gui as your normal user.
              </Typography>
            )}
          </Stack>
        )}
        {auCtx?.updateAvailable?.releaseNotes && (
          <Stack spacing={0.2} direction="column" sx={{ ml: "1em", mt: "0.6em", color: "grey" }}>
            {changelog((auCtx?.updateAvailable?.releaseNotes as unknown as string[]) || [])}
          </Stack>
        )}
      </Stack>
      {/** License */}
      <Stack spacing={1} direction="row" sx={{ mt: "0.6em" }}>
        <Typography variant="body1" sx={{ fontWeight: "bold" }}>
          License:
        </Typography>
        <Typography variant="body1">{packageJson.license}</Typography>
      </Stack>
      {/** Contributors */}
      <Stack spacing="0.2em" direction="column" sx={{ mt: "0.6em" }}>
        <Typography variant="body1" sx={{ fontWeight: "bold" }}>
          Contributors:
        </Typography>
        <Stack sx={{ paddingLeft: "1em" }}>
          {packageJson.contributors.map((item) => (
            <Typography key={`contributor-${item}`} variant="body1">
              {item}
            </Typography>
          ))}
        </Stack>
      </Stack>
      {/** additional software */}
      <Stack spacing="0.2em" direction="column" sx={{ mt: "0.6em" }}>
        <Typography variant="body1" sx={{ fontWeight: "bold" }}>
          Required additional software:
        </Typography>
        <Stack sx={{ paddingLeft: "1em" }}>
          <Link href="https://github.com/tsl0922/ttyd" target="_blank" rel="noopener">
            https://github.com/tsl0922/ttyd
          </Link>
          <Link href="https://github.com/fkie/fkie-multi-agent-suite" target="_blank" rel="noopener">
            https://github.com/fkie/fkie-multi-agent-suite
          </Link>
        </Stack>
      </Stack>
      {/** dependencies */}
      <Typography variant="body1" sx={{ mt: "0.6em", fontWeight: "bold" }}>
        List of {sortedLicenses.length} dependencies:
      </Typography>
      <Stack>
        <ul>
          {sortedLicenses.map((item) => {
            const repoUrl = toRepoUrl(item);
            const npmUrl = toNpmUrl(item);
            const { name: authorName, contact: authorContact } = splitAuthor(item.author);

            return (
              <li key={`${item.name}@${item.installedVersion}`}>
                {/* package name -> repository */}
                {repoUrl ? (
                  <Tooltip title={`Repository: ${repoUrl}`} placement="top-start" enterDelay={400} disableInteractive>
                    <Link href={repoUrl} target="_blank" rel="noopener noreferrer">
                      {item.name}
                    </Link>
                  </Tooltip>
                ) : (
                  <Tooltip title="No repository defined for this package" placement="top-start" disableInteractive>
                    <Typography component="span" variant="body1">
                      {item.name}
                    </Typography>
                  </Tooltip>
                )}

                {/* version -> npm */}
                <Typography component="span" variant="body1" sx={{ ml: 0.5, mr: 0.5 }}>
                  @
                </Typography>
                <Tooltip title={`npm package: ${npmUrl}`} placement="top-start" enterDelay={400} disableInteractive>
                  <Link href={npmUrl} target="_blank" rel="noopener noreferrer">
                    {item.installedVersion}
                  </Link>
                </Tooltip>
                <Typography component="span" variant="body1">
                  : {item.licenseType}
                </Typography>

                {/* author, visually subdued */}
                {authorName && (
                  <Typography
                    component="span"
                    variant="caption"
                    sx={{ color: "text.secondary", ml: 1, fontStyle: "italic" }}
                  >
                    {authorName}
                    {authorContact && (
                      <Typography component="span" variant="caption" sx={{ color: "text.disabled", ml: 0.5 }}>
                        {authorContact}
                      </Typography>
                    )}
                  </Typography>
                )}
              </li>
            );
          })}
        </ul>
      </Stack>
    </Stack>
  );
}
