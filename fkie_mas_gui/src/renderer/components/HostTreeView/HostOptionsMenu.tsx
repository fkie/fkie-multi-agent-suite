import HelpOutlineOutlinedIcon from "@mui/icons-material/HelpOutlineOutlined";
import PlayCircleOutlinedIcon from "@mui/icons-material/PlayCircleOutlined";
import PublicIcon from "@mui/icons-material/Public";
import SyncIcon from "@mui/icons-material/Sync";
import TerminalIcon from "@mui/icons-material/Terminal";
import UpdateIcon from "@mui/icons-material/Update";
import { Divider, ListItemIcon, ListItemText, ListSubheader, Menu, MenuItem, Typography } from "@mui/material";
import { orange } from "@mui/material/colors";
import React from "react";
import { useSetting } from "@/lib/app-settings/renderer";
import { LAYOUT_TAB_SETS, LAYOUT_TABS } from "@/renderer/components/layout";
import { emitOpenComponent } from "@/renderer/components/layout/events";
import { useLoggingActions } from "@/renderer/context/LoggingContext";
import { useNavigationContext } from "@/renderer/hooks/useNavigationContext";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { isRunNodeCapable } from "@/renderer/pages/NodeManager/panels/RunNodePanel";
import Provider from "@/renderer/providers/Provider";
import { CmdTypes } from "@/types";
import { contentToId, TContentId } from "../layout/LayoutTabConfig";

type THostMenuAction = "open-terminal" | "run-node" | "ntpdate" | "set-host-time" | "set-local-time" | "time-help";

type THostMenuEntry = {
  action: THostMenuAction;
  label: string;
  icon: React.ReactNode;
  /** Right aligned hint, e.g. a shortcut */
  hint?: string;
  disabled?: boolean;
};

type THostMenuGroup = {
  title: string;
  entries: THostMenuEntry[];
};

interface HostOptionsMenuProps {
  provider: Provider;
  anchorEl: HTMLElement | null;
  onClose: () => void;
  onOpenNtpdateDialog: () => void;
  onOpenTimeHelp: () => void;
}

function formatTime(milliseconds: number): string {
  return `${(milliseconds / 1000.0).toFixed(3)}s`;
}

export default function HostOptionsMenu(props: HostOptionsMenuProps): React.JSX.Element {
  const { provider, anchorEl, onClose, onOpenNtpdateDialog, onOpenTimeHelp } = props;
  const navCtx = useNavigationContext();
  const rosCtx = useRosContext();
  const logCtx = useLoggingActions();
  const [timeDiffThreshold] = useSetting<number>("timeDiffThreshold");
  const [dedicatedTabsFor] = useSetting<string>("dedicatedTabsFor");

  const isAvailable = provider.isAvailable();
  const hasLocalProvider = rosCtx.getLocalProvider().length > 0;
  // syncing the local machine with itself makes no sense
  const canSyncTime = isAvailable && hasLocalProvider && !provider.isLocalHost;
  const isOutOfSync = Math.abs(provider.timeDiff) > timeDiffThreshold;

  const groups: THostMenuGroup[] = [
    {
      title: "Host",
      entries: [
        {
          action: "open-terminal",
          label: "Open terminal",
          icon: <TerminalIcon fontSize="small" />,
          hint: "Shift: external",
          disabled: !isAvailable,
        },
        {
          action: "run-node",
          label: "Run ROS 2 node...",
          icon: <PlayCircleOutlinedIcon fontSize="small" />,
          hint: "Ctrl+Shift+R",
          disabled: !isRunNodeCapable(provider),
        },
      ],
    },
    {
      title: "Time",
      entries: [
        {
          action: "ntpdate",
          label: "Set time with ntpdate",
          icon: <PublicIcon fontSize="small" />,
          disabled: !isAvailable,
        },
        {
          action: "set-host-time",
          label: "Set host time to local time",
          icon: <UpdateIcon fontSize="small" />,
          disabled: !canSyncTime,
        },
        {
          action: "set-local-time",
          label: "Set local time to host time",
          icon: <SyncIcon fontSize="small" />,
          disabled: !canSyncTime,
        },
        { action: "time-help", label: "Help", icon: <HelpOutlineOutlinedIcon fontSize="small" /> },
      ],
    },
  ];

  /** Opens a terminal which sets the date of one machine using the time of the other one. */
  function syncTime(target: "host" | "local"): void {
    const localProvider = rosCtx.getLocalProvider()[0];
    if (!localProvider) {
      logCtx.error("localhost provider not found", "", "localhost provider not found");
      return;
    }
    const isHostTarget = target === "host";
    void navCtx.openTerminal({
      type: CmdTypes.SET_TIME,
      providerId: isHostTarget ? provider.id : localProvider.id,
      node: `set-date-${isHostTarget ? "remote" : "localhost"}-${Date.now()}`,
      // the terminal reads the time from the provider given as cmd
      cmd: isHostTarget ? localProvider.id : provider.id,
    });
  }

  function openRunNodePanel(): void {
    const contentId: TContentId =
      dedicatedTabsFor === "HOSTS" ? { providerId: provider.id } : { domainId: provider.connection.domainId };
    const id = `run-node-${contentToId(contentId) ?? "global"}`;
    emitOpenComponent({
      id,
      title: "Run node",
      closable: true,
      component: LAYOUT_TABS.RUN_NODE,
      toNodeId: LAYOUT_TAB_SETS.BORDER_RIGHT,
      config: {
        // same default as the terminals opened from the host tree
        insideDomainLayout: true,
        contentId,
        runNodeConfig: { id, providerId: provider.id },
      },
    });
  }

  function handleAction(action: THostMenuAction, event: React.MouseEvent): void {
    onClose();
    switch (action) {
      case "open-terminal":
        void navCtx.openTerminal({
          type: CmdTypes.TERMINAL,
          providerId: provider.id,
          node: "",
          screen: "",
          externalKeyModifier: event.shiftKey,
          forceOpenTerminal: false,
          insideDomainLayout: true,
          noPopout: true,
          anonymous: true,
        });
        break;
      case "run-node":
        openRunNodePanel();
        break;
      case "ntpdate":
        onOpenNtpdateDialog();
        break;
      case "set-host-time":
        syncTime("host");
        break;
      case "set-local-time":
        syncTime("local");
        break;
      case "time-help":
        onOpenTimeHelp();
        break;
      default: {
        // compile-time exhaustiveness check
        const unknownAction: never = action;
        console.warn(`[HostOptionsMenu] unknown action: ${String(unknownAction)}`);
      }
    }
  }

  return (
    <Menu
      id="host-item-options-menu"
      open={Boolean(anchorEl)}
      anchorEl={anchorEl}
      onClose={onClose}
      anchorOrigin={{ vertical: "bottom", horizontal: "left" }}
      transformOrigin={{ vertical: "top", horizontal: "left" }}
      sx={{ "& .MuiPaper-root": { minWidth: 280 } }}
      // the menu is rendered in a portal, but React events still bubble to the tree item
      onClick={(event) => event.stopPropagation()}
      onDoubleClick={(event) => event.stopPropagation()}
      onKeyDown={(event) => event.stopPropagation()}
    >
      {isOutOfSync && (
        <ListSubheader disableSticky sx={{ color: orange[700], lineHeight: "2em", background: "transparent" }}>
          {`Time not in sync for approx. ${formatTime(provider.timeDiff)}`}
        </ListSubheader>
      )}
      {groups.flatMap((group, groupIndex) => [
        groupIndex > 0 || isOutOfSync ? <Divider key={`divider-${group.title}`} /> : null,
        <ListSubheader
          key={`title-${group.title}`}
          disableSticky
          sx={{ lineHeight: "2em", background: "transparent", textTransform: "uppercase", fontSize: "0.7rem" }}
        >
          {group.title}
        </ListSubheader>,
        ...group.entries.map((entry) => (
          <MenuItem
            key={entry.action}
            dense
            disabled={entry.disabled}
            onClick={(event) => handleAction(entry.action, event)}
          >
            <ListItemIcon>{entry.icon}</ListItemIcon>
            <ListItemText>{entry.label}</ListItemText>
            {entry.hint && (
              <Typography variant="body2" sx={{ ml: 3, color: "text.secondary" }}>
                {entry.hint}
              </Typography>
            )}
          </MenuItem>
        )),
      ])}
    </Menu>
  );
}
