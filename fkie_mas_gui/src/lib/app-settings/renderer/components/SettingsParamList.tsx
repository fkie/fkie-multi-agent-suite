import ArrowForwardIosSharpIcon from "@mui/icons-material/ArrowForwardIosSharp";
import { Box, Stack, Typography } from "@mui/material";
import MuiAccordion, { AccordionProps } from "@mui/material/Accordion";
import MuiAccordionDetails from "@mui/material/AccordionDetails";
import MuiAccordionSummary, { AccordionSummaryProps } from "@mui/material/AccordionSummary";
import { styled } from "@mui/material/styles";
import React, { useMemo, useState } from "react";
import type { ISettingsParam } from "../context/settingsTypes";
import { useSettingsContext } from "../hooks/useSettingsContext";
import { getChromeColor } from "./chrome";
import SearchBar from "./SearchBar";
import { getFieldKind, type SettingsEntry, SettingsField } from "./SettingsFields";
import { findWidget, type SettingsWidget } from "./widgets";

const Accordion = styled((props: AccordionProps) => <MuiAccordion disableGutters elevation={0} square {...props} />)(
  ({ theme }) => ({
    border: `1px solid ${theme.palette.divider}`,
    "&:not(:last-child)": { borderBottom: 0 },
    "&::before": { display: "none" },
  })
);

const AccordionSummary = styled((props: AccordionSummaryProps) => (
  <MuiAccordionSummary expandIcon={<ArrowForwardIosSharpIcon sx={{ fontSize: "0.9rem" }} />} {...props} />
))(({ theme }) => ({
  backgroundColor: getChromeColor(theme, theme.palette.background.default),
  flexDirection: "row-reverse",
  "& .MuiAccordionSummary-expandIconWrapper.Mui-expanded": { transform: "rotate(90deg)" },
  "& .MuiAccordionSummary-content": { marginLeft: theme.spacing(1) },
  "&:hover": { fontWeight: "bolder" },
}));

const AccordionDetails = styled(MuiAccordionDetails)(({ theme }) => ({ padding: theme.spacing(1) }));

const NO_WIDGETS: SettingsWidget[] = [];
const KEY_SEP = "\u0000";

export interface IGroupEntry {
  group: string;
  params: SettingsEntry[];
  forceExpanded: boolean;
}

type WidgetItem = { kind: "widget"; widget: SettingsWidget; entries: SettingsEntry[] };
type GroupItem = WidgetItem | { kind: "param"; entry: SettingsEntry };

/** Matches the (lower-cased) filter against name, label, description, group and keywords */
function matchesFilter(name: string, param: ISettingsParam, filter: string, widgets: SettingsWidget[]): boolean {
  if (filter.length <= 1) return true;
  const haystack = [
    name,
    param.label ?? "",
    param.description ?? "",
    param.group ?? "",
    ...(param.keywords ?? []),
    ...(findWidget(widgets, name, param)?.keywords ?? []),
  ];
  return haystack.some((s) => s.toLocaleLowerCase().includes(filter));
}

/** Params claimed by a widget are collected into one item, all others use the standard renderer */
function buildItems(params: SettingsEntry[], widgets: SettingsWidget[]): GroupItem[] {
  const items: GroupItem[] = [];
  const widgetItems = new Map<string, WidgetItem>();
  for (const entry of params) {
    const widget = findWidget(widgets, entry.name, entry.param);
    if (!widget) {
      if (getFieldKind(entry.param)) items.push({ kind: "param", entry });
      continue;
    }
    let item = widgetItems.get(widget.id);
    if (!item) {
      item = { kind: "widget", widget, entries: [] };
      widgetItems.set(widget.id, item);
      items.push(item); // placed at the first occurrence
    }
    item.entries.push(entry);
  }
  return items;
}

/** Array props are new references on every render -> derive a stable set from a string key */
function useStableSet(list: string[] | undefined): Set<string> {
  const key = (list ?? []).join(KEY_SEP);
  return useMemo(() => new Set(key.length > 0 ? key.split(KEY_SEP) : []), [key]);
}

export interface SettingsParamListProps {
  /** Widgets that claim params (first match wins). Ignored for plugin lists. */
  widgets?: SettingsWidget[];
  /** Show the parameters of this plugin instead of the global ones */
  pluginId?: string;
  includedGroups?: string[];
  excludedGroups?: string[];
  /** Elements rendered in front of the field of a param (key = param name) */
  prepend?: Record<string, React.ReactNode>;
  /** External filter text. If set, the search bar is hidden. */
  filterParams?: string;
  /** Group for params without `group` */
  defaultGroup?: string;
  /** Show a single group as flat list without accordion */
  flatIfSingleGroup?: boolean;
  /** Rendered next to the search bar (e.g. BackupControls) */
  toolbar?: React.ReactNode;
  toolbarLocation?: "left" | "right";
  /** Overrides the displayed group names (key = original group name, value = display label) */
  groupLabels?: Record<string, string>;
}

export function SettingsParamList({
  widgets = NO_WIDGETS,
  pluginId,
  includedGroups,
  excludedGroups,
  prepend,
  filterParams,
  defaultGroup = "Application",
  flatIfSingleGroup = true, // changed: flat by default if only one group exists
  groupLabels,
  toolbar,
  toolbarLocation = "left",
}: SettingsParamListProps): React.JSX.Element {
  const ctx = useSettingsContext();
  const [expanded, setExpanded] = useState<string[]>([]);
  const [ownFilter, setOwnFilter] = useState("");
  const includedSet = useStableSet(includedGroups);
  const excludedSet = useStableSet(excludedGroups);

  const filter = filterParams !== undefined ? filterParams.toLocaleLowerCase() : ownFilter;
  const activeWidgets = widgets;

  // Number of visible groups independent of the filter -> layout stays stable while searching
  const totalGroupCount = useMemo(() => {
    const groups = new Set<string>();
    for (const item of ctx.getParamList(pluginId)) {
      const group = item.param.group ?? defaultGroup;
      if (group === "hidden" || excludedSet.has(group)) continue;
      if (includedSet.size > 0 && !includedSet.has(group)) continue;
      groups.add(group);
    }
    return groups.size;
  }, [ctx.getParamList, pluginId, defaultGroup, includedSet, excludedSet]);

  const showFlat = flatIfSingleGroup && totalGroupCount <= 1;

  const grouped = useMemo<IGroupEntry[]>(() => {
    const dict = new Map<string, SettingsEntry[]>();
    for (const item of ctx.getParamList(pluginId)) {
      if (!matchesFilter(item.name, item.param, filter, activeWidgets)) continue;
      const group = item.param.group ?? defaultGroup;
      if (group === "hidden" || excludedSet.has(group)) continue;
      if (includedSet.size > 0 && !includedSet.has(group)) continue;
      const list = dict.get(group) ?? [];
      list.push(item);
      dict.set(group, list);
    }
    return [...dict].map(([group, params]) => ({ group, params, forceExpanded: filter.length > 1 }));
  }, [ctx.getParamList, pluginId, filter, activeWidgets, defaultGroup, includedSet, excludedSet]);

  const toggleGroup = (panel: string): void =>
    setExpanded((prev) => (prev.includes(panel) ? prev.filter((g) => g !== panel) : [...prev, panel]));

  const renderItem = (item: GroupItem): React.ReactNode => {
    if (item.kind === "widget") {
      const Widget = item.widget.component;
      return (
        <Widget
          key={`widget-${item.widget.id}`}
          entries={item.entries}
          get={ctx.get}
          getDefault={ctx.getDefault}
          set={ctx.set}
          setDebounced={ctx.setDebounced}
          reset={ctx.resetToDefault}
        />
      );
    }

    const { name, param } = item.entry;
    const field = (
      <SettingsField
        key={`param-${name}`}
        param={param}
        value={ctx.get(name, pluginId)}
        defaultValue={ctx.getDefault(name, pluginId)}
        onChange={(value) => ctx.set(name, value, pluginId)}
        onChangeDebounced={(value) => ctx.setDebounced(name, value, undefined, pluginId)}
        history={param.freeSolo ? ctx.getHistory(name, pluginId) : undefined}
        onRemoveHistory={(value) => ctx.remHistory(name, value, pluginId)}
      />
    );
    const prefix = prepend?.[name];
    if (!prefix) return field;
    return (
      <Stack key={`param-${name}`} direction="row" sx={{ alignItems: "flex-start" }}>
        {prefix}
        <Box sx={{ flex: 1, minWidth: 0 }}>{field}</Box>
      </Stack>
    );
  };

  const showToolbarRow = Boolean(toolbar) || filterParams === undefined;

  return (
    <Stack sx={{ height: "100%", width: "99%" }}>
      {showToolbarRow && (
        <Stack direction="row" spacing={0.5} sx={{ alignItems: "center" }}>
          {toolbarLocation === "left" && toolbar}
          {filterParams === undefined && (
            <SearchBar
              onSearch={(value) => setOwnFilter(value.toLocaleLowerCase())}
              placeholder="Filter Parameter"
              defaultValue=""
            />
          )}
          {toolbarLocation === "right" && toolbar}
        </Stack>
      )}

      <Box sx={{ height: "100%", width: "100%", overflow: "auto" }}>
        {showFlat ? (
          <Stack spacing="0.7em" sx={{ margin: 0, marginLeft: 1 }}>
            {buildItems(grouped[0]?.params ?? [], activeWidgets).map(renderItem)}
          </Stack>
        ) : (
          grouped.map(({ group, params, forceExpanded }) => (
            <Accordion
              key={`${group}-accordion`}
              expanded={expanded.includes(group) || forceExpanded}
              onChange={() => toggleGroup(group)}
            >
              <AccordionSummary aria-controls={`${group}-content`} id={`${group}-header`}>
                {/* Display label only, the original group name stays the identifier */}
                <Typography style={{ fontWeight: "inherit" }}>{groupLabels?.[group] ?? group}</Typography>
              </AccordionSummary>
              <AccordionDetails>
                <Stack spacing="0.7em" sx={{ margin: 0 }}>
                  {buildItems(params, activeWidgets).map(renderItem)}
                </Stack>
              </AccordionDetails>
            </Accordion>
          ))
        )}
      </Box>
    </Stack>
  );
}
