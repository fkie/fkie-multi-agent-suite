import ArrowDropDownIcon from "@mui/icons-material/ArrowDropDown";
import ArrowRightIcon from "@mui/icons-material/ArrowRight";
import { alpha, Box, Stack } from "@mui/material";
import { useTheme } from "@mui/material/styles";
import { SimpleTreeView } from "@mui/x-tree-view";
import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { useCustomEventListener } from "react-custom-events";
import { LAYOUT_TABS } from "@/renderer/components/layout";
import { emitOpenComponent } from "@/renderer/components/layout/events";
import { useLoggingActions } from "@/renderer/context/LoggingContext";
import { useNavigationContext } from "@/renderer/hooks/useNavigationContext";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { useSetting } from "@/renderer/hooks/useSetting";
import {
  getFileName,
  LaunchArgument,
  LaunchContent,
  LaunchFile,
  PathItem,
  RosNode,
  RosNodeStatus,
} from "@/renderer/models";
import InfoNoRunningDaemons from "@/renderer/pages/NodeManager/panels/InfoNoRunningDaemons";
import { Provider } from "@/renderer/providers";
import { EventProviderLaunchLoaded } from "@/renderer/providers/events";
import { EVENT_PROVIDER_LAUNCH_LOADED } from "@/renderer/providers/eventTypes";
import { generateUniqueId, idFromDDSLocations, nodeNameWithoutNamespace, removeDDSuid } from "@/renderer/utils";
import { CmdTypes } from "@/types";
import LaunchFileModal from "../LaunchFileModal/LaunchFileModal";
import GroupItem, { GroupIcon, MultiScreenIcon, NodesCount } from "./GroupItem";
import HostItem from "./HostItem";
import LaunchFileList from "./LaunchFileList";
import NodeItem from "./NodeItem";
import { KeyTreeItem, NodeTree, NodeTreeItem } from "./types";

const ID_SEP = "█";
// nodes no daemon claims
const UNASSIGNED_PROVIDER_ID = "unassigned";

function compareTreeItems(a: NodeTreeItem, b: NodeTreeItem): number {
  // place system groups are at the end
  const aSystem = a.treePath.match(/({SYSTEM})|({SPAM})/);
  const bSystem = b.treePath.match(/({SYSTEM})|({SPAM})/);
  if (aSystem && !bSystem) {
    return 1;
  }
  if (!aSystem && bSystem) {
    return -1;
  }
  return a.treePath.localeCompare(b.treePath);
}

function compareTreeProvider(a: NodeTreeItem, b: NodeTreeItem): number {
  if (a.providerName && b.providerName) {
    return a.providerName?.localeCompare(b.providerName);
  }
  if (a.providerName) {
    return -1;
  }
  if (b.providerName) {
    return 1;
  }
  return 0;
}

function keyToNodeName(key: string): { isValidNode: boolean; provider: string; node_name: string } {
  if (!key) return { isValidNode: false, provider: "", node_name: "" };
  const [prefix, node] = key.split("#", 2);
  if (!node) return { isValidNode: false, provider: "", node_name: "" };
  // the namespace begins with /
  // we split to get the provider id
  const splittedPrefix = prefix.split("/");
  const provider = splittedPrefix[0];
  splittedPrefix.shift();
  // the rest of the array is namespace
  // remove groups e.g. {SYSTEM} from namespace
  const namespace: string[] = splittedPrefix.filter((item) => !(item.startsWith("{") && item.endsWith("}")));
  // add empty at the beginning to create "/" while join
  namespace.unshift("");
  // add node name
  namespace.push(node);
  return { isValidNode: node !== "", provider: provider, node_name: removeDDSuid(namespace.join("/")) };
}

// Compare two string lists by value
export const sameList = (a: string[], b: string[]): boolean =>
  a.length === b.length && a.every((value, index) => value === b[index]);

type ExpandedItems = {
  expanded: string[];
  filterIsOn: boolean;
  initialized?: boolean;
};

type HostTreeViewProps = {
  triggerId: string;
  visibleNodes: RosNode[];
  isFiltered: boolean;
  startNodes: (itemIds: string[]) => void; // id of the items in rosCtx.nodeMap
  stopNodes: (itemIds: string[]) => void; // id of the items in rosCtx.nodeMap
  showLoggers: (itemIds: string[]) => void; // id of the items in rosCtx.nodeMap
  setSelectedProviderItems?: (itemIds: string[]) => void; // id of the items in rosCtx.nodeMap
  setSelectedNodeItems?: (itemIds: string[]) => void; // id of the items in rosCtx.nodeMap
};

export default function HostTreeView(props: HostTreeViewProps): React.JSX.Element {
  const {
    triggerId,
    visibleNodes,
    isFiltered = false,
    startNodes = (): void => {},
    stopNodes = (): void => {},
    showLoggers = (): void => {},
    setSelectedProviderItems = (): void => {},
    setSelectedNodeItems = (): void => {},
  } = props;
  // const apiRef = useTreeViewApiRef();
  const navCtx = useNavigationContext();
  const rosCtx = useRosContext();
  const logCtx = useLoggingActions();
  const [spamNodes] = useSetting<string>("spamNodes");
  const [avoidGroupWithOneItem] = useSetting<boolean>("avoidGroupWithOneItem");
  const useDarkMode = useTheme().palette.mode === "dark";
  const [openScreenByDefault] = useSetting<boolean>("openScreenByDefault");
  const [namespaceSystemNodes] = useSetting<string>("namespaceSystemNodes");

  const [expanded, setExpanded] = useState<ExpandedItems>({ expanded: [], filterIsOn: false });
  const [selectedItems, setSelectedItems] = useState<string[]>([]);
  // Launch file for which the parameter dialog (full reload) is open
  const [reloadDialog, setReloadDialog] = useState<{ file: PathItem; args: LaunchArgument[] } | null>(null);

  const { spamNodesRegExp } = useMemo(() => {
    const spamNodesCleared = spamNodes
      .split(",")
      .filter((item) => item.length > 0)
      .map((item) => `(${item})`)
      .join("|");

    return {
      // biome-ignore lint/complexity/noUselessStringRaw: the content of spamNodesCleared is user-defined and may contain regex special characters, so we need to use String.raw to avoid escaping them
      spamNodesRegExp: spamNodesCleared ? new RegExp(String.raw`${spamNodesCleared}`, "g") : undefined,
    };
  }, [spamNodes]);

  const createTreeFromNodes: (
    nodes: RosNode[],
    namespaceSystemNodes?: string,
    spamNodesRegExp?: RegExp
  ) => { providerNodeTree: NodeTreeItem[]; keyNodeList: KeyTreeItem[]; expandedGroups: string[] } = useCallback(
    (nodes, namespaceSystemNodes, spamNodesRegExp) => {
      const expandedGroups: string[] = [];
      const nodeItemMap = new Map();
      const newKeyNodeList: KeyTreeItem[] = [];
      // generate node tree structure based on node list
      // reference: https://stackoverflow.com/questions/57344694/create-a-tree-from-a-list-of-strings-containing-paths-of-files-javascript
      // ...and keep a list of the tree nodes
      const nodeTree: NodeTreeItem[] = [];
      const level: NodeTree = { nodeTree };
      // every daemon reports the whole graph: show a node under the host that claims or launches it, else once
      const isOwned = (n: RosNode): boolean => n.isLocal || n.launchInfo.size > 0;
      const localNodeNames = new Set(nodes.filter(isOwned).map((n) => n.name));
      const unassignedNodeNames = new Set<string>();
      for (const node of nodes) {
        let remoteLocationId = "";
        if (!isOwned(node)) {
          if (node.location === "unknown") {
            if (localNodeNames.has(node.name) || unassignedNodeNames.has(node.name)) continue;
            unassignedNodeNames.add(node.name);
            remoteLocationId = UNASSIGNED_PROVIDER_ID;
          } else {
            // adds a new provider, which has no mas daemon and discovery
            remoteLocationId = idFromDDSLocations(Array.isArray(node.location) ? node.location : [node.location]);
            if (!remoteLocationId) {
              remoteLocationId = node.providerId;
            }
          }
        }
        let nodePath = isOwned(node) && node.providerId ? node.providerId : remoteLocationId;
        const isSpamNode = spamNodesRegExp && node.name.match(spamNodesRegExp);
        if (node.system_node && namespaceSystemNodes && !isSpamNode) {
          // for system nodes, e.g.: /{SYSTEM}/ns
          nodePath += namespaceSystemNodes;
          if (node.namespace !== "/") {
            nodePath += node.namespace;
          }
        } else {
          // for nodes, e.g.: /robot_ns/{CAP_GROUP}/sub_ns or /robot_ns/{CAP1}/{CAP2}/sub_ns
          let groupNamespace = "";
          let groupName = "";
          let nodeRestNamespace = node.namespace !== "/" ? node.namespace : "";
          const capNamespace = node.capabilityGroup.namespace;
          if (capNamespace && (node.namespace === capNamespace || node.namespace.startsWith(`${capNamespace}/`))) {
            groupNamespace = capNamespace;
            // remove the prefix only (not any occurrence)
            nodeRestNamespace = node.namespace.slice(groupNamespace.length);
          }
          if (node.capabilityGroup.name) {
            // create one tree level per capability segment
            groupName = node.capabilityGroup.name
              .split("/")
              .filter((s) => s.length > 0)
              .map((s) => `/{${s}}`)
              .join("");
          }
          if (isSpamNode) {
            groupName = "/{SPAM}";
          }
          nodePath += `${groupNamespace}${groupName}${nodeRestNamespace}`;
        }
        nodePath += `/${node.idGlobal}`;
        if (!nodeItemMap.has(node.idGlobal)) {
          nodeItemMap.set(node.idGlobal, node);
          nodePath.split("/").reduce((r: NodeTree, name, idx, a) => {
            if (!r[name]) {
              r[name] = { nodeTree: [] };
              // Meaning of [name]:
              //    In case of a node: corresponds to the uniqueId
              //    In case of group: corresponds to group name
              if (nodeItemMap.has(name)) {
                // create a node
                const guidStr = node.guid ? `${ID_SEP}${node.guid}` : "";
                const groupName = a.slice(0, -1).join("/");
                const treePath = `${groupName}#${nodeNameWithoutNamespace(node)}${guidStr}`;
                r.nodeTree.push({
                  treePath,
                  children: r[name].nodeTree,
                  node,
                  name: nodeNameWithoutNamespace(node),
                  providerId: undefined,
                  providerName: undefined,
                });
                newKeyNodeList.push({
                  key: treePath,
                  idGlobal: node.idGlobal,
                });
              } else {
                // create a (sub)group
                const treePath = name ? a.slice(0, idx + 1).join("/") : "";
                r.nodeTree.push({
                  treePath,
                  children: r[name].nodeTree,
                  node: null,
                  providerId: idx === 0 ? remoteLocationId || node.providerId : undefined,
                  providerName: idx === 0 ? remoteLocationId || node.providerName : undefined,
                  name: idx === 0 ? node.providerName || "" : a.slice(idx, idx + 1).join("/"), // top level is the provider
                });
                expandedGroups.push(treePath);
                newKeyNodeList.push({
                  key: treePath,
                  idGlobal: undefined,
                });
              }
            }
            return r[name];
          }, level);
        }
      }
      return { providerNodeTree: nodeTree, keyNodeList: newKeyNodeList, expandedGroups: expandedGroups };
    },
    []
  );

  const { providerNodeTree, keyNodeList, expandedGroups } = useMemo(
    () => createTreeFromNodes(visibleNodes, namespaceSystemNodes, spamNodesRegExp),
    [createTreeFromNodes, visibleNodes, namespaceSystemNodes, spamNodesRegExp]
  );

  /**
   * Visual order of all tree items (itemId -> index), built exactly like
   * buildHostTreeViewItem renders them (provider sort, children sort, group merging).
   */
  const visualOrder = useMemo(() => {
    const order = new Map<string, number>();
    let index = 0;

    const isCapabilityGroup = (groupName: string): boolean => groupName.startsWith("{") && groupName.endsWith("}");

    const visit = (treeItem: NodeTreeItem): void => {
      if (!treeItem) return;
      let { children, treePath, node, name } = treeItem;

      // merge namespace levels with only one child, but never merge capability groups
      while (
        avoidGroupWithOneItem &&
        children &&
        children.length === 1 &&
        !isCapabilityGroup(name) &&
        !isCapabilityGroup(children[0].name)
      ) {
        const child = children[0];
        children = child.children;
        treePath = child.treePath;
        node = child.node;
        name = child.name;
      }

      if (!order.has(treePath)) order.set(treePath, index++);

      // node -> no children
      if (node && children && children.length === 0) return;

      for (const child of [...children].sort(compareTreeItems)) {
        visit(child);
      }
    };

    for (const provider of [...providerNodeTree].sort(compareTreeProvider)) {
      if (provider.providerId && !order.has(provider.providerId)) {
        order.set(provider.providerId, index++);
      }
      for (const child of [...provider.children].sort(compareTreeItems)) {
        visit(child);
      }
    }
    return order;
  }, [providerNodeTree, avoidGroupWithOneItem]);

  useEffect(() => {
    setExpanded((prev) => {
      if (isFiltered) {
        // Keep the previous state object if nothing changed -> no re-render loop
        if (prev.filterIsOn && sameList(prev.expanded, expandedGroups)) {
          return prev;
        }
        return { expanded: expandedGroups, filterIsOn: true, initialized: prev.initialized };
      }

      const filterSwitchedOff = prev.filterIsOn && !isFiltered;
      if ((filterSwitchedOff || !prev.initialized) && providerNodeTree.length > 0) {
        return {
          expanded: providerNodeTree.map((item) => item.providerId as string).filter(Boolean),
          filterIsOn: false,
          initialized: true,
        };
      }
      return prev;
    });
  }, [isFiltered, expandedGroups, providerNodeTree]);

  /**
   * List of providerIds that are present in this tree (top-level items).
   * We use this to decide whether an external navCtx.selectedProviders
   * update is relevant for this HostTreeView.

   */
  const providerIdsInTree = useMemo(
    () =>
      providerNodeTree
        .map((item) => item.providerId)
        .filter((id): id is string => typeof id === "string" && id.length > 0),
    [providerNodeTree]
  );

  useCustomEventListener(
    EVENT_PROVIDER_LAUNCH_LOADED,
    (data: EventProviderLaunchLoaded) => {
      if (providerIdsInTree.includes(data.provider.id)) {
        setExpanded((prev) => {
          return {
            expanded: [...prev.expanded, data.provider.id],
            filterIsOn: prev.filterIsOn,
            initialized: prev.initialized,
          };
        });
      }
    },
    [providerIdsInTree, setExpanded]
  );

  /**
   * Callback when items on the tree are expanded/retracted
   */
  function handleToggle(_event: React.SyntheticEvent | null, nodeIds: string[]): void {
    setExpanded((prev) => {
      return {
        expanded: nodeIds,
        filterIsOn: isFiltered,
        initialized: prev.initialized,
      };
    });
  }

  /**
   * Callback when items on the tree are double clicked
   */
  const handleDoubleClick = useCallback(
    (_event: React.MouseEvent, id: string): void => {
      if (!expanded.expanded || !id) {
        return;
      }

      // check if providers exists on expanded items
      if (expanded.expanded.length === 0) {
        setExpanded((prev) => {
          return {
            expanded: [...providerNodeTree.map((item) => item.providerId as string), id],
            filterIsOn: isFiltered,
            initialized: prev.initialized,
          };
        });
        return;
      }

      // check if items are already expanded, and if yes, remove to collapse
      const alreadyExpanded = expanded.expanded.find((item) => item === id);
      if (alreadyExpanded) {
        setExpanded((prev) => {
          return {
            expanded: [...(prev.expanded || []).filter((item) => item !== id)],
            filterIsOn: isFiltered,
            initialized: prev.initialized,
          };
        });
        return;
      }

      // finally, just add item to expanded array
      setExpanded((prev) => {
        return {
          expanded: [...(prev.expanded || []), id],
          filterIsOn: isFiltered,
          initialized: prev.initialized,
        };
      });
    },
    [expanded, providerNodeTree, isFiltered]
  );

  /**
   * Get node ids for selected tree ids, ordered like the tree is rendered.
   */
  const getNodeIdsFromTreeIds = useCallback(
    (itemIds: string[]): string[] => {
      // key -> idGlobal, avoids duplicates on tree key level
      const matched = new Map<string, string>();

      for (const item of itemIds) {
        const [itemName, itemId] = item.split(ID_SEP);
        for (const entry of keyNodeList) {
          if (!entry.idGlobal) continue;
          // running nodes end with an id in their name, nodes loaded from launch file do not
          const [entryName, entryId] = entry.key.split(ID_SEP);
          if (entryName !== itemName) continue;
          if (entryId && itemId && entryId !== itemId) continue;
          matched.set(entry.key, entry.idGlobal);
        }
      }

      const orderedKeys = [...matched.keys()].sort(
        (a, b) => (visualOrder.get(a) ?? Number.MAX_SAFE_INTEGER) - (visualOrder.get(b) ?? Number.MAX_SAFE_INTEGER)
      );

      // filter duplicate entries, keep visual order
      return [...new Set(orderedKeys.map((key) => matched.get(key) as string))];
    },
    [keyNodeList, visualOrder]
  );

  /**
   * Callback when items on the tree are double clicked
   */

  // biome-ignore lint/correctness/useExhaustiveDependencies: the dependencies are correct
  const handleDoubleClickOnNode = useCallback(
    (event: React.MouseEvent, id: string): void => {
      const nodeIds = getNodeIdsFromTreeIds([id]);
      nodeIds.map((nodeId) => {
        const node = rosCtx.nodeMap.get(nodeId);
        if (node) {
          let startStopAction = false;
          if (event.nativeEvent.ctrlKey && !event.nativeEvent.shiftKey && !node.system_node) {
            if (node.pid > 0 || (node.screens || []).length > 0) {
              // stop node
              stopNodes([node.idGlobal]);
              startStopAction = true;
            } else {
              // stop node
              startNodes([node.idGlobal]);
              startStopAction = true;
            }
          }
          // open screen or log
          if (!startStopAction) {
            if (
              Boolean(event.nativeEvent.shiftKey) !== Boolean(openScreenByDefault) &&
              (node.screens || []).length > 0
            ) {
              for (const screen of node.screens || []) {
                navCtx.openTerminal({
                  type: CmdTypes.SCREEN,
                  providerId: node.providerId as string,
                  node: node.name,
                  screen: screen,
                  externalKeyModifier: event.nativeEvent.shiftKey,
                  forceOpenTerminal: event.nativeEvent.ctrlKey,
                  insideDomainLayout: true,
                });
              }
            } else {
              navCtx.openTerminal({
                type: CmdTypes.LOG,
                providerId: node.providerId as string,
                node: node.name,
                externalKeyModifier: event.nativeEvent.shiftKey,
                forceOpenTerminal: event.nativeEvent.ctrlKey,
                insideDomainLayout: true,
              });
            }
          }
        }
        return nodeId;
      });
    },
    [rosCtx.nodeMap, keyNodeList, openScreenByDefault, navCtx.openTerminal, getNodeIdsFromTreeIds]
  );

  /**
   * Callback when items on the tree are middle clicked
   */

  // biome-ignore lint/correctness/useExhaustiveDependencies: keyNodeList should be updated
  const handleMiddleClickOnNode = useCallback(
    (event: React.MouseEvent, id: string): void => {
      const nodeIds = getNodeIdsFromTreeIds([id]);
      nodeIds.map((nodeId) => {
        const node = rosCtx.nodeMap.get(nodeId);
        if (node) {
          navCtx.openTerminal({
            type: CmdTypes.SCREEN,
            providerId: node.providerId as string,
            node: node.name,
            externalKeyModifier: event.nativeEvent.shiftKey,
            forceOpenTerminal: event.nativeEvent.ctrlKey,
            insideDomainLayout: true,
          });
        }
        return nodeId;
      });
    },
    [rosCtx.nodeMap, keyNodeList, navCtx.openTerminal, getNodeIdsFromTreeIds]
  );

  const handleClickOnLoggers = useCallback(
    (_event: React.MouseEvent, id: string): void => {
      if (showLoggers) {
        const nodeIds = getNodeIdsFromTreeIds([id]);
        showLoggers(nodeIds);
      }
    },
    [showLoggers, getNodeIdsFromTreeIds]
  );

  const allChildrenSelected: (groupName: string, selected: Set<string>) => boolean = useCallback(
    (groupName, selected) => {
      for (const node of keyNodeList) {
        if (!node.key.startsWith(groupName)) continue;

        // Ignore the group itself
        if (node.key === groupName) continue;

        if (!selected.has(node.key)) {
          return false; // early exit
        }
      }
      return true;
    },
    [keyNodeList]
  );

  /**
   * Function to get all the IDs belonging to a list of parent IDs
   */
  const getParentAndChildrenIds = useCallback(
    (parentIds: string[], addParents: boolean = false): string[] => {
      const selected = new Set<string>();
      const groups = new Set<string>();

      // 1️⃣ Initial selection
      for (const id of parentIds) {
        // If it's a node → add directly
        if (id.includes("#")) {
          selected.add(id);
          continue;
        }

        // It's a group
        groups.add(id);
        selected.add(id);

        // Add all children of the group
        for (const node of keyNodeList) {
          if (node.key.startsWith(id)) {
            selected.add(node.key);
          }
        }
      }

      // 2️⃣ Ensure group is selected if all its nodes are selected
      for (const id of selected) {
        if (!id.includes("#")) continue;

        const hashIndex = id.indexOf("#");
        const group = id.slice(0, hashIndex);

        if (!selected.has(group) && allChildrenSelected(group, selected)) {
          groups.add(group);
          if (addParents) selected.add(group);
        }
      }

      // 3️⃣ Propagate upwards directly (no while-loop)
      for (const group of Array.from(groups)) {
        let current = group;

        while (true) {
          const lastSlash = current.lastIndexOf("/");
          if (lastSlash === -1) break;

          const parentGroup = current.slice(0, lastSlash);

          if (
            parentGroup.indexOf("/") > -1 &&
            !selected.has(parentGroup) &&
            allChildrenSelected(parentGroup, selected)
          ) {
            groups.add(parentGroup);
            selected.add(parentGroup);
            current = parentGroup; // continue upwards
          } else {
            break;
          }
        }
      }

      return Array.from(selected);
    },
    [keyNodeList, allChildrenSelected]
  );

  /**
   * Get providers for selected ids
   */
  const getProvidersFromIds = useCallback((itemIds: string[]): string[] => {
    const provList: string[] = [];
    for (const item of itemIds) {
      if (!item.includes("#") && !item.includes("/")) {
        provList.push(item);
      }
    }
    return provList;
  }, []);

  const notifyNavCtxSelection = useCallback(
    (newSelectedItems: string[]) => {
      const providerIds = getProvidersFromIds(newSelectedItems);
      const nodeIds = getNodeIdsFromTreeIds(newSelectedItems);
      navCtx.setSelected(triggerId, [...providerIds, ...nodeIds], false);
    },
    [triggerId, getProvidersFromIds, getNodeIdsFromTreeIds, navCtx.setSelected]
  );

  /**
   * Callback when items on the tree are selected by the user
   */
  const handleSelect = useCallback(
    (event: React.SyntheticEvent | null, itemIds: string[], notifyNavCtx: boolean = true): void => {
      let newSelectedItems: string[] = [];
      setSelectedItems((prevSelected) => {
        // start with the clicked items, preserving the previous order
        let selectedIds = prevSelected.filter((prevId) => itemIds.includes(prevId));
        selectedIds = [...new Set([...selectedIds, ...itemIds])];
        // in the case of multiple selection (CTRL or SHIFT modifiers):
        if (selectedIds.length > 1) {
          // if a group was previously selected but not anymore, deselect all its children
          for (const prevId of prevSelected) {
            const prevParsedId = prevId.split("#");
            if (prevParsedId.length === 1 && !selectedIds.includes(prevId)) {
              selectedIds = selectedIds.filter((e) => !e.startsWith(prevId));
            }
          }
          // remove group selection if a node in it was deselected
          for (const prevId of prevSelected) {
            if (!selectedIds.some((id) => id === prevId)) {
              for (const id of selectedIds) {
                if (prevId.startsWith(id)) {
                  selectedIds = selectedIds.filter((e) => e !== id);
                }
              }
            }
          }
        }
        // add child items for selected groups
        newSelectedItems = getParentAndChildrenIds(selectedIds);
        return newSelectedItems;
      });

      // Defer context notification to next microtask so the tree's
      // internal focus tracking completes before parent re-renders
      if (notifyNavCtx) {
        queueMicrotask(() => {
          notifyNavCtxSelection(newSelectedItems);
        });
      }

      // Only fire this event for user selections
      if (event) {
        emitOpenComponent({
          id: LAYOUT_TABS.DETAILS,
          title: "Details",
          component: LAYOUT_TABS.DETAILS,
          closable: false,
          toNodeId: "details-set",
        });
      }
    },
    [getParentAndChildrenIds, notifyNavCtxSelection]
  );

  // Mirror of the current selection to avoid side effects inside state updaters
  const selectedItemsRef = useRef<string[]>([]);
  useEffect(() => {
    selectedItemsRef.current = selectedItems;
  }, [selectedItems]);

  const updateSelectedNodeIds = useCallback((): void => {
    const remapped = selectedItemsRef.current.map((selItem) => {
      const selSplit = keyToNodeName(selItem);
      if (!selSplit.isValidNode) return selItem;
      const newKey = keyNodeList.find((keyItem) => {
        const keySplit = keyToNodeName(keyItem.key);
        if (!keySplit.isValidNode || selSplit.provider !== keySplit.provider) return false;
        return keySplit.node_name.split(ID_SEP)[0] === selSplit.node_name.split(ID_SEP)[0];
      });
      return newKey ? newKey.key : selItem;
    });
    const newSelection = getParentAndChildrenIds(remapped);

    // Only update if the selection really changed
    if (sameList(newSelection, selectedItemsRef.current)) return;
    setSelectedItems(newSelection);
    if (navCtx.selection.triggerId === triggerId) {
      notifyNavCtxSelection(newSelection);
    }
  }, [keyNodeList, getParentAndChildrenIds, notifyNavCtxSelection, triggerId, navCtx.selection.triggerId]);

  const updateSelectItems = useCallback(
    (selectedItems: string[]): void => {
      // Filter nodes that actually exist in this tree
      const providerIds = getProvidersFromIds(selectedItems);
      const nodeIds = getNodeIdsFromTreeIds(selectedItems);
      setSelectedProviderItems(providerIds);
      setSelectedNodeItems(nodeIds);
    },
    [getProvidersFromIds, getNodeIdsFromTreeIds, setSelectedNodeItems, setSelectedProviderItems]
  );

  /** Inform host panel with actions about new selection */
  useEffect(() => {
    updateSelectItems(selectedItems);
  }, [selectedItems, updateSelectItems]);

  /**
   * synchronize selected items and available nodes (important in ROS2)
   * since the running node has an DDS id at the end of the node name separated by '-'
   */
  // biome-ignore lint/correctness/useExhaustiveDependencies: update only if keyNodeList was changed
  useEffect(() => {
    updateSelectedNodeIds();
  }, [
    // update only if keyNodeList was changed
    keyNodeList,
  ]);

  /**
   * Synchronize the tree selection when navCtx.selected is changed from outside.
   * Rules:
   * - select items
   * - deselect own selection if no items are found in own tree.
   */
  useEffect(() => {
    const selectedProviders = navCtx.selection.selectedProviders;

    // Filter providers that actually exist in this tree
    const matchingProviders = selectedProviders.filter((id) => providerIdsInTree.includes(id));

    if (matchingProviders.length > 0) {
      handleSelect(null, matchingProviders, false);
      return;
    }

    // Filter nodes that actually exist in this tree
    // const selectedNodes: string[] = [];
    // for (const sel of navCtx.selection.selectedNodes) {
    //   selectedNodes.push(...keyNodeList.filter((keyNode) => keyNode.idGlobal === sel).map((kn) => kn.key));
    // }
    // if (selectedNodes.length > 0) {
    //   console.log(`SET SEL ${selectedNodes.length}`);
    //   setSelectedItems(selectedNodes);
    //   return;
    // }

    // setSelectedItems([]);
  }, [navCtx.selection, providerIdsInTree, handleSelect]);

  /**
   * Callback when the event of removing a launch file is triggered
   */
  const onRemoveLaunch = useCallback(
    async (providerId: string, path: string, masteruri: string): Promise<void> => {
      const provider: Provider | undefined = rosCtx.getProviderById(providerId, true);
      if (!provider?.launchUnloadFile) return;

      const request = new LaunchFile(path, masteruri, provider.host());
      const resultLaunchUnloadFile = await provider.launchUnloadFile(request);

      if (resultLaunchUnloadFile) {
        // trigger node's update (will force a reload using useEffect hook)
        // rosCtx.updateNodeList(provider.id);
        // rosCtx.updateLaunchList(provider.id);

        // parse remove result output
        if (resultLaunchUnloadFile.status.code === "OK") {
          logCtx.success(
            `Launch file [${getFileName(path)}] removed`,
            `Path: ${path}`,
            `${getFileName(path)} unloaded`
          );
        } else if (resultLaunchUnloadFile.status.code === "FILE_NOT_FOUND") {
          logCtx.error("Could not remove launch file", `File not found: ${path}`, "file not found");
        } else {
          logCtx.error(
            "Could not remove launch file",
            `Error: ${resultLaunchUnloadFile.status.msg}`,
            "could not remove launch file"
          );
        }
        // provider.updateLaunchContent();
      } else {
        logCtx.error(
          "Invalid reply from [launchUnloadFile]",
          "This is probably a bug, please report it as issue.",
          "invalid reply"
        );
      }
    },
    [logCtx, rosCtx]
  );

  /**
   * Callback when the event of reloading a launch file is triggered
   */
  const onReloadLaunch = useCallback(
    async (providerId: string, path: string, _masteruri: string, fullReload: boolean): Promise<void> => {
      if (!fullReload) {
        await rosCtx.reloadLaunchFile(providerId, path);
        return;
      }
      // full reload: open the parameter dialog, prefilled with the currently used values
      const provider = rosCtx.getProviderById(providerId, true);
      const currentArgs = provider?.launchFiles?.find((lf) => lf.path === path)?.args ?? [];
      // new object on every call, so the modal re-requests the arguments
      setReloadDialog({ file: { path, providerId } as PathItem, args: currentArgs });
    },
    [rosCtx.reloadLaunchFile, rosCtx.getProviderById]
  );

  /**
   * Select all nodes on the tree, that belongs to a given launch file and provider
   */
  const selectNodesFromLaunch = useCallback(
    (providerId: string, launch: LaunchContent): void => {
      let treeNodes: string[] = [];
      // launch file contains the names of the nodes
      // find ros nodes with this name
      const providerNodes = rosCtx.mapProviderRosNodes.get(providerId);
      if (providerNodes) {
        for (const treeNode of providerNodes.values()) {
          const nodes = launch.nodes?.filter((lNode) => {
            return lNode.node_name === treeNode.name;
          });
          if ((nodes || []).length > 0) {
            treeNodes = [...treeNodes, treeNode.idGlobal];
          }
        }
      }
      // get the tree ids for the nodes ids
      const newSelItems = keyNodeList
        .filter((kNode) => {
          return kNode.idGlobal && treeNodes.includes(kNode.idGlobal);
        })
        .map((kNode) => kNode.key);
      const newSelectedItems = getParentAndChildrenIds(newSelItems, true);
      setSelectedItems(newSelectedItems);
      notifyNavCtxSelection(newSelectedItems);
    },
    [keyNodeList, rosCtx.mapProviderRosNodes, getParentAndChildrenIds, notifyNavCtxSelection]
  );

  /**
   * Create elements of the tree view component
   */
  const buildHostTreeViewItem = useCallback(
    (providerId: string, treeItem: NodeTreeItem): React.JSX.Element => {
      if (!treeItem) {
        console.error("Invalid item ", providerId, treeItem);
        return <div key={`${providerId}#${generateUniqueId()}`} />;
      }
      /** Capability groups are marked with braces and must stay an own tree level. */
      const isCapabilityGroup = (groupName: string): boolean => groupName.startsWith("{") && groupName.endsWith("}");
      let { children, treePath, node, name } = treeItem;
      let namespacePart = "";
      // merge namespace levels with only one child, but never merge capability groups
      while (
        avoidGroupWithOneItem &&
        children &&
        children.length === 1 &&
        !isCapabilityGroup(name) &&
        !isCapabilityGroup(children[0].name)
      ) {
        const child = children[0];
        children = child.children;
        treePath = child.treePath;
        node = child.node;
        namespacePart = `${namespacePart}${name}/`;
        name = child.name;
      }
      const itemId = treePath;
      if (node && children && children.length === 0) {
        // no children means that item is a RosNode
        return (
          <NodeItem
            // add all relevant infos to key to update the TreeItem visualization
            key={`${itemId}-${node.screens?.length}-${node.launchInfo.size}`}
            itemId={itemId}
            node={node}
            namespacePart={namespacePart}
            onDoubleClick={(event: React.MouseEvent, itemId: string) => handleDoubleClickOnNode(event, itemId)}
            onMiddleClick={(event: React.MouseEvent, itemId: string) => handleMiddleClickOnNode(event, itemId)}
            onShowLoggersClick={(event: React.MouseEvent, itemId: string) => handleClickOnLoggers(event, itemId)}
          />
        );
      }
      // valid children means that item is a group
      return (
        <GroupItem
          key={itemId}
          itemId={itemId}
          groupName={`${namespacePart}${name}`}
          icon={
            <Stack direction="row" sx={{ alignItems: "center" }}>
              <GroupIcon treeItems={children} isDarkMode={useDarkMode} groupName={name} />{" "}
              <MultiScreenIcon treeItems={children} />
            </Stack>
          }
          countChildren={NodesCount(children)}
          onDoubleClick={(event: React.MouseEvent, id: string) => {
            handleDoubleClick(event, id);
          }}
        >
          {children.sort(compareTreeItems).map((tItem) => {
            return buildHostTreeViewItem(providerId, tItem);
          })}
        </GroupItem>
      );
    },
    [
      // do not include keyNodeList
      avoidGroupWithOneItem,
      useDarkMode,
      handleDoubleClick,
      handleDoubleClickOnNode,
      handleMiddleClickOnNode,
      handleClickOnLoggers,
    ]
  );

  const getVisibleNodeCountForProvider = useCallback(
    (providerId: string): number => {
      return visibleNodes.filter((n) => n.providerId === providerId).length;
    },
    [visibleNodes]
  );

  const getVisibleAndRunningNodeCountForProvider = useCallback(
    (providerId: string): number => {
      return visibleNodes.filter(
        (n) =>
          n.providerId === providerId && (n.status === RosNodeStatus.RUNNING || n.status === RosNodeStatus.ONLY_SCREEN)
      ).length;
    },
    [visibleNodes]
  );

  return (
    <>
      <Box
        sx={{ width: "100%", height: "100%", overflow: "auto" }}
        onClick={() => {
          // deselect items
          setSelectedItems([]);
          notifyNavCtxSelection([]);
        }}
      >
        {(!rosCtx.providers || rosCtx.providers.length === 0) && <InfoNoRunningDaemons />}
        <SimpleTreeView
          onClick={(event) => {
            // enable deselection
            event.stopPropagation();
          }}
          // apiRef={apiRef}
          aria-label="node list"
          slots={{ collapseIcon: ArrowDropDownIcon, expandIcon: ArrowRightIcon }}
          multiSelect
          expandedItems={expanded.expanded}
          // sx={{ height: '100%' }}
          selectedItems={selectedItems}
          onExpandedItemsChange={(event: React.SyntheticEvent | null, itemIds: string[]) =>
            handleToggle(event, itemIds)
          }
          onSelectedItemsChange={(event: React.SyntheticEvent | null, itemIds: string[]) =>
            handleSelect(event, itemIds)
          }
          expansionTrigger={"iconContainer"}
          sx={(theme) => ({
            "& .MuiTreeItem-content.Mui-selected, & .MuiTreeItem-content.Mui-selected.Mui-focused": {
              backgroundColor: alpha(theme.palette.primary.main, 0.18),
              color: theme.palette.text.primary,
            },
            "& .MuiTreeItem-content.Mui-selected:hover, & .MuiTreeItem-content.Mui-selected.Mui-focused:hover": {
              backgroundColor: alpha(theme.palette.primary.main, 0.28),
            },
          })}
        >
          {providerNodeTree?.sort(compareTreeProvider).map((item) => {
            let providerIsAvailable = false;
            let p = rosCtx.getProviderById(item.providerId as string, true);
            if (p?.isAvailable()) {
              providerIsAvailable = true;
            }
            if (!p) {
              // no provider was found: no provider found: we have a remote node and the provider daemon is not started there.
              // We create a new "not connected" provider.
              if (item.providerId) {
                p = rosCtx.createProvider(item.providerId, rosCtx.rosInfo?.version || "2");
                p.id = item.providerId;
              } else {
                return null; // skip this item, it has no providerId
              }
            }
            // loop through available hosts
            return (
              <HostItem
                key={p.id}
                provider={p}
                stopNodes={(idGlobalNodes: string[]) => {
                  stopNodes(idGlobalNodes);
                }}
                onDoubleClick={(event: React.MouseEvent, id: string) => {
                  handleDoubleClick(event, id);
                }}
                nodeCount={getVisibleNodeCountForProvider(p.id)}
                nodeRunningCount={getVisibleAndRunningNodeCountForProvider(p.id)}
              >
                {/* Show launch files if host is available (have children) */}
                {providerIsAvailable && (
                  <LaunchFileList
                    onMouseOver={(event: React.MouseEvent) => {
                      event.stopPropagation();
                    }}
                    providerId={p.id}
                    launchContentList={p.launchFiles}
                    selectNodesFromLaunch={(providerId: string, launch: LaunchContent) =>
                      selectNodesFromLaunch(providerId, launch)
                    }
                    onRemoveLaunch={(providerId: string, path: string, masteruri: string) =>
                      onRemoveLaunch(providerId, path, masteruri)
                    }
                    onReloadLaunch={(providerId: string, path: string, masteruri: string, fullReload: boolean) =>
                      onReloadLaunch(providerId, path, masteruri, fullReload)
                    }
                  />
                )}

                {item.children.sort(compareTreeItems).map((sortItem) => {
                  return buildHostTreeViewItem(item.providerId as string, sortItem);
                })}
              </HostItem>
            );
          })}
        </SimpleTreeView>
      </Box>
      {reloadDialog && (
        <LaunchFileModal
          selectedProvider={reloadDialog.file.providerId}
          selectedLaunchFile={reloadDialog.file}
          setSelectedLaunchFile={() => setReloadDialog(null)}
          onLaunchCallback={() => {}}
          reloadArgs={reloadDialog.args}
        />
      )}
    </>
  );
}
