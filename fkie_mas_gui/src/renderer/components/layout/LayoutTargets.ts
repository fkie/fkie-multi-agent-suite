import { Actions, BorderNode, DockLocation, Model, TabNode } from "flexlayout-react";

import { LAYOUT_TAB_SETS, LAYOUT_TABS } from "./index";

export type TDockTarget = {
  /** id of the tabset or border node to dock into */
  id: string;
  isBorder: boolean;
  location: DockLocation;
};

/** Border nodes always use fixed ids of the form "border_<location>". */
export function findBorderByLocation(model: Model, location: DockLocation): BorderNode | undefined {
  const node = model.getNodeById(`border_${location.getName()}`);
  return node instanceof BorderNode ? node : undefined;
}

/** Maps a logical target id (e.g. LAYOUT_TAB_SETS.BORDER_BOTTOM) to a dock location. */
function borderLocationFor(toNodeId: string): DockLocation | undefined {
  switch (toNodeId) {
    case LAYOUT_TAB_SETS.BORDER_TOP:
      return DockLocation.TOP;
    case LAYOUT_TAB_SETS.BORDER_BOTTOM:
      return DockLocation.BOTTOM;
    case LAYOUT_TAB_SETS.BORDER_RIGHT:
      return DockLocation.RIGHT;
    default:
      return undefined;
  }
}

/**
 * Resolves the node a new tab should be added to.
 * Works for the main layout as well as for a domain sub-layout.
 */
export function resolveDockTarget(model: Model, toNodeId?: string, fallbackTabId?: string): TDockTarget | undefined {
  // 1) border target
  const location = toNodeId ? borderLocationFor(toNodeId) : undefined;
  if (location) {
    const border = findBorderByLocation(model, location);
    if (border) return { id: border.getId(), isBorder: true, location };
  }

  // 2) explicit target node inside this model
  if (toNodeId) {
    const target = model.getNodeById(toNodeId);
    if (target?.getType() === "tabset") return { id: target.getId(), isBorder: false, location: DockLocation.CENTER };
    if (target?.getType() === "tab") {
      const parent = target.getParent();
      if (parent) {
        const isBorder = parent.getType() === "border";
        return {
          id: parent.getId(),
          isBorder,
          location: isBorder ? (parent as BorderNode).getLocation() : DockLocation.CENTER,
        };
      }
    }
  }

  // 3) tabset of a well known fallback tab (e.g. the "Nodes" tab of a domain layout)
  if (fallbackTabId) {
    const parent = model.getNodeById(fallbackTabId)?.getParent();
    if (parent?.getType() === "tabset") return { id: parent.getId(), isBorder: false, location: DockLocation.CENTER };
  }

  // 4) active tabset
  const active = model.getActiveTabset();
  return active ? { id: active.getId(), isBorder: false, location: DockLocation.CENTER } : undefined;
}

/**
 * Makes sure a newly added border tab becomes visible:
 * if no tab of that border is currently selected, select the last one.
 */
export function ensureBorderTabVisible(model: Model, location: DockLocation): void {
  const border = findBorderByLocation(model, location);
  if (!border) return;
  const hasVisible = border.getChildren().some((c) => (c as TabNode).isVisible());
  if (!hasVisible && border.getChildren().length > 0) {
    model.doAction(Actions.selectTab(border.getChildren().slice(-1)[0].getId()));
  }
}

/**
 * Collapses a border when its last tab is closed.
 * If further tabs remain, a sibling is selected so the border stays open.
 */
export function collapseBorderOnLastTab(model: Model, tabId: string): void {
  const parent = model.getNodeById(tabId)?.getParent();
  if (parent?.getType() !== "border") return;

  const border = parent as BorderNode;
  const children = border.getChildren();
  const isSelected = border.getSelectedNode()?.getId() === tabId;

  // last tab of this border -> toggle (collapse) it
  if (children.length <= 1) {
    if (isSelected) model.doAction(Actions.selectTab(tabId));
    return;
  }

  // close border if last tab is logging tab
  if (children.length === 2) {
    if (children[0]?.getId() === LAYOUT_TABS.LOGGING) {
      model.doAction(Actions.selectTab(tabId));
    }
    return;
  }

  // more tabs left -> keep border open, move selection to a sibling
  if (isSelected) {
    const index = children.findIndex((c) => c.getId() === tabId);
    const sibling = children[index + 1] ?? children[index - 1];
    if (sibling) model.doAction(Actions.selectTab(sibling.getId()));
  }
}

/** Searches the tabset of the given tab for a sibling tab with the given component. */
export function findSiblingTabByComponent(model: Model, tabId: string, component: string): string | undefined {
  const parent = model.getNodeById(tabId)?.getParent();
  if (!parent || parent.getType() === "border") return undefined;
  for (const child of parent.getChildren()) {
    if (child.getType() !== "tab" || child.getId() === tabId) continue;
    if ((child as TabNode).getComponent() === component) return child.getId();
  }
  return undefined;
}

/** Deletes the tab and activates the nodes tab of the same tabset, if present. */
export function deleteTabAndSelectNodes(model: Model, tabId: string, component: string): void {
  if (!model.getNodeById(tabId)) return;
  // resolve the sibling before the node is removed from the model
  const nodesTabId = findSiblingTabByComponent(model, tabId, component);
  model.doAction(Actions.deleteTab(tabId));
  if (nodesTabId && model.getNodeById(nodesTabId)) {
    model.doAction(Actions.selectTab(nodesTabId));
  }
}

/**
 * Select a tab without the toggle behavior of flexlayout for border tabs:
 * selecting an already selected border tab would collapse the border.
 */
export function selectTabNoToggle(model: Model, tabId: string): void {
  const node = model.getNodeById(tabId);
  if (!node) return;
  const parent = node.getParent();
  if (parent?.getType() === "border") {
    const selected = (parent as BorderNode).getSelectedNode();
    // already selected -> keep it open
    if (selected?.getId() === tabId) return;
  }
  model.doAction(Actions.selectTab(tabId));
}
