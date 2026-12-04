import DeleteIcon from "@mui/icons-material/Delete";
import RefreshIcon from "@mui/icons-material/Refresh";
import TypeSpecimenIcon from "@mui/icons-material/TypeSpecimen";
import { Alert, AlertTitle, Box, IconButton, Stack, ToggleButton, Tooltip } from "@mui/material";
import { useEffect, useMemo, useReducer, useState } from "react";
import { useCustomEventListener } from "react-custom-events";
import { ParameterRootTree } from "@/renderer/components/ParameterTreeView";
import SearchBar from "@/renderer/components/UI/SearchBar";
import { DEFAULT_BUG_TEXT } from "@/renderer/context/LoggingContext";
import { BUTTON_LOCATIONS } from "@/renderer/context/SettingsContext";
import { useLoggingContext } from "@/renderer/hooks/useLoggingContext";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { useSetting } from "@/renderer/hooks/useSetting";
import { RosNode, RosNodeStatus, RosParameter } from "@/renderer/models";
import { Provider } from "@/renderer/providers";
import { EventProviderRosNodes } from "@/renderer/providers/events";
import { EVENT_PROVIDER_ROS_NODES } from "@/renderer/providers/eventTypes";

type TRootData = {
  provider: Provider;
  rosNode: RosNode | undefined;
  updateOnCreate?: boolean;
};

interface ParameterPanelProps {
  nodes: RosNode[];
  providers: string[];
}

/** collect the root entries of a provider: ROS1 has one entry, ROS2 one per running node */
function collectRootData(provider: Provider): TRootData[] {
  if (provider.rosVersion === "1") {
    return [{ provider, rosNode: undefined, updateOnCreate: true }];
  }
  return provider.rosNodes
    .filter((item) => item.status === RosNodeStatus.RUNNING)
    .map((item) => ({ provider, rosNode: item, updateOnCreate: false }));
}

export default function ParameterPanel(props: ParameterPanelProps): React.JSX.Element {
  const { nodes, providers } = props;
  const rosCtx = useRosContext();
  const logCtx = useLoggingContext();

  const [rootData, setRootData] = useState<TRootData[]>([]);
  const [forceReload, setForceReload] = useReducer((x) => x + 1, 0);
  const [searched, setSearched] = useState<string>("");
  const [selectedParameter, setSelectedParameter] = useState<{ provider: Provider; params: RosParameter[] }>();
  const [showWarning, setShowWarning] = useState<boolean>(false);
  const [backgroundColor] = useSetting<string>("backgroundColor");
  const [showParameterType, setShowParameterType] = useSetting<boolean>("showParameterType");
  const [buttonLocation] = useSetting<string>("buttonLocation");

  async function deleteSelectedParameters(): Promise<void> {
    if (selectedParameter) {
      if (!selectedParameter.provider.deleteParameters) {
        logCtx.error(
          `Provider ${selectedParameter.provider.name()} does not support [deleteParameters] method`,
          DEFAULT_BUG_TEXT,
          "deleteParameters not supported"
        );
        return;
      }

      const nodesParameter: Record<string, string[]> = {};
      for (const p of selectedParameter.params) {
        if (!nodesParameter[p.node]) {
          nodesParameter[p.node] = [];
        }
        nodesParameter[p.node].push(p.name);
      }
      await Promise.all(
        Object.keys(nodesParameter).map(async (node) => {
          const result = await selectedParameter.provider.deleteParameters(nodesParameter[node], node);

          if (result.result) {
            logCtx.success(
              `Parameter deleted successfully from ${selectedParameter.provider.name()}`,
              `${JSON.stringify(selectedParameter.params)}`,
              "parameter deleted"
            );
          } else {
            logCtx.error(
              `Could not delete parameters from ${selectedParameter.provider.name()}`,
              `${result.message}`,
              "delete parameters failed"
            );
          }
        })
      );
    }
    // TODO: update only involved provider / nodes
    setSelectedParameter(undefined);
    setForceReload();
  }

  useEffect(() => {
    if (!rosCtx.initialized) return;

    let newRootData: TRootData[] = [];
    if (nodes?.length > 0) {
      for (const node of nodes) {
        const provider = rosCtx.getProviderById(node.providerId);
        if (provider) {
          newRootData.push({ provider, rosNode: node, updateOnCreate: true });
        }
      }
    } else if (providers?.length > 0) {
      newRootData = providers
        .map((providerId) => rosCtx.getProviderById(providerId))
        // Drop unknown provider ids
        .filter((provider): provider is Provider => provider !== undefined)
        .flatMap(collectRootData);
    } else {
      newRootData = rosCtx.providers.flatMap(collectRootData);
      setShowWarning(newRootData.length > 5);
    }
    setRootData(newRootData);
    // Dependencies are kept as before: nodes/providers are not added on purpose,
    // because parents may pass new array instances on every render and reset the tree
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [rosCtx.initialized, rosCtx.providers, rosCtx.getProviderById, nodes, providers]);

  useCustomEventListener(EVENT_PROVIDER_ROS_NODES, (data: EventProviderRosNodes) => {
    if (nodes.length === 1 && nodes[0].providerId === data.provider.id) {
      for (const rosNode of data.nodes) {
        if (rosNode.name === nodes[0].name) {
          setRootData([{ provider: data.provider, rosNode: rosNode, updateOnCreate: true } as TRootData]);
          break;
        }
      }
    }
  });

  const createParameterItems = useMemo(() => {
    return (
      <Stack key="parameter-panel-param-items" direction="column" sx={{ flexGrow: 1 }}>
        {rootData.map((root) => {
          return (
            <ParameterRootTree
              key={root.rosNode ? root.rosNode.idGlobal : root.provider.id}
              provider={root.provider}
              rosNode={root.rosNode}
              updateOnCreate={root.updateOnCreate || rootData.length <= 5}
              filterText={searched}
              forceReload={forceReload}
              onSelectParams={(provider: Provider, params: RosParameter[]) => {
                if (params.length === 0) {
                  setSelectedParameter(undefined);
                } else {
                  if (provider.rosVersion === "1") {
                    setSelectedParameter({ provider: provider, params: params });
                  } else {
                    setSelectedParameter(undefined);
                  }
                }
              }}
            />
          );
        })}
      </Stack>
    );
  }, [rootData, forceReload, searched]);

  const createButtons = useMemo(() => {
    return (
      <Stack direction="row" spacing={0.5} sx={{ alignItems: "center" }}>
        <Tooltip title="Reload parameter list" placement="bottom" disableInteractive>
          <IconButton
            size="small"
            onClick={() => {
              setShowWarning(false);
              setForceReload();
            }}
          >
            <RefreshIcon sx={{ fontSize: "inherit" }} />
          </IconButton>
        </Tooltip>
        <Tooltip title="Show parameter types" placement="bottom" disableInteractive>
          <ToggleButton
            size="small"
            value="check"
            selected={showParameterType}
            onChange={() => setShowParameterType(!showParameterType)}
          >
            <TypeSpecimenIcon sx={{ fontSize: "inherit" }} />
          </ToggleButton>
        </Tooltip>

        {selectedParameter && (
          <Tooltip title="Delete selected ROS1 parameter" placement="bottom" disableInteractive>
            <span>
              <IconButton
                disabled={!selectedParameter}
                size="small"
                aria-label="Delete selected parameter"
                onClick={() => {
                  // Explicitly ignore the promise, errors are logged inside the function
                  void deleteSelectedParameters();
                }}
              >
                <DeleteIcon fontSize="inherit" />
              </IconButton>
            </span>
          </Tooltip>
        )}
      </Stack>
    );
  }, [selectedParameter, showParameterType, setShowParameterType]);

  return (
    <Box sx={{ backgroundColor: backgroundColor, height: "100%" }}>
      <Stack spacing={1} sx={{ height: "100%" }}>
        <Stack direction="row" spacing={0.5} sx={{ alignItems: "center" }}>
          {buttonLocation === BUTTON_LOCATIONS.LEFT && createButtons}

          <SearchBar
            onSearch={setSearched}
            placeholder="Filter parameters (OR: <space>, AND: +, NOT: !)"
            // defaultValue={initialSearchTerm}
            fullWidth
          />
          {buttonLocation === BUTTON_LOCATIONS.RIGHT && createButtons}
        </Stack>
        {showWarning && (
          <Alert
            severity="warning"
            style={{ minWidth: 0 }}
            onClose={() => {
              setShowWarning(false);
            }}
          >
            <AlertTitle>
              {
                "Many ROS nodes must be queried. This can take some time and affect other functions of the GUI during this time."
              }
            </AlertTitle>
            {"Use the filter and then click on refresh. And then delete filter!"}
          </Alert>
        )}
        <Box sx={{ backgroundColor: backgroundColor, height: "100%", overflow: "auto" }}>{createParameterItems}</Box>
      </Stack>
    </Box>
  );
}
