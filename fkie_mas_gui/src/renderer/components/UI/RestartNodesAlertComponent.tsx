import CloseOutlinedIcon from "@mui/icons-material/CloseOutlined";
import ExpandMoreIcon from "@mui/icons-material/ExpandMore";
import {
  Box,
  Button,
  Card,
  CardActions,
  Checkbox,
  Collapse,
  IconButton,
  List,
  ListItem,
  ListItemButton,
  ListItemIcon,
  ListItemText,
  Paper,
  Stack,
  Typography,
} from "@mui/material";
import { SnackbarContent, SnackbarKey, SnackbarMessage, useSnackbar } from "notistack";
import { forwardRef, useEffect, useState } from "react";
import { useCustomEventListener } from "react-custom-events";
import { EventProviderNodeBinaryModified, EventProviderNodeStarted } from "@/renderer/providers/events";
import { EVENT_PROVIDER_NODE_BINARY_MODIFIED, EVENT_PROVIDER_NODE_STARTED } from "@/renderer/providers/eventTypes";
import Provider from "@/renderer/providers/Provider";

interface RestartNodesComponentProps {
  id: SnackbarKey | undefined;
  message: SnackbarMessage;
  provider: Provider;
  nodeList: string[];
  onReload: (providerId: string, nodeList: string[]) => void;
}

const RestartNodesAlertComponent = forwardRef<HTMLDivElement, RestartNodesComponentProps>(
  function RestartNodesAlertComponent(props, ref) {
    const { id, message, provider, nodeList, onReload } = props;

    const [checked, setChecked] = useState<string[]>([]);
    const [currentNodeList, setCurrentNodeList] = useState<string[]>(nodeList);

    // set all items checked as default
    useEffect(() => {
      setChecked(nodeList);
    }, [nodeList]);

    const { closeSnackbar } = useSnackbar();
    const [expanded, setExpanded] = useState(false);

    function handleExpandClick(): void {
      setExpanded((oldExpanded) => !oldExpanded);
    }

    function handleDismiss(): void {
      closeSnackbar(id);
    }

    function handleToggle(value: string): void {
      // Functional update avoids stale state when toggling quickly
      setChecked((prev) => (prev.includes(value) ? prev.filter((v) => v !== value) : [...prev, value]));
    }

    // remove nodes started from this list to close this alert if the list is empty
    useCustomEventListener(
      EVENT_PROVIDER_NODE_STARTED,
      (data: EventProviderNodeStarted) => {
        if (data.provider.id !== provider.id) return;

        setChecked((prev) => prev.filter((value) => value !== data.node.name));

        const newNodeList = currentNodeList.filter((value) => value !== data.node.name);
        if (newNodeList.length > 0) {
          // Reuse the already computed list
          setCurrentNodeList(newNodeList);
        } else {
          // Close this alert if all nodes were started in another way
          handleDismiss();
        }
      },
      [currentNodeList]
    );

    // remove nodes started from this list to close this alert if the list is empty
    useCustomEventListener(
      EVENT_PROVIDER_NODE_BINARY_MODIFIED,
      (data: EventProviderNodeBinaryModified) => {
        if (data.provider.id !== provider.id) return;

        // Compare against the node list (not the checked list), so that nodes
        // unchecked by the user are not added a second time
        const newNames = data.nodeNames.filter((name) => !currentNodeList.includes(name));
        if (newNames.length === 0) return;

        setCurrentNodeList((prev) => [...prev, ...newNames]);
        setChecked((prev) => [...prev, ...newNames]);
      },
      [currentNodeList]
    );

    return (
      <SnackbarContent ref={ref}>
        <Card
          sx={{
            // marginTop: 7,
            color: (theme) => theme.palette.getContrastText(theme.palette.warning.main),
            backgroundColor: (theme) => theme.palette.warning.main,
          }}
        >
          <CardActions>
            <Stack direction="row" spacing="0.5em" sx={{ width: "100%", flexWrap: "wrap", alignItems: "center" }}>
              <Box sx={{ flexGrow: 1 }} />

              <IconButton
                aria-label={expanded ? "Show less" : "Show more"}
                sx={{
                  color: (theme) => theme.palette.getContrastText(theme.palette.warning.main),
                  transition: "transform .2s",
                  transform: expanded ? "rotate(180deg)" : "rotate(0deg)",
                }}
                onClick={handleExpandClick}
              >
                <ExpandMoreIcon fontSize="inherit" />
              </IconButton>

              {/* single Typography -> text wraps as one readable sentence */}
              <Typography variant="subtitle1" sx={{ minWidth: 0 }}>
                {message}{" "}
                <Box component="span" sx={{ fontWeight: 700, fontSize: "1.15em", whiteSpace: "nowrap" }}>
                  {currentNodeList.length}
                </Box>{" "}
                {currentNodeList.length === 1 ? "node" : "nodes"}
                {currentNodeList.length === 1 && (
                  <Box component="span" sx={{ fontStyle: "italic" }}>
                    {` (${currentNodeList[0]})`}
                  </Box>
                )}
                {" will be restarted on "}
                <Box component="span" sx={{ fontWeight: 700 }}>
                  {provider.name()}
                </Box>
              </Typography>

              <Button
                size="small"
                color="success"
                variant="contained"
                onClick={() => {
                  handleDismiss();
                  onReload?.(provider.id, checked);
                }}
              >
                Restart
              </Button>

              <IconButton
                onClick={handleDismiss}
                size="small"
                aria-label="Dismiss"
                sx={{ color: (theme) => theme.palette.getContrastText(theme.palette.warning.main) }}
              >
                <CloseOutlinedIcon fontSize="inherit" />
              </IconButton>
            </Stack>
          </CardActions>
          <Collapse in={expanded} timeout="auto" unmountOnExit>
            <Paper>
              <List
                sx={{
                  width: "100%",
                  maxHeight: 400,
                  overflow: "auto",
                  padding: 0,
                  margin: 0,
                }}
              >
                {currentNodeList?.map((node) => {
                  const labelId = `checkbox-list-label-${node}`;
                  return (
                    <ListItem key={node} disablePadding>
                      <ListItemButton onClick={() => handleToggle(node)} dense>
                        <ListItemIcon>
                          <Checkbox
                            edge="start"
                            checked={checked.indexOf(node) !== -1}
                            tabIndex={-1}
                            disableRipple
                            slotProps={{ input: { "aria-labelledby": labelId } }}
                            sx={{ padding: 0 }}
                          />
                        </ListItemIcon>
                        <ListItemText id={labelId} primary={node} />
                      </ListItemButton>
                    </ListItem>
                  );
                })}
              </List>
            </Paper>
          </Collapse>
        </Card>
      </SnackbarContent>
    );
  }
);

export default RestartNodesAlertComponent;
