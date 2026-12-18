import { Button, Dialog, DialogActions, DialogContent, DialogTitle, Typography } from "@mui/material";
import * as React from "react";

export interface ConfirmOptions {
  title: string;
  message: React.ReactNode;
  confirmLabel?: string;
  cancelLabel?: string;
  destructive?: boolean; // Uses error color for the confirm button
}

interface ConfirmDialogProps extends ConfirmOptions {
  open: boolean;
  onConfirm: () => void;
  onCancel: () => void;
}

export function ConfirmDialog({
  open,
  title,
  message,
  confirmLabel = "OK",
  cancelLabel = "Cancel",
  destructive = false,
  onConfirm,
  onCancel,
}: ConfirmDialogProps): React.JSX.Element {
  return (
    <Dialog open={open} onClose={onCancel}>
      <DialogTitle>{title}</DialogTitle>
      <DialogContent>
        <Typography variant="body2">{message}</Typography>
      </DialogContent>
      <DialogActions>
        <Button size="small" color="inherit" onClick={onCancel}>
          {cancelLabel}
        </Button>
        <Button size="small" variant="outlined" color={destructive ? "error" : "primary"} onClick={onConfirm} autoFocus>
          {confirmLabel}
        </Button>
      </DialogActions>
    </Dialog>
  );
}

export function useConfirmDialog(): {
  confirm: (options: ConfirmOptions) => Promise<boolean>;
  confirmDialog: React.JSX.Element;
} {
  const [open, setOpen] = React.useState(false);
  // Options are kept after closing so the text does not flicker during the fade-out
  const [options, setOptions] = React.useState<ConfirmOptions>({ title: "", message: "" });
  const resolverRef = React.useRef<((result: boolean) => void) | null>(null);

  const settle = React.useCallback((result: boolean): void => {
    resolverRef.current?.(result);
    resolverRef.current = null;
    setOpen(false);
  }, []);

  const confirm = React.useCallback((opts: ConfirmOptions): Promise<boolean> => {
    // Cancel a still pending dialog before opening a new one
    resolverRef.current?.(false);
    return new Promise<boolean>((resolve) => {
      resolverRef.current = resolve;
      setOptions(opts);
      setOpen(true);
    });
  }, []);

  // Resolve a pending promise on unmount to avoid dangling awaits
  React.useEffect(() => {
    return () => {
      resolverRef.current?.(false);
      resolverRef.current = null;
    };
  }, []);

  const confirmDialog = (
    <ConfirmDialog {...options} open={open} onConfirm={() => settle(true)} onCancel={() => settle(false)} />
  );

  return { confirm, confirmDialog };
}
