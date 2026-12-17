import React from "react";

interface State {
  error: Error | null;
  componentStack: string | null;
}

const BOX_STYLE: React.CSSProperties = {
  position: "fixed",
  inset: 0,
  overflow: "auto",
  padding: 24,
  background: "#1e1e1e",
  color: "#f5f5f5",
  fontFamily: "Consolas, monospace",
  fontSize: 13,
  zIndex: 2147483647,
};

/** Last line of defense: shows render errors in the window instead of a blank screen. */
export class RootErrorBoundary extends React.Component<{ children: React.ReactNode }, State> {
  state: State = { error: null, componentStack: null };

  static getDerivedStateFromError(error: Error): Partial<State> {
    return { error };
  }

  componentDidCatch(error: Error, info: React.ErrorInfo): void {
    // Keep the log in the console as well
    console.error("[RootErrorBoundary]", error, info.componentStack);
    this.setState({ componentStack: info.componentStack ?? null });
  }

  render(): React.ReactNode {
    const { error, componentStack } = this.state;
    if (!error) return this.props.children;

    return (
      <div style={BOX_STYLE}>
        <h2 style={{ color: "#ff6b6b", marginTop: 0 }}>Application error</h2>
        <p style={{ fontSize: 15 }}>{error.message}</p>
        <pre style={{ whiteSpace: "pre-wrap" }}>{error.stack}</pre>
        {componentStack && <pre style={{ whiteSpace: "pre-wrap", opacity: 0.7 }}>{componentStack}</pre>}
      </div>
    );
  }
}
