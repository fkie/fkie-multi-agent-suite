const IGNORED_MESSAGES = [
  "ResizeObserver loop limit exceeded",
  "ResizeObserver loop completed with undelivered notifications.",
];

/** Shows errors outside of React (e.g. during startup) if the root element is still empty. */
export function installFatalErrorOverlay(container: HTMLElement): void {
  const show = (title: string, details: string): void => {
    // Only show if nothing was rendered (blank window)
    if (container.childElementCount > 0) return;
    if (document.getElementById("fatal-error-overlay")) return;

    const div = document.createElement("div");
    div.id = "fatal-error-overlay";
    div.style.cssText =
      "position:fixed;inset:0;overflow:auto;padding:24px;background:#1e1e1e;color:#f5f5f5;font-family:Consolas,monospace;font-size:13px;z-index:2147483647";
    const h = document.createElement("h2");
    h.style.color = "#ff6b6b";
    h.textContent = title;
    const pre = document.createElement("pre");
    pre.style.whiteSpace = "pre-wrap";
    pre.textContent = details; // textContent: no HTML injection
    div.append(h, pre);
    document.body.appendChild(div);
  };

  window.addEventListener("error", (e) => {
    if (IGNORED_MESSAGES.includes(e.message)) return;
    show("Uncaught error", e.error?.stack ?? e.message);
  });

  window.addEventListener("unhandledrejection", (e) => {
    const reason = e.reason as unknown;
    show("Unhandled promise rejection", reason instanceof Error ? (reason.stack ?? reason.message) : String(reason));
  });
}
