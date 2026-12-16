export const ShutdownManagerEvents = {
  emitCloseAppRequest: "ShutdownManager:emitCloseAppRequest",
  onCloseAppRequest: "ShutdownManager:onCloseAppRequest",
  cancelCloseTimeout: "ShutdownManager:cancelCloseTimeout",
  quitGui: "ShutdownManager:quitGui",
};

export type TerminateCallback = () => void;
/** Function that removes exactly the listener it was returned for */
export type TerminateUnsubscribe = () => void;

export type TShutdownManager = {
  onCloseAppRequest: (callback: TerminateCallback) => TerminateUnsubscribe;
  emitCloseAppRequest: () => void;
  cancelCloseTimeout: () => void;
  quitGui: () => void;
};
