// Add polyfills for backward compatibility with older browsers
import "react-app-polyfill/ie11";
import "react-app-polyfill/stable";
import editorIcon from "@/renderer/assets/google_edit_document.png";
import { bootstrap } from "@/renderer/bootstrap";
import { MonacoProvider } from "@/renderer/context/MonacoContext";
import { MonacoInitProvider } from "@/renderer/context/MonacoInitContext";
import EditorApp from "./App";

// Monaco providers sit inside PersistenceGate and ProviderStack, as in the original tree
const EditorRoot = () => (
  <MonacoProvider>
    <MonacoInitProvider>
      <EditorApp />
    </MonacoInitProvider>
  </MonacoProvider>
);

bootstrap(EditorRoot, { loadingMessage: "Loading settings...", icon: editorIcon });
