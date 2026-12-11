import { useEffect, useState } from "react";

/** Returns document.title and updates when it changes. */
export function useDocumentTitle(): string {
  const [title, setTitle] = useState(document.title);

  useEffect(() => {
    const titleElement = document.querySelector("title");
    if (!titleElement) return undefined;
    const observer = new MutationObserver(() => setTitle(document.title));
    observer.observe(titleElement, { childList: true, characterData: true, subtree: true });
    setTitle(document.title);
    return (): void => observer.disconnect();
  }, []);

  return title;
}
