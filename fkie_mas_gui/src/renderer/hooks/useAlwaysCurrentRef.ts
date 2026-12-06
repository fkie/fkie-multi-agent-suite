import { useEffect, useRef } from "react";

export function useAlwaysCurrentRef<T>(obj: T): React.RefObject<T> {
  const ref = useRef<T>(obj);

  useEffect(() => {
    ref.current = obj;
  }, [obj]);

  return ref;
}
