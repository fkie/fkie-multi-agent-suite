import { useMemo } from "react";
import { type AppStateSetter, type UseAppStateOptions, useAppState } from "./useAppState";

/** [value, set, remove], like the return value of React's useState (plus remove) */
export type UseAppStateTuple<T> = readonly [value: T, set: AppStateSetter<T>, remove: () => void];

/**
 * Tuple variant of useAppState().
 * Same behavior and options, only the shape of the return value differs.
 *
 * @example
 * const [favorites, setFavorites] = useAppStateTuple<IMapFavorite[]>("map", "favorites", []);
 * setFavorites((prev) => prev.filter((f) => f.id !== id));
 */
export function useAppStateTuple<T>(
  namespace: string,
  key: string,
  defaultValue: T,
  options?: UseAppStateOptions<T>
): UseAppStateTuple<T> {
  const { value, set, remove } = useAppState<T>(namespace, key, defaultValue, options);
  // stable array identity as long as value and callbacks do not change
  return useMemo(() => [value, set, remove] as const, [value, set, remove]);
}
