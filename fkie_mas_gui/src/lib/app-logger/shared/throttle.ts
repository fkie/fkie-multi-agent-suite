/** Default interval between two messages with the same key. */
export const DEFAULT_THROTTLE_MS = 60_000;

/** 60000 -> "1 min", 30000 -> "30 s", 500 -> "500 ms" */
function formatDuration(ms: number): string {
  if (ms >= 60_000 && ms % 60_000 === 0) return `${ms / 60_000} min`;
  if (ms >= 1000 && ms % 1000 === 0) return `${ms / 1000} s`;
  return `${ms} ms`;
}

/**
 * Marks a message as throttled.
 * " (throttled: 1 per 1 min)" or " (throttled: 1 per 1 min, +5 suppressed)"
 */
export function formatThrottleInfo(intervalMs: number, skipped: number): string {
  const info = `throttled: 1 per ${formatDuration(intervalMs)}`;
  return skipped > 0 ? ` (${info}, +${skipped} suppressed)` : ` (${info})`;
}

/**
 * Lets one message per key and interval pass and counts the suppressed ones.
 * No dependencies: usable in the main process and in the renderer.
 */
export class LogThrottle {
  // insertion order = age of the last message: the first key is the oldest
  private readonly last = new Map<string, number>();
  private readonly suppressed = new Map<string, number>();

  constructor(
    public intervalMs: number = DEFAULT_THROTTLE_MS,
    private readonly maxKeys = 1000,
    private readonly now: () => number = Date.now
  ) {}

  /**
   * @returns null if the message must be suppressed, otherwise the number of messages
   *          that were suppressed for this key since the last one (0 if none).
   */
  check(key: string): number | null {
    const time = this.now();
    const previous = this.last.get(key);
    if (previous !== undefined && time - previous < this.intervalMs) {
      this.suppressed.set(key, (this.suppressed.get(key) ?? 0) + 1);
      return null;
    }

    const skipped = this.suppressed.get(key) ?? 0;
    this.suppressed.delete(key);
    this.last.delete(key); // re-insert: the key becomes the newest
    this.last.set(key, time);

    // keys may be dynamic (e.g. host names): limit the memory
    if (this.last.size > this.maxKeys) {
      const oldest = this.last.keys().next().value;
      if (oldest !== undefined) {
        this.last.delete(oldest);
        this.suppressed.delete(oldest);
      }
    }
    return skipped;
  }

  clear(): void {
    this.last.clear();
    this.suppressed.clear();
  }
}

/** " (+5 similar messages suppressed)" or "" */
export function formatSuppressed(skipped: number): string {
  return skipped > 0 ? ` (+${skipped} similar message${skipped === 1 ? "" : "s"} suppressed)` : "";
}
