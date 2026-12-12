// Reconnect back-off of protocol/README.md section 3: 1 s, doubling, at most 10 s.

export interface BackoffOptions {
  /** first delay, s */
  readonly initial: number;
  /** upper bound, s */
  readonly max: number;
}

export const DEFAULT_BACKOFF: BackoffOptions = { initial: 1, max: 10 };

/** Delay in seconds before reconnect attempt `attempt` (0 for the first attempt after a close). */
export function backoffDelay(attempt: number, options: BackoffOptions = DEFAULT_BACKOFF): number {
  if (!Number.isInteger(attempt) || attempt < 0) {
    throw new RangeError(`attempt must be a non-negative integer, got ${String(attempt)}`);
  }
  // 2 ** attempt overflows to Infinity for large attempts, which min() handles
  return Math.min(options.max, options.initial * 2 ** attempt);
}
