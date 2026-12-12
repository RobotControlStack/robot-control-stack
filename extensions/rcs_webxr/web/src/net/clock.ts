// The headset clock of protocol/README.md section 2.3: Unix-epoch seconds of the headset.

/** A source of the headset clock in seconds. */
export type Clock = () => number;

/** Converts a `performance.now()`-style time (ms since the time origin) to headset-clock seconds. */
export function headsetSeconds(timeOrigin: number, t: number): number {
  return (timeOrigin + t) / 1000;
}

/** The headset clock of this page: `(performance.timeOrigin + performance.now()) / 1000`. */
export const headsetNow: Clock = () => headsetSeconds(performance.timeOrigin, performance.now());
