// A minimal typed event emitter for the app's pure modules (no DOM EventTarget, so it runs in Node tests).

/** Maps event names to the type of their payload. */
export type EventMap = Record<string, unknown>;

export type Listener<T> = (payload: T) => void;

export class Emitter<E extends EventMap> {
  readonly #listeners = new Map<keyof E, Set<Listener<never>>>();

  /** Registers `listener` for `event`; returns a function that removes it again. */
  on<K extends keyof E>(event: K, listener: Listener<E[K]>): () => void {
    let set = this.#listeners.get(event);
    if (set === undefined) {
      set = new Set();
      this.#listeners.set(event, set);
    }
    set.add(listener);
    return () => {
      set.delete(listener);
    };
  }

  /** Calls every listener of `event` with `payload`, in registration order. */
  emit<K extends keyof E>(event: K, payload: E[K]): void {
    const set = this.#listeners.get(event);
    if (set === undefined) return;
    for (const listener of [...set]) {
      (listener as Listener<E[K]>)(payload);
    }
  }
}
