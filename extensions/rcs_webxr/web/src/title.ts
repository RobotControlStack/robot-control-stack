export const APP_TITLE = "RCS WebXR";

/** Renders the app title into `root`, replacing its content. */
export function renderTitle(root: HTMLElement): void {
  const heading = root.ownerDocument.createElement("h1");
  heading.textContent = APP_TITLE;
  root.replaceChildren(heading);
}
