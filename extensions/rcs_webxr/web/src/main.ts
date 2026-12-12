import { renderTitle } from "./title";

const root = document.getElementById("app");
if (root === null) {
  throw new Error("missing #app element");
}
renderTitle(root);
