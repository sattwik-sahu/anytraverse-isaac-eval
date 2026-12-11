import { ExtensionContext } from "@foxglove/extension";

import { initHocPanel } from "./HocPanel";

export function activate(extensionContext: ExtensionContext): void {
  extensionContext.registerPanel({ name: "HOC", initPanel: initHocPanel });
}
