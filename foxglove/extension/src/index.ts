import { ExtensionContext } from "@foxglove/extension";

import { initSwarmControlPanel } from "./SwarmControlPanel";

export function activate(extensionContext: ExtensionContext): void {
  extensionContext.registerPanel({
    name: "swarm-control",
    initPanel: initSwarmControlPanel,
  });
}
