import { PanelExtensionContext } from "@foxglove/extension";

export interface SwarmNodeState {
  id: string;
  role: string;
  batteryPct: number;
}

export function initSwarmControlPanel(context: PanelExtensionContext): void {
  context.subscribe([{ topic: "/swarm/scene" }]);
  const root = context.panelElement;
  root.innerHTML = "<div data-panel='swarm-control'>Waiting for scene messages</div>";

  context.onRender = (renderState, done) => {
    const count = renderState.currentFrame?.length ?? 0;
    root.textContent = `Scene messages in current frame: ${count}`;
    done();
  };

  context.watch("currentFrame");
}
