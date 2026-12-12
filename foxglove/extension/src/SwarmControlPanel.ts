import { PanelExtensionContext } from "@foxglove/extension";

export function initSwarmControlPanel(context: PanelExtensionContext): void {
  context.subscribe([{ topic: "/swarm/scene" }]);
  const root = context.panelElement;
  root.innerHTML = "<div data-panel='swarm-control'>Waiting for scene messages</div>";
  const panel = root.querySelector<HTMLElement>("[data-panel='swarm-control']");
  if (panel === null) {
    throw new Error("swarm-control panel element missing");
  }

  context.onRender = (renderState, done) => {
    const count = renderState.currentFrame?.length ?? 0;
    panel.textContent = `Scene messages in current frame: ${count}`;
    done();
  };

  context.watch("currentFrame");
}
