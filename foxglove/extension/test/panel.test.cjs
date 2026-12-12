const assert = require("node:assert/strict");
const test = require("node:test");
const { activate } = require("../dist/extension.js");

function panelElement() {
  const panel = { textContent: "" };
  const root = {
    set innerHTML(html) {
      if (!String(html).includes("data-panel='swarm-control'")) {
        throw new Error("swarm-control panel element missing");
      }
      root.panel = panel;
    },
    querySelector(selector) {
      if (selector === "[data-panel='swarm-control']") {
        return root.panel ?? null;
      }
      return null;
    },
    get textContent() {
      return root.panel ? root.panel.textContent : "";
    },
  };
  return root;
}

test("the panel counts messages from the bundled scene source", () => {
  let panel;
  activate({ registerPanel(definition) { panel = definition; } });
  let subscriptions;
  const host = {
    panelElement: panelElement(),
    subscribe(topics) { subscriptions = topics; },
    watch(field) { assert.equal(field, "currentFrame"); },
  };
  panel.initPanel(host);

  const frame = [{ topic: "/swarm/scene" }, { topic: "/swarm/scene" }];
  const currentFrame = frame.filter(message =>
    subscriptions.some(({ topic }) => topic === message.topic)
  );
  let rendered = false;
  host.onRender({ currentFrame }, () => { rendered = true; });
  assert.equal(rendered, true);
  const shown = host.panelElement.querySelector("[data-panel='swarm-control']");
  assert.equal(shown, host.panelElement.panel);
  assert.equal(shown.textContent, "Scene messages in current frame: 2");
  assert.match(host.panelElement.textContent, /\b2$/);
});
