const assert = require("node:assert/strict");
const test = require("node:test");
const { activate } = require("../dist/extension.js");

test("the panel counts messages from the bundled scene source", () => {
  let panel;
  activate({ registerPanel(definition) { panel = definition; } });
  let subscriptions;
  const host = {
    panelElement: {},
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
  assert.match(host.panelElement.textContent, /\b2$/);
});
