// Run with node --test tewatashi_task/test/panel.test.js (no ROS or browser).
const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");
const source = fs.readFileSync(require.resolve("../web/panel.js"), "utf8");

function panel(port) {
  const elements = {}, events = {}, calls = [];
  const get = id => elements[id] ??= {
    classList: {toggle() {}}, appendChild() {}, prepend() {},
  };
  const ROSLIB = {
    Ros: class {
      constructor({url}) { events.url = url; }
      on(key, callback) { events[key] = callback; }
    },
    Topic: class {
      constructor({name}) { this.name = name; }
      subscribe(callback) { events[this.name] = callback; }
    },
    Service: class {
      constructor({name}) { this.name = name; }
      callService() { calls.push(this.name); }
    },
    ServiceRequest: class { constructor(data) { events.request = data; } },
  };
  vm.runInNewContext(source, {
    ROSLIB, URLSearchParams, window: {location: {port}}, setTimeout() {},
    document: {getElementById: get, createElement: () => ({}), addEventListener() {}},
  });
  events.connection();
  const status = (mode, opts = {}) => events["/tewatashi_task/status"]({
    data: JSON.stringify({mode, log: [], can_preview: true, ...opts}),
  });
  return {events, get, calls, status};
}

test("replay waits for snapshot, rejects motion, allows preview", () => {
  const {events, get, calls, status} = panel("8082");
  assert.match(events.url, /:9091$/);
  status("replay");
  assert.ok(get("btn-preview").disabled);
  status("replay", {snapshot_ready: true});
  assert.equal(get("btn-preview").disabled, false);
  for (const id of ["btn-start", "btn-home", "btn-approve"]) {
    assert.ok(get(id).disabled);
    get(id).onclick();
  }
  get("btn-preview").onclick();
  assert.deepEqual(calls, ["/tewatashi_task/preview"]);
  status("real");
  assert.ok(get("btn-preview").disabled);
  assert.ok(get("btn-start").disabled);
});

test("normal panel retains approval, busy and stop controls", () => {
  const {events, get, calls, status} = panel("8080");
  assert.match(events.url, /:9090$/);
  status("real", {busy: true, waiting_approval: true});
  assert.ok(get("chk-approval").disabled);
  assert.ok(get("btn-preview").disabled);
  assert.equal(get("btn-approve").disabled, false);
  get("btn-stop").onclick();
  assert.deepEqual(calls, ["/tewatashi_task/stop"]);
  status("mock", {busy: false});
  assert.equal(get("btn-start").disabled, false);
  events.close();
  events.connection();
  assert.ok(get("btn-start").disabled);
  assert.ok(get("btn-approve").disabled);
});

test("Next echoes the checkpoint once and redisplay never requests a new plan", () => {
  const {events, get, calls, status} = panel("8082");
  const step = {id: "trial-8", label: "SAM3"};
  status("replay", {busy: true, step_mode: true, step});
  assert.ok(get("chk-step").disabled);
  assert.equal(get("btn-next").disabled, false);
  assert.ok(get("btn-approve").disabled);
  get("btn-next").onclick();
  get("btn-next").onclick();
  assert.equal(events.request.step_id, step.id);
  status("replay", {busy: false, has_path: true});
  assert.ok(get("btn-next").disabled);
  assert.equal(get("btn-redisplay").disabled, false);
  get("btn-redisplay").onclick();
  assert.deepEqual(calls, ["/tewatashi_task/next", "/tewatashi_task/redisplay"]);
  events.close();
  assert.ok(get("btn-redisplay").disabled);
});

test("Next is unavailable during real motion approval", () => {
  const {get, calls, status} = panel("8080");
  status("real", {busy: true, waiting_approval: true, step: {id: "old"}});
  get("btn-next").onclick();
  assert.ok(get("btn-next").disabled);
  assert.deepEqual(calls, []);
});
