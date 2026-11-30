// Run the page's actual gamepad handler without a browser or robot connection.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const path = require('node:path');
const source = fs.readFileSync(path.join(__dirname, '../../../scripts/udp_remote_bridge.py'), 'utf8');
const handler = source.slice(source.indexOf('const gamepadStatusEl'), source.indexOf('function setupPad'));
const pad = {id: 'Xbox', index: 0, connected: true, mapping: 'standard', axes: [0, 0, 0, 0],
  buttons: Array.from({length: 17}, () => ({pressed: false, value: 0}))};
const sent = [];
const context = vm.createContext({
  document: {getElementById: () => ({style: {}})},
  navigator: {getGamepads: () => [pad]}, window: {addEventListener() {}}, setInterval() {},
  cmd: {x: 0, y: 0, yaw: 0}, maxMove: 1, maxYaw: 1, tita: false,
  stateEl: {}, updateVelDisplay() {}, fetch: (url, request) => {sent.push(request.body); return Promise.resolve();}
});
vm.runInContext(handler, context);
function poll() { vm.runInContext('pollGamepad()', context); }
pad.axes[3] = 1;
poll();
assert.equal(Math.abs(context.cmd.yaw), 0, 'right stick vertical must not turn');
pad.axes[3] = 0;
pad.axes[2] = 1;
poll();
assert.equal(context.cmd.yaw, -1, 'right stick horizontal must turn');
pad.axes[2] = 0;
poll();
assert.equal(Math.abs(context.cmd.yaw), 0, 'release must stop turning');
for (const [index, state] of ['getup', 'getdown', 'locomotion', 'passive'].entries()) {
  pad.buttons[index].pressed = true;
  poll(); poll();
  pad.buttons[index].pressed = false;
  poll();
  assert.equal(sent[index], `state=${state}`);
}
assert.equal(sent.length, 4, 'held buttons must not repeat state transitions');
console.log('Xbox browser axes and A/B/X/Y transitions passed');

// Actual QtWebEngine Xbox 045e:0b13 report: no standard mapping, 8 axes, 15 buttons.
pad.id = 'Xbox Wireless Controller (Vendor: 045e Product: 0b13)';
pad.mapping = '';
pad.axes = Array(8).fill(0);
pad.buttons = Array.from({length: 15}, () => ({pressed: false, value: 0}));
vm.runInContext('resetGamepad()', context);
sent.length = 0;
for (const [index, state] of [[0, 'getup'], [1, 'getdown'], [3, 'locomotion'], [4, 'passive']]) {
  pad.buttons[index].pressed = true;
  poll(); poll();
  pad.buttons[index].pressed = false;
  poll();
  assert.equal(sent.at(-1), `state=${state}`, `raw Xbox button ${index}`);
}
assert.equal(sent.length, 4);
pad.axes[3] = 1;
poll();
assert.equal(Math.abs(context.cmd.yaw), 0);
pad.axes[3] = 0;
pad.axes[2] = 1;
poll();
assert.equal(context.cmd.yaw, -1);
console.log('Actual unmapped Qt Xbox X/Y and right-stick layout passed');

pad.id = 'Unknown unmapped controller';
vm.runInContext('resetGamepad()', context);
sent.length = 0;
pad.buttons[3].pressed = true;
poll();
assert.equal(sent.length, 0, 'unknown layouts must not guess state buttons');
assert.equal(Math.abs(context.cmd.yaw), 0);

// Exercise the actual transport: held commands need heartbeats and a real UDP ACK.
(async () => {
  const elements = new Map();
  const bodies = [];
  let ack = 'ok';
  const transport = vm.createContext({
    document: {hidden: false, getElementById(id) {
      if (!elements.has(id)) elements.set(id, {style: {}});
      return elements.get(id);
    }},
    setInterval() {},
    fetch: async (url, request) => {
      bodies.push(request.body);
      return {ok: true, text: async () => '', json: async () => ({udp_response: ack})};
    }
  });
  vm.runInContext(source.slice(source.indexOf('const statusEl'), source.indexOf('const gamepadStatusEl')), transport);
  const send = async () => { vm.runInContext('sendCmd()', transport); await new Promise(resolve => setImmediate(resolve)); };
  await send(); await send();
  assert.equal(bodies.length, 2, 'unchanged velocity must still send heartbeat');
  ack = 'timeout';
  await send();
  assert.equal(elements.get('status').textContent, 'Disconnected', 'UDP timeout is not Connected');
  transport.document.hidden = true;
  await send();
  assert.equal(bodies.length, 3, 'hidden page must stop claiming control');
  console.log('Remote heartbeat and acknowledgement checks passed');
})().catch(error => { console.error(error); process.exitCode = 1; });
