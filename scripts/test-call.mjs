// Loopback check of a whole call: a fake body and a fake phone talk
// through the brain. node scripts/test-call.mjs BRAIN
import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { once } from 'node:events';
import { mkdtempSync, rmSync } from 'node:fs';
import { createServer } from 'node:net';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';

const brainPath = process.argv[2];
if (!brainPath) throw Error('node scripts/test-call.mjs BRAIN');
const listener = createServer().listen(0, '127.0.0.1');
await once(listener, 'listening');
const bind = '127.0.0.1:' + listener.address().port;
await new Promise(done => listener.close(done));
const root = mkdtempSync(join(tmpdir(), 'vector-call-'));
const env = {
  HOME: root, VECTOR_BIND: bind, VECTOR_DATA_DIR: root, VECTOR_CONFIG: join(root, 'private'),
  VECTOR_QUIET_START: '0', VECTOR_QUIET_END: '0', TOKIO_WORKER_THREADS: '2', RUST_LOG: 'warn'
};
const brain = spawn(resolve(brainPath), [], { env, cwd: root, stdio: ['ignore', 'ignore', 'inherit'] });
const pause = ms => new Promise(done => setTimeout(done, ms));
const until = async (what, test) => {
  for (let i = 0; i < 80; i++) { const hit = test(); if (hit) return hit; await pause(50); }
  throw Error('Timed out: ' + what);
};
const status = async () => (await fetch('http://' + bind + '/api/status')).json();

try {
  for (let i = 0; ; i++) {
    try { await fetch('http://' + bind + '/api/capabilities'); break; }
    catch (e) { if (i > 100) throw e; await pause(50); }
  }
  assert.equal((await (await fetch('http://' + bind + '/api/capabilities')).json()).features.call, true);

  // With no robot the call is refused.
  const early = new WebSocket('ws://' + bind + '/ws/call?name=Sam');
  const refused = [];
  early.addEventListener('message', ev => typeof ev.data === 'string' && refused.push(JSON.parse(ev.data)));
  await once(early, 'close');
  assert.deepEqual(refused.at(-1), { type: 'ended', reason: 'robot_offline' });

  const body = new WebSocket('ws://' + bind + '/ws/body');
  body.binaryType = 'arraybuffer';
  await once(body, 'open');
  const commands = []; let speakerBytes = 0;
  body.addEventListener('message', ev => {
    const data = new Uint8Array(ev.data);
    if (data[0] === 0x10) commands.push(JSON.parse(new TextDecoder().decode(data.subarray(1))));
    if (data[0] === 0x11) speakerBytes += data.length - 1;
  });
  const event = e => {
    const json = new TextEncoder().encode(JSON.stringify(e));
    const frame = new Uint8Array(json.length + 1); frame[0] = 0x01; frame.set(json, 1); body.send(frame);
  };
  const mic = () => { const f = new Uint8Array(1 + 640); f[0] = 0x02; f.fill(7, 1); body.send(f); };
  event({ type: 'hello', esn: 'sim', hw_version: 2, lcd_width: 160, lcd_height: 80, os_version: 'fixture' });
  await pause(300);

  const phone = new WebSocket('ws://' + bind + '/ws/call?name=Sam');
  phone.binaryType = 'arraybuffer';
  const texts = []; let phoneBytes = 0;
  phone.addEventListener('message', ev => {
    if (typeof ev.data === 'string') texts.push(JSON.parse(ev.data)); else phoneBytes += ev.data.byteLength;
  });
  await once(phone, 'open');
  await until('ringing', () => texts.some(t => t.type === 'ringing'));
  await until('ringing screen', () => commands.some(c => c.type === 'set_face' && c.screen?.kind === 'ringing' && c.screen.name === 'SAM'));
  assert.equal((await status()).call.state, 'ringing');

  // A second caller is told the line is busy.
  const second = new WebSocket('ws://' + bind + '/ws/call?name=Alex');
  const busy = [];
  second.addEventListener('message', ev => typeof ev.data === 'string' && busy.push(JSON.parse(ev.data)));
  await once(second, 'close');
  assert.deepEqual(busy.at(-1), { type: 'ended', reason: 'busy' });

  // Nothing is heard by the phone before the tap; the tap answers.
  mic(); await pause(200);
  const beforeAnswer = phoneBytes;
  event({ type: 'touch_tap', timestamp_ms: 1 });
  await until('answered', () => texts.some(t => t.type === 'answered'));
  await until('call screen', () => commands.some(c => c.type === 'set_face' && c.screen?.kind === 'in_call'));
  assert.equal((await status()).call.state, 'active');

  // Listening: the robot's microphone reaches the phone, phone audio is dropped.
  for (let i = 0; i < 5; i++) { mic(); await pause(20); }
  await until('microphone at phone', () => phoneBytes > beforeAnswer);
  phone.send(new Uint8Array(640));
  await pause(200);
  assert.equal(speakerBytes, 0);

  // Talking: phone audio plays at twice the sample rate, the microphone is held.
  phone.send(JSON.stringify({ type: 'talk', on: true }));
  await pause(100);
  const heard = phoneBytes;
  for (let i = 0; i < 5; i++) { phone.send(new Uint8Array(640)); mic(); await pause(20); }
  await until('speaker audio', () => speakerBytes >= 5 * 1280 - 4);
  assert.equal(phoneBytes, heard);
  phone.send(JSON.stringify({ type: 'talk', on: false }));
  await pause(450);
  mic();
  await until('microphone after talking', () => phoneBytes > heard);

  // A call never drives the robot. Idle zero commands are the autonomy loop's own.
  assert.equal(commands.filter(c => c.type === 'emergency_stop'
    || (c.type === 'set_motors' && (c.left || c.right || c.lift || c.head))).length, 0);

  phone.send(JSON.stringify({ type: 'hangup' }));
  await until('ended', () => texts.some(t => t.type === 'ended' && t.reason === 'hangup'));
  await until('screen released', () => { const f = commands.filter(c => c.type === 'set_face').at(-1); return f && !f.screen; });
  assert.equal((await status()).call.state, 'idle');
  body.close();
  console.log('Passed call');
} finally {
  brain.kill();
  await pause(100);
  rmSync(root, { recursive: true, force: true });
}
