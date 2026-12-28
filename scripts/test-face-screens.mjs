// Loopback check of the face director: a fake body records the faces the
// brain sends while screens are requested, held, replaced and cleared.
// node scripts/test-face-screens.mjs BRAIN
import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { once } from 'node:events';
import { mkdtempSync, rmSync } from 'node:fs';
import { createServer } from 'node:net';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';

const brainPath = process.argv[2];
if (!brainPath) throw Error('node scripts/test-face-screens.mjs BRAIN');
const listener = createServer().listen(0, '127.0.0.1');
await once(listener, 'listening');
const bind = '127.0.0.1:' + listener.address().port;
await new Promise(done => listener.close(done));
const root = mkdtempSync(join(tmpdir(), 'vector-face-'));
const env = {
  HOME: root, VECTOR_BIND: bind, VECTOR_DATA_DIR: root, VECTOR_CONFIG: join(root, 'private'),
  VECTOR_QUIET_START: '0', VECTOR_QUIET_END: '0', TOKIO_WORKER_THREADS: '2', RUST_LOG: 'warn'
};
const brain = spawn(resolve(brainPath), [], { env, cwd: root, stdio: ['ignore', 'ignore', 'inherit'] });
const pause = ms => new Promise(done => setTimeout(done, ms));
const post = async (path, body) =>
  (await fetch('http://' + bind + path, {
    method: 'POST', headers: { 'content-type': 'application/json' }, body: JSON.stringify(body)
  })).json();

try {
  for (let i = 0; ; i++) {
    try { await fetch('http://' + bind + '/api/capabilities'); break; }
    catch (e) { if (i > 100) throw e; await pause(50); }
  }
  const caps = await (await fetch('http://' + bind + '/api/capabilities')).json();
  assert.equal(caps.features.screens, true);

  const faces = [];
  const ws = new WebSocket('ws://' + bind + '/ws/body');
  ws.binaryType = 'arraybuffer';
  await once(ws, 'open');
  ws.addEventListener('message', ev => {
    const data = new Uint8Array(ev.data);
    if (data[0] !== 0x10) return;
    const cmd = JSON.parse(new TextDecoder().decode(data.subarray(1)));
    if (cmd.type === 'set_face') faces.push(cmd);
  });
  const send = event => {
    const json = new TextEncoder().encode(JSON.stringify(event));
    const frame = new Uint8Array(json.length + 1);
    frame[0] = 0x01; frame.set(json, 1);
    ws.send(frame);
  };
  send({ type: 'hello', esn: 'sim', hw_version: 2, lcd_width: 160, lcd_height: 80, os_version: 'fixture' });
  await pause(300);
  const next = async (what, test) => {
    for (let i = 0; i < 60; i++) {
      const hit = faces.find(test);
      if (hit) { faces.length = 0; return hit; }
      await pause(50);
    }
    throw Error('No face for: ' + what + ' ' + JSON.stringify(faces.slice(-3)));
  };

  // A requested screen arrives tidied for the robot's font.
  faces.length = 0;
  assert.equal((await post('/api/screen', { kind: 'cat', name: 'Miso \u{1F431}', emotion: 'curious', hold_s: 30 })).ok, true);
  const cat = await next('cat', f => f.screen?.kind === 'cat');
  assert.equal(cat.screen.name, 'MISO');
  assert.equal(cat.emotion, 'curious');

  // It stays up while something else asks for an ordinary expression.
  await post('/api/command', { type: 'set_face', emotion: 'happy', gaze_x: 0, gaze_y: 0 });
  const kept = await next('held over a new expression', f => true);
  assert.equal(kept.screen?.kind, 'cat');
  assert.equal(kept.emotion, 'curious');

  // A later request replaces it; clearing gives the face back.
  await post('/api/screen', { kind: 'ringing', name: 'Sam', hold_s: 30 });
  assert.equal((await next('ringing', f => f.screen?.kind === 'ringing')).screen.name, 'SAM');
  assert.equal((await post('/api/screen', { kind: 'none' })).ok, true);
  const back = await next('cleared', f => !f.screen);
  assert.equal(back.emotion, 'happy');

  // A short hold expires by itself.
  await post('/api/screen', { kind: 'hearts', hold_s: 1 });
  await next('hearts', f => f.screen?.kind === 'hearts');
  await next('hearts expired', f => !f.screen);

  // The docking expression says where he is going.
  await post('/api/command', { type: 'set_face', emotion: 'docking', gaze_x: 0, gaze_y: 0 });
  assert.equal((await next('going home', f => f.emotion === 'docking')).screen?.kind, 'going_home');

  // Speech puts its words on the screen.
  await post('/api/say', { text: 'Hello there, friend' });
  assert.equal((await next('caption', f => f.screen?.kind === 'caption')).screen.text, 'HELLO THERE, FRIEND');

  // Unknown screens are refused and send nothing.
  faces.length = 0;
  assert.equal((await post('/api/screen', { kind: 'fireworks' })).ok, false);
  await pause(300);
  assert.equal(faces.filter(f => f.screen?.kind === 'fireworks').length, 0);

  // A stroke is recorded.
  send({ type: 'petted', timestamp_ms: 1 });
  await pause(300);
  const status = await (await fetch('http://' + bind + '/api/status')).json();
  assert.ok(JSON.stringify(status.logs ?? status).includes('Petted'));
  ws.close();
  console.log('Passed face screens');
} finally {
  brain.kill();
  await pause(100);
  rmSync(root, { recursive: true, force: true });
}
