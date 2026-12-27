// Run an actual vector-brain against a fake body on an ephemeral loopback socket.
// There is no host, port or URL option. vector-sim only renders the camera.
// A synthetic low reading at the end of the straight survey exercises automatic
// return without a test-only command in the production controller.
import assert from 'node:assert/strict';
import {accessSync, constants, mkdirSync, mkdtempSync, readFileSync, writeFileSync, rmSync} from 'node:fs';
import {tmpdir} from 'node:os';
import {join, resolve} from 'node:path';
import {createServer} from 'node:net';
import {spawn} from 'node:child_process';
import {once} from 'node:events';
import {setTimeout as pause} from 'node:timers/promises';

const [brainPath, simPath, ...options] = process.argv.slice(2);
const two = options.includes('--two-cycles');
// vector-body sends one snapshot at most every 50 ms. Keep the 25 ms
// stress fixture available for one-packet interruptions between ticks.
const packetMs = options.includes('--body-rate') ? 50 : 25;
const trace = options.includes('--trace');
const checkTrace = options.includes('--check-trace');
const outFiles = options.filter(o=>o.startsWith('--trace-file='));
const traceFile = outFiles[0]?.slice('--trace-file='.length);
if(outFiles.length && (!checkTrace || outFiles.length!==1 || !traceFile || options.some(o=>o.startsWith('--block-save='))))
  throw Error('A single new --trace-file=PATH requires --check-trace and an unblocked run');

const stripe = !options.includes('--no-stripe');
const powerCheck = options.includes('--power-check');
const short = options.includes('--short-survey');
const cutoff = options.includes('--cutoff');
const cancel = options.includes('--cancel-recharge');
const interrupt = options.includes('--interrupt-recharge');
const flicker = options.includes('--contact-flicker');
let droppedAt = 0;
const field = options.includes('--field-tray');
const sensors = options.filter(o => o.startsWith('--sensor='));
if(sensors.length>1)throw Error('Only one --sensor per run');
const sensor=sensors[0]?.slice('--sensor='.length);
const stopExit = options.includes('--stop-on-exit');
const marked = options.includes('--require-tag');
const brightStart = options.includes('--bright-start');
if(brightStart && !marked)throw Error('--bright-start needs --require-tag');
const hideTag = options.includes('--hide-tag');
const weakIr = options.includes('--weak-ir');
if(weakIr && !hideTag)throw Error('--weak-ir needs --hide-tag');
if(marked && !short)throw Error('--require-tag needs --short-survey');
if(hideTag && (!marked || two || stopExit))throw Error('--hide-tag needs a single marked return');
if(cutoff && !(short && two))throw Error('--cutoff needs --short-survey --two-cycles');
if((cancel || interrupt) && !cutoff)throw Error('A recharge interruption needs --cutoff');
if(cancel && interrupt)throw Error('Choose one interruption');
if(checkTrace && two && !(interrupt && packetMs===50))
  throw Error('--check-trace needs a single return or --body-rate --interrupt-recharge');
if(flicker && (!short || two || stopExit || hideTag))throw Error('--contact-flicker needs one short return');
if(stopExit && (!short || two))throw Error('--stop-on-exit needs a single --short-survey');
const blocks=options.filter(o=>o.startsWith('--block-save='));
const block=blocks[0]?.slice('--block-save='.length);
if(blocks.length>1 || (blocks.length && (!short || two || stopExit || hideTag || flicker)))
  throw Error('Choose one --block-save for a single short survey');
const firstReadyMs = powerCheck ? 13500 : 5000;
if (!simPath || typeof WebSocket === 'undefined' ||
    options.some(o => !/^--sensor=(full|half|third|quarter)$/.test(o)
      && !o.startsWith('--trace-file=')
      && !/^--block-save=(schedule|map|journal)$/.test(o)
      && !['--bright-start', '--check-trace', '--body-rate', '--two-cycles', '--trace', '--no-stripe', '--power-check', '--short-survey', '--cutoff', '--cancel-recharge', '--interrupt-recharge', '--contact-flicker', '--stop-on-exit', '--field-tray', '--require-tag', '--hide-tag', '--weak-ir'].includes(o))) {
  throw Error('node scripts/test-dock-cycles.mjs BRAIN SIM [--check-trace [--trace-file=PATH]] [--body-rate] [--two-cycles] [--no-stripe] [--power-check] [--short-survey] [--cutoff [--cancel-recharge|--interrupt-recharge]] [--contact-flicker] [--block-save=schedule|map|journal] [--stop-on-exit] [--field-tray] [--require-tag [--bright-start] [--hide-tag [--weak-ir]]] [--sensor=full|half|third|quarter] [--trace]');
}

for (const path of [brainPath, simPath]) accessSync(resolve(path), constants.X_OK);
const listener = createServer().listen(0, '127.0.0.1');
await once(listener, 'listening');
const bind = '127.0.0.1:' + listener.address().port;
await new Promise(done => listener.close(done));
const root = mkdtempSync(join(tmpdir(), 'vector-dock-'));
const env = {
  HOME: root, VECTOR_BIND: bind, VECTOR_DATA_DIR: root, VECTOR_CONFIG: join(root, 'private'),
  VECTOR_QUIET_START: '0', VECTOR_QUIET_END: '0', TOKIO_WORKER_THREADS: '2', RUST_LOG: 'warn'
};
const origin = {x_mm: 0, y_mm: 0, yaw_rad: 0};
// In the weak-IR control, a missing print still leaves the room and
// the backplate in view. Leave the rollout clear and seed the surrounding
// cells with alternating unknowns and marginal obstacles.
const track = i => Math.abs(Math.floor(i/400)-200)<=1 && i%400>=199 && i%400<=211;
const initialGrid = Array.from({length:160000},(_,i) =>
  !weakIr || track(i) ? -100 : i%3===0 ? 22 : 0);
writeFileSync(join(root,'spatial_map.json'), JSON.stringify({
  pose: origin, charger_pose: origin, epoch: 73, grid: initialGrid
}));
const brain = spawn(resolve(brainPath), [], {env, cwd:root, stdio:['ignore','ignore','inherit']});
const camera = spawn(resolve(simPath), ['--camera-stdio'], {env, cwd:root, stdio:['pipe','pipe','inherit']});
let ws, tick, fault;
const fail = err => { fault ??= err; };
for (const child of [camera,brain]) child.on('error',fail);
camera.stdin.on('error',fail);
for (const signal of ['SIGTERM','SIGINT']) process.once(signal,()=>fail(Error(signal)));
const started = Date.now();
const sec = () => ((Date.now()-started)/1000).toFixed(2);
const log = (...args) => console.log(sec(), ...args);
async function api(name, data) {
  const response = await fetch('http://' + bind + '/api/' + name, {
    redirect:'error', signal:AbortSignal.timeout(2000),
    ...(data && {method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)})
  });
  assert.ok(response.ok);
  return response.json();
}
async function checkMetrics(completed,watching,observed) {
  const r=await fetch('http://'+bind+'/metrics',{redirect:'error',signal:AbortSignal.timeout(2000)});
  assert.ok(r.ok);
  const metrics=new Map((await r.text()).split('\n').filter(s=>s.startsWith('vector_')).map(s=>s.split(/\s+/)));
  const gauge=k=>Number(metrics.get('vector_'+k));
  assert.equal(gauge('mapping_schedule_enabled'),1);
  assert.equal(gauge('scheduled_returns_total'),completed);
  assert.equal(gauge('recharge_tracking'),Number(watching));
  assert.equal(gauge('recharge_observed'),Number(observed));
  assert.equal(gauge('recharge_expires_before_interval'),0);
  if(observed){
    assert.ok(gauge('recharge_high_seconds')>=285);
    assert.ok(gauge('recharge_remaining_seconds')>0);
  }
}
function send(packet) {
  ws.send(Buffer.concat([Buffer.from([1]),Buffer.from(JSON.stringify(packet))]));
}
function check() {
  if (fault) throw fault;
  assert.equal(brain.exitCode, null);
  assert.equal(camera.exitCode, null);
}
const t = {
  type:'telemetry', seq:0, encoders:Array.from({length:4},()=>({pos:0,delta:0,timestamp:0})),
  cliffs:[145,170,135,219], battery_volts:4.06, charger_volts:5.01, on_charger:true, battery_flags:3,
  body_temp_c:33, touch_raw:0, touched:false, button_pressed:false,
  prox:{ambient:40,raw_range_mm:0,sigma_mm:0,signal_rate_mcps:0,spad_count:182},
  imu:{accel_g:[-1,0,0],gyro_dps:[0,0,0]},safety_trip:'none',emotion:'happy',
  cam_luma:brightStart?21:7,flashlight:'off',cliff_gray_mask:0,cliff_mask:0
};
const drives=[];
let droppedSeq;
let stopping=false, brakeAt=0, cancelled=false;
let pulse, pulseCount=0;
const padX = field ? 5 : 26;
// Integrate the *previous* setpoint right up to a command change. A 102 ms
// pulse arriving 24 ms into a sample used to last up to 126 ms in the model.
// At full voltage that error alone could trip the 10 mm per-tread guard.
function driveIntegral(){
  let command={}, at=0, end=0, left=0, right=0, head=0;
  function advance(ms){
    const dt=Math.max(0,Math.min(end,ms)-at)/1000;
    left+=(command.left||0)*dt;
    right+=(command.right||0)*dt;
    head+=(command.head||0)*dt;
    at=ms;
  }
  return {
    set(ms,c){advance(ms); command=c; end=ms+(c.ttl_ms||0)},
    take(ms){
      advance(ms);
      const result=[left,right,head];
      left=right=head=0;
      return result;
    }
  };
}
for(let phase=0;phase<25;phase++){
  const motor=driveIntegral();
  motor.set(phase,{left:-.47,right:-.46,ttl_ms:102});
  let mm=0;
  for(let ms=25;ms<=150;ms+=25)mm+=motor.take(ms)[0]*185*.973;
  assert.ok(Math.abs(mm+.47*185*.973*.102)<1e-6);
  motor.set(158,{left:1,head:1,ttl_ms:50});
  motor.set(167,{left:-1,ttl_ms:50});
  motor.set(171,{});
  const [l,r,h]=motor.take(175);
  assert.ok(Math.abs(l-.005)<1e-6 && r===0 && h===.009);
}
const motor=driveIntegral();
const phases = new Set();
let mode = 'idle', last, frame=0, now, nextFrame=0;
let departures=0, onSince=started, launches=[], completed=0, chargeConfirmed=0;
let x=0,y=0,yaw=0,pitch=-.082,omega=0, left=0,right=0, turnBack=false;
const pos=()=>[x,y,yaw*180/Math.PI,pitch].map(a=>a.toFixed(2)).join(' ');
const queued=[];
let pending=Buffer.alloc(0);
camera.stdout.on('data', chunk => {
  pending=Buffer.concat([pending,chunk]);
  while(pending.length>=4) {
    const size=pending.readUInt32LE();
    if(pending.length<size+4) break;
    queued.push({due:Date.now()+125, bytes:Buffer.concat([Buffer.from([3]),pending.subarray(4,4+size)])});
    pending=pending.subarray(4+size);
  }
});
function command({data}) {
  const b=Buffer.from(data);
  if(b[0]!==16)return;
  const c=JSON.parse(b.subarray(1));
  if(c.type==='set_flashlight')t.flashlight=c.mode;
  if(c.type==='emergency_stop' || c.type==='set_motors'){
    const issued=Date.now();
    motor.set(issued,c);
    if(stopping && !brakeAt && c.type==='emergency_stop')brakeAt=Date.now();
    if(c.left||c.right) {
      if(checkTrace)drives.push(c);
      if(block)fail(Error('Wheel command with a blocked '+block+' save'));
      if(hideTag && mode==='visual_docking' && Math.abs(c.left+c.right)>.01)
        fail(Error('Translated during printed tag search'));
      if(brakeAt || cancelled)fail(Error('Motion after stop'));
      // Approximate the whole encoder response to an isolated tray pulse.
      // The two treads trade the lead while crossing the upper lip. The
      // simulated settling tail never sends or renews a motor command.
      if(field && c.left<0 && c.right<0 && c.ttl_ms<=110 && x<95) {
        if(pulse)fail(Error('Overlapping tray pulses'));
        const [vl,vr]=x>58?[120,144]:x>28?[120,96]:[108,114];
        pulse={start:issued,dl:c.left*vl*c.ttl_ms/1000,dr:c.right*vr*c.ttl_ms/1000,part:0};
        pulseCount++;
      }
      if(t.on_charger && Date.now()-onSince < (departures ? 30000 : firstReadyMs)) {
        fault=Error('Drive before verified launch');
      }
      if(trace)log('PWM',c.left.toFixed(2),c.right.toFixed(2),c.ttl_ms);
    }
  }
}
function sample() {
  if(ws.readyState!==WebSocket.OPEN)return;
  now=Date.now();
  const dt=(now-last)/1000;
  last=now;
  if(!dt)return;
  // 84 mm effective wheelbase, a small right lead, stationary head stops.
  const [l,r,h]=motor.take(now);
  let dl=l*185*.973;
  let dr=r*185*1.027;
  if (pulse) {
    const age=Math.max(0,now-pulse.start);
    const part=1-(1-Math.min(1,age/275))**2;
    dl=pulse.dl*(part-pulse.part);
    dr=pulse.dr*(part-pulse.part);
    pulse.part=part;
    if(part===1)pulse=undefined;
  }
  const dyaw=(dr-dl)/84;
  const dist=(dr+dl)*.5;
  x+=dist*Math.cos(yaw+dyaw*.5);
  y+=dist*Math.sin(yaw+dyaw*.5);
  yaw=Math.atan2(Math.sin(yaw+dyaw),Math.cos(yaw+dyaw));
  omega=dyaw/dt;
  const oldPitch=pitch;
  pitch=Math.min(.68,Math.max(-.48,pitch+h*8.2));
  left+=dl;
  right+=dr;
  const ax=-Math.cos(pitch),az=Math.sin(pitch);
  t.imu.accel_g=[ax,-.024,az];
  t.imu.gyro_dps=[omega*ax,(pitch-oldPitch)/dt,omega*az].map(a=>a*180/Math.PI);
  for(const [i,p] of [left/.1269,-right/.1269,0,(pitch-.261)/.002143].entries()) {
    const e=t.encoders[i];
    e.delta=Math.round(p)-e.pos;
    e.pos+=e.delta;
    e.timestamp=now>>>0;
  }
  if(x < -20 || x>(short ? 510 : 610) || Math.abs(y)>105) fault=Error('Left the test corridor at '+pos());
  const contact=x<=padX && Math.abs(y)<=10 && Math.abs(yaw)<.24;
  if(contact!==t.on_charger) {
    if(contact){
      log('Contact',pos());
      if(field) log('Measured tray model, pulses to contact',pulseCount);
      onSince=now; turnBack=false;
    }else{
      assert.ok(now-onSince>5000);
      if (departures) assert.equal(chargeConfirmed, departures);
      pulseCount=0;
      launches.push(now); departures++;
      log('Departure',departures,pos());
    }
    t.on_charger=contact;
  }
  if(!short && x>=442 && !turnBack){turnBack=true;log('Survey limit reached, simulate low reading',pos())}
  t.charger_volts=contact?5.02:0;
  t.battery_flags=contact?3:0;
  t.battery_volts=contact?(departures&&now-onSince<30000?3.89:4.06):(turnBack?3.61:4.06);
  if(cutoff && contact && departures===1) {
    // After a low sample, reach the top of charge. Hold readings for
    // 30 seconds at a time and switch to the floating supply after five minutes.
    const age=now-onSince;
    if(age>=330000) {
      t.battery_flags=5;
      t.battery_volts=3.565;
    } else if(age>=30000) {
      t.battery_volts=4.081+Math.floor((age-30000)/30000)*.001;
    }
  }
  if(powerCheck) {
    const age = now - onSince;
    if(contact && !departures && age < firstReadyMs) {
      // After five seconds of real power, a floating supply, a high
      // disconnected reading, and a low charging sample must all inhibit launch.
      t.battery_flags=age<11000?5:3;
      t.battery_volts=age<8000?3.565:age<11000?4.09:3.89;
    }
    if(!contact && turnBack) {
      // The firmware can hold the last high voltage throughout the drive.
      t.battery_volts=4.06;
      t.battery_flags=0x20;
    }
  }
  const c=Math.cos(yaw),s=Math.sin(yaw);
  t.cliffs=[28,28,-28,-28].map((d,i)=>{
    const side=i%2?-22:22;
    const a=x+d*c-side*s,b=y+d*s+side*c;
    if(a>60||Math.abs(b)>38)return [690,822,648,698][i];
    if(field) {
      // In encoder space the bright strip ends before the front lip.
      if(a>50)return 145;
      if(a<=14)return i===2?135:225;
      return Math.abs(b)<18?(i<2?375:415):135;
    }
    if(a>34)return 145;
    if(a<=22 && i>=2)return i===2?135:225;
    return Math.abs(b)<18?415:135;
  });
  const ray=(x+48)/(-c)-34;
  const face=c<-.4 && Math.abs(y+(ray+34)*s)<55 && ray<650;
  // Consecutive integrations from a stationary sensor can have the
  // same range. Supply a small ambient fluctuation between integrations.
  t.prox.ambient=40+(t.seq%3);
  t.prox.raw_range_mm=face?Math.round(ray):65;
  t.prox.signal_rate_mcps=face&&!weakIr?5300:360;
  t.timestamp_ms=now;
  t.seq++;
  // Perturb exactly one input packet, leaving the physical pose and
  // subsequent telemetry intact. A 100 ms snapshot can miss this.
  if(!droppedAt && departures===1 && contact &&
      ((interrupt && now-onSince>=375000) || (flicker && now-onSince>=2475))) {
    droppedAt=now;droppedSeq=t.seq;
    log('One-packet power loss', t.seq);
    send({...t,on_charger:false,charger_volts:0,battery_flags:0,battery_volts:3.99});
  } else {
    send(t);
  }
  if(now>=nextFrame) {
    nextFrame=now+(contact && now-onSince>10000 ? 1000:200);
    camera.stdin.write(JSON.stringify({x,y,yaw,pitch,omega,light:t.flashlight,sensor,
      stripe:stripe && departures<2,...(hideTag?{hide_tag:true}:{}),acquired_ms:now,frame:++frame})+'\n');
  }
  while(queued.length&&queued[0].due<=now)ws.send(queued.shift().bytes);
}
async function test() {
  let ready=false;
  for(let i=0;i<60&&!ready;i++) {
    check();
    ready=!!await api('status').catch(()=>null);
    if(!ready)await pause(50);
  }
  assert.ok(ready);
  ws=new WebSocket('ws://'+bind+'/ws/body');
  ws.binaryType='arraybuffer';
  ws.onmessage=command;
  await once(ws,'open');
  send({type:'hello',esn:'sim',hw_version:2,lcd_width:184,lcd_height:96,os_version:'fixture'});
  last=Date.now();onSince=last;
  tick=setInterval(()=>{try{sample()}catch(e){fault=e}},packetMs);
  // Saving the short option must leave a disabled schedule disabled.
  if(short) {
    const saved=await api('schedule',{short_survey:true,short_require_tag:marked});
    assert.equal(saved.schedule.short_require_tag,marked);
    assert.equal(saved.schedule.short_survey,true);
    assert.equal(saved.schedule.enabled,false);
  }
  const settings=await api('schedule',{enabled:true,start_hour:0,end_hour:0,interval_mins:20,
    max_run_mins:2,min_launch_volts:4.0,silent_night_mode:true});
  assert.equal(settings.schedule.enabled,true);
  if(short)assert.equal(settings.schedule.short_survey,true);
  assert.equal(settings.schedule.short_require_tag,marked);
  if(block) {
    // Settings have saved successfully. Interfere with exactly one atomic
    // file write in this disposable directory, after arming but before launch.
    const [file,metric,value]={
      schedule:['schedule.json.tmp','schedule_save_failed',1],
      map:['spatial_map.json.tmp','map_save_failed',1],
      journal:['journey-v1-73.json.new','journal_available',0]
    }[block];
    mkdirSync(join(root,file));
    const until=Date.now()+firstReadyMs+3800;
    while(Date.now()<until) {
      await pause(120);
      check();
    }
    const {schedule,dock_stats:d,mapping_storage_issue:issue}=await api('status');
    assert.ok(issue,'Expected a visible '+block+' failure');
    assert.equal(schedule.enabled,block!=='schedule');
    assert.equal(schedule.completed_runs,0);
    assert.equal(d.active_run_scheduled,false);
    assert.equal(departures,0);
    const disk=JSON.parse(readFileSync(join(root,'schedule.json'),'utf8'));
    // A failed settings write leaves the previous version on disk.
    // Other failures can be seen before the reservation or during save.
    assert.equal(disk.enabled,true);
    assert.equal(disk.last_run_ms,block==='schedule'?0:schedule.last_run_ms);
    if(block==='schedule')assert.ok(schedule.last_run_ms>0,'Never attempted a reservation');
    const response=await fetch('http://'+bind+'/metrics',{redirect:'error',signal:AbortSignal.timeout(2000)});
    assert.ok(response.ok);
    assert.ok((await response.text()).split('\n').includes('vector_'+metric+' '+value));
    check();
    log('Held on dock, zero wheel commands,',metric,value,issue);
    return;
  }
  const shortReturns = new Set();
  let sawScan=false, rejectedAt=0, policyChanged=false;
  let lastScan=0;
  let fromCutoff=false;
  let stage='',lastState='',lastLog=0;
  for(;;){
    check();
    const status=await api('status');
    mode=status.mode;
    stage=status.dock_stats.last_stage;
    if(lastState!==mode+' '+stage){
      lastState=mode+' '+stage;
      log(lastState,pos(),status.dock_stats.last_result);
    }
    if(short) for(const l of status.logs) {
      if(l.kind==='schedule' && l.message.includes('Short survey cleared the dock'))shortReturns.add(l.ts_ms);
      if(l.kind==='schedule' && l.message.includes('verified recharge=true'))fromCutoff=true;
      if(l.kind==='battery' && l.message.includes('Low battery'))throw Error('Unexpected low trigger');
    }
    if(trace) for(const l of status.logs) {
      if(l.ts_ms<=lastLog)continue;
      lastLog=l.ts_ms;
      if(['dock','nav','safety','battery','schedule'].includes(l.kind))log(l.message);
    }
    const {schedule,dock_stats:d,charge_progress:p}=status;
    if (p) {
      assert.ok(short && schedule.enabled && schedule.short_survey);
      assert.equal(mode,'charging');
      assert.ok(status.telemetry.on_charger);
      assert.ok(!cancelled, 'Charge evidence survived an emergency stop');
      if (!phases.has(p.phase)) {
        log('Recharge observation',p.phase,p.high_s,p.since_cutoff_s);
        await checkMetrics(schedule.completed_runs,true,p.phase==='observed');
      }
      phases.add(p.phase);
      if (p.phase==='observed') {
        assert.ok(cutoff && p.high_s >= p.high_required_s);
        assert.ok(p.since_cutoff_s >= p.settle_required_s);
        assert.ok(p.remaining_s >= 0 && !p.expires_before_interval);
      }
    }
    if (cutoff && !departures) assert.equal(p,null,'Cold dock start reused prior charge');
    if(stopExit && departures===1 && !stopping && x>=145) {
      assert.equal(mode,'curious_roam');
      assert.ok(d.active_run_scheduled && !stage && !t.on_charger && x<220);
      stopping=true;
      assert.equal((await api('command',{type:'emergency_stop'})).ok,true);
      log('Sent stop during rollout',pos());
      continue;
    }
    if(stopping) {
      assert.equal(mode,'idle');
      assert.equal(d.active_run_scheduled,false);
      assert.equal(schedule.completed_runs,0);
      assert.equal(d.attempts,0);
      assert.equal(schedule.enabled,true);
      if(!brakeAt && x>240)throw Error('No emergency brake during rollout');
      if(brakeAt && Date.now()-brakeAt>=5000) {
        assert.ok(x<240 && !t.on_charger && departures===1);
        log('Passed stop during rollout, no new motion in five seconds',pos());
        return;
      }
      if(Date.now()-started>30000)throw Error('No emergency stop observed');
      await pause(80);
      continue;
    }
    if(cancel && !cancelled && chargeConfirmed===1 && now-onSince>=375000) {
      assert.equal(mode,'charging');
      assert.equal(t.battery_flags,5);
      assert.equal((await api('command',{type:'emergency_stop'})).ok,true);
      cancelled=true;
      log('Revoked measured recharge on the floating supply');
    }
    if(interrupt && droppedAt && now-droppedAt>1200) {
      assert.deepEqual([...phases],['charging','high','settling','observed']);
      assert.equal(p,null,'One packet without charger power must invalidate recharge history');
      cancelled=true;
    }
    if(flicker && droppedAt) {
      assert.equal(schedule.completed_runs,0);
      assert.equal(d.successes,0);
      if(schedule.consecutive_dock_failures) {
        assert.ok(['contact_interrupted','lost_contact'].includes(d.last_result),d.last_result);
        assert.equal(departures,1);
        assert.equal(d.attempts,1);
        assert.equal(p,null);
        // If this tick saw the dropped packet, failure can be
        // published before the very next (powered) packet even exists.
        // Wait for the receiver to observe it before pinning the trace.
        if(status.telemetry.seq<=droppedSeq){
          if(now-droppedAt>1000)throw Error('No telemetry after contact loss');
          await pause(20);
          continue;
        }
        assert.equal(status.telemetry.on_charger,true);
        log('Passed brief contact loss',d.last_result);
        return;
      }
      if(now-droppedAt>7000)throw Error('Missed contact interruption');
    }
    if(cancelled && now-launches[0]>1210000) {
      // A missing sample can land on the autonomy tick (charging -> idle)
      // or between ticks (still charging). Both must revoke the evidence.
      assert.ok(mode==='charging' || (interrupt && mode==='idle'),mode);
      assert.equal(status.telemetry.on_charger,true);
      assert.equal(status.telemetry.battery_flags,5);
      assert.equal(p,null);
      assert.equal(d.last_result,'docked');
      assert.equal(d.successes,1);
      assert.equal(schedule.enabled,true);
      assert.equal(schedule.short_survey,true);
      assert.equal(schedule.completed_runs,1);
      assert.equal(d.active_run_scheduled,false);
      assert.equal(departures,1);
      assert.equal(fromCutoff,false);
      assert.ok(t.on_charger && t.battery_flags===5);
      await checkMetrics(1,false,false);
      log('Passed canceled recharge beyond the next launch time');
      return;
    }
    if(marked && departures>lastScan && mode==='visual_docking'){
      const target=brightStart?440:300;
      assert.ok(Math.abs(x-target)<40,'Wrong distance at marker search '+pos());
      log('Began marked scan near',target,'mm at',pos());
      lastScan=departures;
    }
    if(hideTag) {
      // The controller publishes a terminal stage, saves the result and
      // then leaves visual_docking. Status can land between those writes.
      if(stage==='dock_tag_not_found') {
        assert.ok(sawScan && policyChanged);
        cancelled=true;
      } else if(mode==='visual_docking') {
        assert.ok(!cancelled,'Search resumed after a terminal stage');
        assert.ok(['','pre_posture','searching'].includes(stage),'Unexpected stage '+stage);
        if(stage==='searching')sawScan=true;
        if(sawScan && !policyChanged) {
          const edit=await api('schedule',{short_require_tag:false});
          assert.equal(edit.schedule.short_require_tag,false);
          policyChanged=true;
        }
      }
      if(schedule.consecutive_dock_failures || rejectedAt) {
        assert.ok(sawScan && policyChanged && departures===1 && !t.on_charger);
        assert.equal(schedule.completed_runs,0);
        assert.equal(d.successes,0);
        assert.equal(d.attempts,1);
        assert.equal(schedule.consecutive_dock_failures,1);
        assert.equal(stage,'dock_tag_not_found');
        assert.equal(d.last_result,'dock_tag_not_found');
        if(!rejectedAt) {
          rejectedAt=Date.now();
          cancelled=true;
        } else if(Date.now()-rejectedAt>4000) {
          assert.ok(status.logs.some(l=>l.message.includes('dock_tag_not_found')));
          assert.equal(mode,'idle');
          assert.equal(d.active_run_scheduled,false);
          if(weakIr) {
            const grid=await api('map');
            assert.equal(grid.epoch,73);
            assert.equal(grid.cells.length,initialGrid.length);
            const changed=grid.cells.filter((v,i)=>!track(i)&&v!==initialGrid[i]);
            assert.equal(changed.length,0,'Cells changed outside the rollout with no valid range');
            const ranges=await api('survey');
            assert.equal(ranges.survey.trips.length,0);
            log('Weak IR and camera sweep preserved all cells outside the rollout');
          }
          log('Passed hidden tag, no translation, no relocation or retry, one failed attempt');
          return;
        }
      }
      if(Date.now()-started>60000)throw Error('Missing tag did not stop in time');
      await pause(80);
      continue;
    }
    if(schedule.consecutive_dock_failures || (departures>completed && !d.active_run_scheduled && d.last_result!=='docked' && schedule.completed_runs===completed)) {
      throw Error('Interrupted or failed: '+JSON.stringify([d,status.logs.slice(-4)]));
    }
    if(schedule.completed_runs>completed){
      completed=schedule.completed_runs;
      assert.equal(completed,departures);
      if(marked)assert.equal(lastScan,completed,'Missing initial marked scan');
      if(short)assert.equal(shortReturns.size,completed, 'Each launch should clear the ramp and request home immediately');
      assert.equal(d.successes,completed);assert.equal(d.attempts,completed);
      assert.equal(d.last_result,'docked');assert.equal(d.active_run_scheduled,false);
      assert.ok(t.on_charger && Date.now()-onSince>=4900);
    }
    // The wall timer can fire just before the next packet arrives.
    // Leave a few more samples in the recorder to demonstrate the full
    // 30 seconds independently on both clocks.
    if(t.on_charger && completed>chargeConfirmed && Date.now()-onSince>=30250){
      chargeConfirmed=completed;
      const j=await api('journal');
      log('Verified 30 seconds, cumulative travel mm',Math.round(j.stats.travel_mm));
      assert.ok(j.stats.travel_mm>500*completed);
      const ranges=await api('survey');
      assert.equal(ranges.epoch,j.epoch);
      const trips=ranges.survey.trips;
      assert.equal(trips.length,completed,'One range history per powered survey');
      const {views:observations,status}=trips.at(-1);
      assert.ok(status && status.departed_ms > 0, 'Record the powered departure');
      assert.ok(status.sampling_end && status.return_check, 'Keep the scan and return outcomes distinct');
      const {reason,residual}=status.return_check;
      if(reason==='settled_contact'){
        assert.ok(residual && [residual.dx_mm,residual.dy_mm,residual.dyaw_rad].every(Number.isFinite));
        assert.ok(residual.contact_ms>=status.departed_ms && residual.contact_ms<=status.return_check.at_ms);
        assert.ok(Math.abs(residual.dyaw_rad)<=Math.PI+1e-6);
      }else{
        assert.equal(residual,undefined,'Untrusted travel cannot supply a dock correction');
      }
      log('Survey stop and return check',status.sampling_end.reason,reason,JSON.stringify(residual??null));
      assert.ok(observations.length>0 && observations.length<=192);
      for(const p of observations) {
        assert.equal(p.signal_rate_mcps,5300,'Reject lift reflections and weak samples');
        assert.ok(p.range_mm>=35 && p.range_mm<650 && p.samples>0 && p.samples<=9);
        assert.ok(p.x_mm>=145 && Math.cos(p.yaw_rad)<-.35);
      }
      log('Recorded distinct range views',observations.length);
      if(completed===(two?2:1))break;
    }
    if(Date.now()-started>(two?1410000:165000))throw Error('Cycle timeout');
    if(!departures && Date.now()-started>firstReadyMs+9000)throw Error('Did not launch: '+JSON.stringify(status.logs.slice(-4)));
    await pause((mode==='charging'||cancelled) && now-onSince>40000?500:80);
  }
  assert.ok(!stopExit && !cancel && !interrupt && !flicker, 'Missed the planned cancellation');
  if(two) assert.ok(launches[1]-launches[0]>=1199000);
  if(short)assert.equal(fromCutoff,cutoff,'Check which battery evidence authorized the launch');
  if (cutoff) assert.deepEqual([...phases],['charging','high','settling','observed']);
  log('Passed',completed,'simulated cycle(s) with verified power.');
}
async function readTrace(){
  const first=await api('dock-trace');
  const {oldest,newest,start_ms}=first;
  assert.equal(first.version,1);
  if(block) {
    assert.equal(drives.length,0);
    assert.equal(newest,0);
    return;
  }
  assert.equal(oldest,1);
  const rows=[];
  let last=0;
  while(rows.length<newest){
    const page=rows.length?await api('dock-trace?after='+rows.length+'&until='+newest):first;
    assert.equal(page.start_ms,start_ms);
    assert.ok(page.rows.length>0 && page.rows.length<=128);
    for(const row of page.rows){
      assert.equal(row.id,rows.length+1);
      assert.ok(row.elapsed_us>=last);
      last=row.elapsed_us;
      assert.equal(row.link,1);
      rows.push(row);
    }
  }
  assert.equal(rows.length,newest);
  return {version:1,start_ms,oldest,newest,rows};
}
function verifyTrace({rows}){
  const writes=rows.filter(r=>r.kind==='sent').map(r=>r.command);
  const motors=writes.filter(c=>c.left||c.right);
  assert.ok(motors.length>0);
  assert.deepEqual(motors,drives);
  const samples=new Map(rows.filter(r=>r.kind==='sample').map(r=>[r.data.seq,r.data]));
  assert.ok(samples.size>10);
  if(flicker || interrupt){
    if(flicker)assert.equal(samples.get(droppedSeq-1).on_charger,true);
    assert.equal(samples.get(droppedSeq).on_charger,false);
    assert.equal(samples.get(droppedSeq+1).on_charger,true);
  }
  if(!stopExit && !hideTag && !flicker){
    const telemetry=rows.filter(r=>r.kind==='sample');
    const leftBase=telemetry.findIndex(r=>!r.data.on_charger);
    const contact=telemetry.findIndex((r,i)=>i>leftBase && r.data.on_charger);
    assert.ok(leftBase>=0 && contact>leftBase);
    let duration=0;
    const first=telemetry[contact];
    for(let i=contact;i<telemetry.length && duration<30000;i++){
      const packet=telemetry[i], t=packet.data;
      assert.ok(t.on_charger && t.charger_volts>4 && t.safety_trip==='none');
      if(i>contact){
        const prev=telemetry[i-1];
        const gap=t.timestamp_ms-prev.data.timestamp_ms;
        assert.ok(gap>0 && gap<=350 && packet.elapsed_us-prev.elapsed_us<=350000);
      }
      duration=Math.min(t.timestamp_ms-first.data.timestamp_ms,
                        (packet.elapsed_us-first.elapsed_us)/1000);
    }
    assert.ok(duration>=30000,'Expected a full 30 seconds of recorded external power');
    log('Measured on both packet clocks',duration,'ms');
  }
  const decisions=rows.filter(r=>r.kind==='decision');
  if(stopExit)assert.ok(writes.some(c=>c.type==='emergency_stop'));
  else {
    assert.ok(decisions.length>0);
    for(const d of decisions)assert.equal(samples.get(d.packet)?.timestamp_ms,d.body_ms);
    if(hideTag)assert.ok(decisions.some(d=>d.failure==='dock_tag_not_found'));
    if(hideTag)assert.ok(decisions.every(d=>!d.aim));
    if(marked && !hideTag){
      assert.ok(decisions.some(d=>d.fresh && d.marker?.paired));
      const turns=decisions.filter(d=>d.stage==='spinning_180' && d.next==='backing_in');
      assert.ok(turns.length>0);
      for(const {aim} of turns){
        assert.ok(aim && aim.forward_mm<0 && Math.abs(aim.turn_remaining_rad)<0.047);
        assert.ok(['paired','stripe'].includes(aim.source));
        assert.equal(typeof aim.rail_midpoint,'boolean');
        const delta=Math.atan2(-aim.left_mm,-aim.forward_mm)-aim.turn_remaining_rad;
        assert.ok(Math.abs(delta)<0.0001,'settled target must agree with actual turn');
      }
    }
  }
  log('Compared',motors.length,'wheel commands,',samples.size,'packets and',decisions.length,'decisions');
}
function saveTrace(trace){
  writeFileSync(traceFile,JSON.stringify(trace),{flag:'wx',mode:0o600});
}
try {
  try {
    await test();
  } catch(err) {
    // A failure during the drive is the case we most need to inspect.
    // A second failure exporting diagnostics must not hide the first.
    if(traceFile){
      try {
        const trace=await readTrace();
        if(trace)saveTrace(trace);
      } catch(exportError){log('Trace export failed',exportError.message)}
    }
    throw err;
  }
  if(checkTrace){
    const trace=await readTrace();
    if(traceFile && trace)saveTrace(trace);
    if(!block)verifyTrace(trace);
  }
} finally {
  clearInterval(tick);ws?.close();camera.stdin.end();
  for (const p of [camera,brain]) {
    if(!p.pid || p.signalCode || p.exitCode!==null)continue;
    const done=once(p,'exit');
    p.kill('SIGTERM');
    const kill=setTimeout(()=>p.kill('SIGKILL'),2000);
    await done;clearTimeout(kill);
  }
  rmSync(root,{recursive:true,force:true});
}
