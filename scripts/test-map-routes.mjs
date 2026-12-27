// End-to-end smoke test for the binary with a private loopback socket,
// synthetic telemetry and an empty floor. Never takes a host URL.
import assert from 'node:assert/strict';
import {mkdtempSync,writeFileSync,rmSync,readFileSync} from 'node:fs';
import {tmpdir} from 'node:os';
import {join,resolve} from 'node:path';
import {createServer} from 'node:net';
import {spawn} from 'node:child_process';
import {once} from 'node:events';
import {setTimeout as pause} from 'node:timers/promises';
import {randomInt} from 'node:crypto';

if (!process.argv[2]||typeof WebSocket==='undefined')
  throw Error('Run node 22+ scripts/test-map-routes.mjs <path to vector-brain>');
const exe=resolve(process.argv[2]);
const dir=mkdtempSync(join(tmpdir(),'vector-map-'));
const epoch=randomInt(2,1_900_000_000);
const pose={x_mm:0,y_mm:0,yaw_rad:0};
writeFileSync(join(dir,'spatial_map.json'),JSON.stringify({epoch,pose,charger_pose:pose,grid:Array(160000).fill(-100)}));
writeFileSync(join(dir,'walkthrough.json'),JSON.stringify([
  {id:'dock',label:'Dock',x:.1,y:.3,kind:'dock',at_s:1},
  {id:'door',label:'Door',x:.8,y:.5,kind:'place',at_s:5},
  {id:'edge',label:'Step',x:.8,y:.9,kind:'hazard',at_s:10}
]));
const server=createServer();server.listen(0,'127.0.0.1');
await once(server,'listening');
const bind='127.0.0.1:'+server.address().port;
const base='http://'+bind;
await new Promise(resolve=>server.close(resolve));
const env={HOME:dir,VECTOR_BIND:bind,VECTOR_DATA_DIR:dir,VECTOR_CONFIG:join(dir,'no-config'),
  VECTOR_QUIET_START:'0',VECTOR_QUIET_END:'0',TOKIO_WORKER_THREADS:'2',RUST_LOG:'warn'};
let brain,body,source,timer;
const motorLog=[];
async function api(path,data){
 const r=await fetch(base+'/api/'+path,{redirect:'error',signal:AbortSignal.timeout(1800),
  ...(data?{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)}:{})});
 assert.ok(r.ok,String(r.status));return r.json()
}
const journal=()=>api('journal');
async function until(description,test,timeout=3500){
 const end=Date.now()+timeout;
 while(Date.now()<end){
  const found=await test();
  if(found)return found;
  await pause(40);
 }
 throw Error('Timeout waiting for '+description)
}
async function boot(){
 brain=spawn(exe,[],{env,cwd:dir,stdio:['ignore','ignore','inherit']});
 await until('private brain',async()=>{
  assert.equal(brain.exitCode,null);
  const j=await journal().catch(()=>null);
  if(!j)return false;
  assert.equal(j.epoch,epoch);
  return true;
 });
}
async function finish(){
 clearInterval(timer);body?.close();
 if(brain&&brain.exitCode===null&&brain.signalCode===null){
  const ended=once(brain,'exit');brain.kill('SIGTERM');
  const kill=setTimeout(()=>brain.kill('SIGKILL'),2200);
  await ended;clearTimeout(kill);
 }
}
const jpg=Buffer.from('/9j/4AAQSkZJRgABAgAAAQABAAD//gAQTGF2YzYzLjI0LjEwMAD/2wBDAAgEBAQEBAUFBQUFBQYGBgYGBgYGBgYGBgYHBwcICAgHBwcGBgcHCAgICAkJCQgICAgJCQoKCgwMCwsODg4RERT/xABKAAEAAAAAAAAAAAAAAAAAAAAAAQEAAAAAAAAAAAAAAAAAAAAAEAEAAAAAAAAAAAAAAAAAAAAAEQEAAAAAAAAAAAAAAAAAAAAA/8AAEQgA8AFAAwEiAAIRAAMRAP/aAAwDAQACEQMRAD8AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA/9k=','base64'); // synthetic, 320 x 240 solid grey
const send=event=>body.send(Buffer.concat([Buffer.from([1]),Buffer.from(JSON.stringify(event))]));
let sendCamera=true,sendSamples=true,integrate=false,driveUntil=0;
function integrateMotion() {
 // Coarse 50 ms differential-drive plant. No simulated power after
 // departure. This check is deliberately independent of docking.
 const [l,r]=source.encoders;
 const cmd=motorLog.at(-1);
 let left=0,right=0;
 if(cmd&&Date.now()<=driveUntil&&moving(cmd)){
  left=cmd.left*200;right=cmd.right*200;
 }
 l.pos+=Math.round(left*.05/.1269);
 r.pos-=Math.round(right*.05/.1269);
 source.imu.gyro_dps[0]=-(right-left)/84*180/Math.PI;
 if(l.pos>20){source.on_charger=false;source.battery_flags=0;source.charger_volts=0}
}
async function connect(){
 body=new WebSocket('ws://'+bind+'/ws/body');
 body.binaryType='arraybuffer';
 body.onmessage=event=>{
  const b=Buffer.from(event.data);
  if(b[0]!==16)return;
  const cmd=JSON.parse(b.subarray(1));
  if(['set_motors','emergency_stop'].includes(cmd.type)){
   motorLog.push(cmd);driveUntil=Date.now()+(cmd.ttl_ms||0)
  }
 };
 await once(body,'open');
 send({type:'hello',esn:'sim',hw_version:2,lcd_width:184,lcd_height:96,os_version:'test'});
 source={type:'telemetry',seq:0,encoders:Array.from({length:4},()=>({pos:0,delta:0,timestamp:0})),
  cliffs:[480,490,510,510],battery_volts:4.03,charger_volts:5.02,on_charger:true,battery_flags:3,
  body_temp_c:32,touch_raw:0,touched:false,button_pressed:false,
  prox:{ambient:40,raw_range_mm:0,sigma_mm:0,signal_rate_mcps:0,spad_count:182},
  imu:{accel_g:[-1,0,0],gyro_dps:[0,0,0]},safety_trip:'none',emotion:'happy',cam_luma:90,flashlight:'off',
  cliff_gray_mask:0,cliff_mask:0};
 timer=setInterval(()=>{
  if(body.readyState!==WebSocket.OPEN)return;
  if(integrate)integrateMotion();
  if(sendSamples){source.seq++;source.timestamp_ms=Date.now();send(source)}
  if(sendCamera&&source.seq%3===0)body.send(Buffer.concat([Buffer.from([3]),jpg]))
 },50);
 await until('anchored pose and fresh vision',async()=>!(await journal()).live.blocked,4700)
}
const moving=c=>c.type==='set_motors'&&(c.left||c.right);
const play=id=>api('routes/start',{epoch,...id,confirm:true});
const stop=()=>api('routes/stop',{});
const route={epoch,name:'Window route',points:[{x_mm:360,y_mm:0}],return_home:false};
async function safeStop(){
 await until('exit from route',async()=>!(await journal()).active);
 await pause(100);
 const off=motorLog.length;
 assert.ok(!moving(motorLog[off-1]),'last command must brake');
 await pause(320);
 assert.ok(motorLog.slice(off).every(c=>!moving(c)),'motion resumed after stop')
}

try{
 await boot();
 assert.equal((await api('map')).epoch,epoch);
 assert.equal((await api('capabilities')).features.map_routes,true);
 assert.equal((await api('capabilities')).features.range_survey,true);
 assert.equal((await api('survey?window=bad')).ok,false);
 for(const window of ['all','24h','7d']){
  const r=await api('survey?window='+window);
  assert.equal(r.epoch,epoch);assert.equal(r.window,window);
  assert.deepEqual(r.survey.trips,[]);
 }
 assert.equal((await journal()).landmarks.length,3);
 assert.equal((await api('journal?window=bad')).ok,false);
 assert.equal((await api('routes/save',{...route,epoch:epoch+1})).ok,false);
 assert.equal((await api('routes/save',{...route,points:[]})).ok,false);
 const target={epoch,x_mm:360,y_mm:0};
 assert.equal((await api('goto',target)).ok,false,'offline Go To');
 const first=await api('routes/save',route);assert.equal(first.ok,true);
 const old={id:first.route.id,revision:first.route.revision};
 const second=await api('routes/save',{...route,...old});
 const id={id:second.route.id,revision:second.route.revision};
 assert.equal(id.revision,old.revision+1);
 assert.equal((await api('routes/save',{...route,...old})).ok,false);
 assert.equal((await api('routes/delete',{epoch,...old})).ok,false);
 assert.equal((await play(id)).ok,false);
 assert.equal((await api('journal/anchor',{epoch,id:'edge',x_mm:380,y_mm:60})).ok,true);
 await finish();await boot();
 assert.equal((await journal()).routes[0].revision,id.revision);
 await connect();
 assert.equal((await api('map')).goto_blocked,null);
 assert.match((await api('goto',target)).error,/hazard/);
 assert.match((await api('routes/preview',route)).error,/hazard/);
 assert.equal((await play(id)).ok,false);
 assert.equal((await api('journal/anchor',{epoch,id:'edge',x_mm:null,y_mm:null})).ok,true);
 for (const bad of [{},{epoch,x_mm:37},{...target,y_mm:'0'},{...target,x_mm:1e30},
     {...target,epoch:epoch+1},{...target,epoch:null},{...target,place:'dock'},{place:' '},{place:'nowhere'}]) {
  assert.equal((await api('goto',bad)).ok,false,JSON.stringify(bad));
 }
 assert.ok(['idle','charging'].includes((await journal()).live.mode));
 const path=await api('routes/preview',{...route,return_home:true});
 assert.equal(path.ok,true,JSON.stringify(path));
 assert.deepEqual(path.path.map(v=>v.x_mm),[0,210,360,210]);
 assert.equal((await api('routes/start',{epoch,...id})).ok,false);
 assert.equal((await play(old)).ok,false);
 assert.ok(!motorLog.some(moving));
 async function start(){
  const offset=motorLog.length,res=await play(id);
  assert.equal(res.ok,true,JSON.stringify(res));
  await until('first motor packet',()=>motorLog.slice(offset).some(moving));
  const cmd=motorLog.slice(offset).find(moving);
  assert.ok(cmd.ttl_ms<=165&&cmd.left>0&&cmd.right>0);
 }
 await start();
 assert.match((await api('map')).goto_blocked,/activity/);
 assert.equal((await api('goto',target)).ok,false);
 assert.equal((await journal()).live.mode,'following_route');
 assert.equal((await api('routes/delete',{epoch,...id})).ok,false);
 await stop();await safeStop();
 await start();source.cliff_mask=1;await safeStop();source.cliff_mask=0;
 await pause(160);
 await start();source.button_pressed=true;await safeStop();
 send({type:'button_press',timestamp_ms:Date.now(),long_press:false});source.button_pressed=false;
 await pause(310);
 assert.equal((await journal()).live.mode,'idle','button release must not start roaming');
 await start();sendCamera=false;await safeStop();sendCamera=true;
 await until('camera restoration',async()=>!(await journal()).live.blocked);
 await start();sendSamples=false;await safeStop();sendSamples=true;
 await until('telemetry restoration',async()=>!(await journal()).live.blocked,4600);
 await start();
 // Closing the wire prevents even a brake packet. The body owns the
 // motor TTL. Ensure the server cancels the mission and never re-arms
 // the new connection even when it reports clean telemetry again.
 clearInterval(timer);body.close();
 await until('disconnect cancellation',async()=>{
  const j=await journal();return !j.active&&!j.live.connected
 });
 assert.ok(motorLog.filter(moving).every(c=>c.ttl_ms>0&&c.ttl_ms<=165));
 const off=motorLog.length;
 await connect();
 assert.equal((await journal()).active,null);
 assert.ok(!motorLog.slice(off).some(moving));
 // Run two physical legs, including a turn, with no synthetic
 // teleport or arrival signal. Every progress update comes from wheel
 // and IMU samples through the actual body connection.
 const follow=await api('routes/save',{...route,...id,points:[...route.points,{x_mm:360,y_mm:140}]});
 assert.equal(follow.ok,true);
 const current={id:id.id,revision:follow.route.revision};
 integrate=true;
 const go=await play(current);assert.equal(go.ok,true,JSON.stringify(go));
 await until('two waypoint arrival',async()=>!(await journal()).active,17500);
 await safeStop();
 const end=await journal();
 assert.equal(end.events.at(-1).kind,'route_complete',JSON.stringify(end.events.slice(-4)));
 const after=(await api('map')).pose;
 assert.ok(Math.hypot(after.x_mm-360,after.y_mm-140)<25,JSON.stringify(after));
 assert.ok(end.stats.travel_mm>390&&end.stats.travel_mm<540,end.stats.travel_mm);
 assert.equal((await api('routes/delete',{epoch,...current})).ok,true);
 assert.equal((await journal()).routes.length,0);
 const metrics=await (await fetch(base+'/metrics')).text();
 assert.match(metrics,/vector_route_active 0/);
 assert.doesNotMatch(metrics,/Window route|Door|sim\b/);
 await until('settled after route',async()=>!(await journal()).live.blocked);
 integrate=false;
 const accepted=await api('goto',target);
 assert.equal(accepted.ok,true,JSON.stringify(accepted));
 assert.ok(accepted.waypoints>0);
 assert.equal((await api('goto',{place:'dock'})).ok,false);
 await api('mode',{mode:'idle'});
 await api('mode',{mode:'visual_docking'});
 assert.equal((await api('goto',target)).ok,false);
 assert.equal((await journal()).live.mode,'visual_docking');
 await api('mode',{mode:'idle'});
 console.log('Passed isolated HTTP, WebSocket, editor, epochs, persistence, route start, Stop, cliff, camera, telemetry and disconnect tests.');
}finally{await finish();rmSync(dir,{recursive:true,force:true})}
