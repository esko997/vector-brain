// Run with node scripts/test-cockpit-battery.mjs. No live API access.
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {runInNewContext} from 'node:vm';
const page = readFileSync(new URL('../crates/vector-brain/src/cockpit.html', import.meta.url), 'utf8');
const fn = page.slice(page.indexOf('function showBattery('), page.indexOf('async function pollStatus()'));
const nodes = new Map();
const getElementById = id => {
  if (!nodes.has(id)) nodes.set(id, {style: {}, parentElement: {}});
  return nodes.get(id);
};
const show = runInNewContext(fn + '\nshowBattery', {document:{getElementById}});
const t = {battery_volts:4.069, charger_volts:5.001, on_charger:true};
const b = {volts:4.069, percent:95, est_runtime_mins:38, reading:'charging', warning:null};
const value = getElementById('stBatt');
const label = getElementById('stBattEta');
const bar = getElementById('stBattBar');
const dock = getElementById('stChg');
show(b, t, true);
assert.equal(bar.style.width, '95%');
assert.match(dock.textContent, /Charging/);
show({...b,reading:'full_float'},t,true);
assert.equal(value.textContent,'Full');
assert.doesNotMatch(dock.textContent,/Charging/);
show({...b,reading:'external'},t,true);
assert.notEqual(value.textContent,'Full');
assert.equal(bar.parentElement.hidden,true);
t.on_charger = false;
for (const source of [undefined,{...b,reading:undefined},{...b,reading:'held'}]) {
  show(source,t,true);
  assert.equal(value.textContent, 'Last 4.07 V');
  assert.equal(label.textContent, 'HELD');
  assert.equal(bar.parentElement.hidden,true);
  assert.equal(dock.textContent,'Off dock');
}
show({...b,reading:'held',warning:'low'},t,true);
assert.equal(value.textContent,'Low battery');
assert.equal(label.textContent,'ALERT');
show(b,t,false);
assert.equal(value.textContent,'—');
assert.equal(bar.style.width,'0%');
assert.equal(dock.textContent,'—');
console.log('Passed cockpit battery state transitions');

const recharge = runInNewContext(fn + '\nshowRecharge', {document:{getElementById}});
const line = getElementById('chargeProgress');
const status = {
  robot:{connected:true}, telemetry:{on_charger:true},
  schedule:{enabled:true,short_survey:true}, battery:{reading:'full_float'}
};
recharge(status);
assert.equal(line.hidden,false);
assert.match(line.textContent,/Waiting for measured charge/);
status.charge_progress = {phase:'high',high_s:185,high_required_s:285};
recharge(status);
assert.match(line.textContent,/185 s of 285 s/);
status.charge_progress = {phase:'settling',since_cutoff_s:9,settle_required_s:30};
recharge(status);
assert.match(line.textContent,/9 of 30 s/);
status.charge_progress = {phase:'observed',remaining_s:1275,expires_before_interval:true};
recharge(status);
assert.match(line.textContent,/1275 s/);
assert.match(line.textContent,/expires before the next scheduled interval/);
for (const patch of [{battery:{warning:'overheat'}},{robot:{connected:false}},
    {schedule:{enabled:false}},{telemetry:{on_charger:false}}]) {
  recharge({...status,...patch});
  assert.equal(line.hidden,true);
  assert.equal(line.textContent,'');
}
console.log('Charge observation states and expiration notices passed.');
