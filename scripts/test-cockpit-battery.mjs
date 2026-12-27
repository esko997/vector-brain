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
