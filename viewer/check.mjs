// Run with node --test check.mjs. Does not start a simulation or ROS node.
import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync, existsSync } from 'node:fs';
import { parseCSV,gateState,mapScan,candidates,wrap,RAD,fields } from './geometry.js';

test('CSV field order, invalid samples and malformed input',()=>{
  const sample=Array(30).fill(0);
  sample[14]=1;sample[15]=15;
  const head=[...fields].reverse().join(',');
  const valid=sample.slice().reverse().join(',');
  assert.deepEqual(parseCSV([head,Array(30).fill(0).join(','),valid].join('\n')),[sample]);
  assert.throws(()=>parseCSV('x,y\n0,1'));
  assert.throws(()=>parseCSV(head+'\n'+valid+',\n'+valid.replace('15','3')));
});
test('VFH clear, blocked, shortened scan and fence',()=>{
  const empty=Array(72).fill(40), row=[-30,-50,0];
  assert.equal(candidates(row,empty).mask.filter(Boolean).length,37);
  const ahead=empty.slice();ahead[36]=6;
  const {mask}=candidates(row,ahead);
  assert.equal(mask[18],false);
  assert.equal(mask[0],true);
  assert.equal(mask[36],true);
  assert.equal(candidates(row,Array(72).fill(6)).depth,4.8);
  assert.equal(candidates([-12,-50,0],empty).mask[18],false);
});
const file=new URL('../exp_runs/FINAL/M2_FINAL_R03/log_tp.csv',import.meta.url);
test('R03 reference frames and LOS command', {skip:!existsSync(file)},()=>{
  const rows=parseCSV(readFileSync(file,'utf8'));
  let g;
  for(const r of rows){
    if(r[16]!==1)continue;
    g=gateState(r,g);
    if(r[15]===24){
      assert.equal(g.index,3);
      assert.equal(g.error.toFixed(2),'1.34');
      assert(Math.abs(wrap(g.los-r[17]))<1e-6);
    }
  }
  const docking=rows.find(r=>r[15]===113);
  assert.equal(docking[4].toFixed(3),'0.505');
  const avoid=rows.find(r=>r[15]===330);
  assert.equal(Math.round(wrap(avoid[17]-avoid[2])/RAD),20);
  assert.equal(avoid[27].toFixed(1),'86.6');
  const rays=mapScan(avoid);
  assert.equal(rays.length,72);
  assert.equal(candidates(avoid,rays).mask.filter(Boolean).length,6);
});

import {annotate,clearance,grade,pickBay,gates,gateInfo} from './geometry.js';
test('Hull rotation, contact thresholds, and unknown shape fallbacks',()=>{
  const r=Array(40).fill(0);
  r[12]=7;r[13]=-11;r[2]=Math.PI/2;
  assert(Math.abs(clearance(r,7,-11+2.53+.75+.4).d-.4)<1e-9);
  assert.equal(grade(.05),'접촉');assert.equal(grade(.051),'위험');assert.equal(grade(.6),'주의');assert.equal(grade(1),'여유');
  r[28]=3;r[29]=3;
  assert.equal(pickBay(r).index,1);
  r[30]=3;r[36]=6;assert.equal(pickBay(r).index,0);
  r[32]=3;r[35]=3;r[38]=2;assert.equal(pickBay(r).index,2);
  assert.equal(pickBay(r.slice(0,30)),null);
});
for (let n=1;n<=5;n++){
 const dir=new URL('../exp_runs/FINAL/M2_FINAL_R0'+n+'/',import.meta.url);
 const csv=new URL('log_tp.csv',dir),ev=new URL('collision_events.csv',dir);
 test('R0'+n+' gate near passes vs exp_collision and three orbit signs',{skip:!existsSync(csv)||!existsSync(ev)},()=>{
   const rows=parseCSV(readFileSync(csv,'utf8'));
   rows.forEach((r,i)=>annotate(r,rows[i-1]));
   const events=readFileSync(ev,'utf8').trim().split(/\r?\n/).slice(1).map(l=>l.split(',')).filter(q=>/^gate[1-6]_/.test(q[0])&&Number(q[7])===1);
   assert(events.length);
   for(const q of events){
     const row=rows.find(r=>Math.abs(r[15]-Number(q[6]))<1e-6);
     const [bn,be]=gates[Number(q[0][4])-1];
     const d=clearance(row,bn,be+(q[0].endsWith('red')?4.5:-4.5)).d;
     assert(Math.abs(d-Number(q[5]))<1e-8);
   }
   const min=rows.filter(r=>r.gate).at(-1).gate.min;
   assert.equal(grade(min.d)==='접촉',n===2);
   assert(Math.abs(min.d-Math.min(...events.map(q=>Number(q[5]))))<1e-8);
   for(const i of [0,1,2]){
     const sweep=rows.filter(r=>r[16]===13&&r.orbit.i===i);
     assert(sweep.length>0);
     assert.equal(sweep.at(-1).orbit.dir,i===2?-1:1);
     assert(sweep.at(-1).orbit.turn>1);
   }
 });
}

test('all search buoys are visible in the replay VFH scan',()=>{
  for(const [n,e] of [[28,-31],[23,-57],[7,-42]]){
    const row=[n-6,e,0],scan=mapScan(row);
    assert.ok(Math.abs(scan[36]-5.4)<1e-6);
    assert.equal(candidates(row,scan).mask[18],false);
  }
});
