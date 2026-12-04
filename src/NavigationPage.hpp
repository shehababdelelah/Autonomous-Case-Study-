#pragma once
#include <Arduino.h>
// Test page, in nine sections. It reads /api/status and sends /api/start, /api/stop,
// /api/gps and /api/restart. The mission page is a separate file (MissionPage.hpp).
static const char kNavigationPage[] PROGMEM = R"RV8NAV(
<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Rover 8</title>
<style>
:root{--bg:#f4f6f8;--card:#fff;--ink:#17202a;--muted:#5b6876;--line:#d9e0e6;
 --ok:#17803d;--okbg:#e4f5ea;--wait:#935f00;--waitbg:#fdf1d7;--bad:#b3261e;--badbg:#fce8e6;
 --idle:#34506b;--idlebg:#e6edf4}
@media(prefers-color-scheme:dark){:root{--bg:#10161c;--card:#1a232c;--ink:#eef3f7;--muted:#a3b1be;
 --line:#2e3b47;--ok:#6fdc97;--okbg:#17382a;--wait:#f5c469;--waitbg:#3a2e12;--bad:#ff9d94;
 --badbg:#43201d;--idle:#a9c7e3;--idlebg:#22313f}}
*{box-sizing:border-box}
[hidden]{display:none!important}
body{margin:0;background:var(--bg);color:var(--ink);font:17px/1.45 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif}
main{max-width:480px;margin:0 auto;padding:16px}
header{display:flex;justify-content:space-between;align-items:center;margin-bottom:12px}
h1{font-size:22px;margin:0}
h2{font-size:15px;margin:0 0 8px;color:var(--muted);font-weight:600}
.tag{font-size:14px;color:var(--muted)}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:14px;margin-top:12px}
#status{border-width:2px;margin-top:0}
#title{font-size:30px;line-height:1.15;font-weight:800;margin:0 0 6px}
#why{margin:0;font-size:18px}
.ok{background:var(--okbg);border-color:var(--ok)}.ok #title{color:var(--ok)}
.wait{background:var(--waitbg);border-color:var(--wait)}.wait #title{color:var(--wait)}
.bad{background:var(--badbg);border-color:var(--bad)}.bad #title{color:var(--bad)}
.idle{background:var(--idlebg);border-color:var(--idle)}.idle #title{color:var(--idle)}
.buttons{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-top:8px}
button{font:inherit;font-weight:800;min-height:68px;border:0;border-radius:12px;color:#fff;cursor:pointer}
.start{background:#17803d}
.stop{background:#c62828}
button:disabled{background:#8a96a3;cursor:not-allowed}
#gps{background:#34506b;width:100%;min-height:56px;margin-top:10px}
#restart{background:#5b6876;width:100%;min-height:52px}
.group{width:100%;min-height:56px;margin-top:8px;background:#34506b;text-align:left;padding:0 14px}
.hint{margin:10px 0 0;color:var(--muted);font-size:15px}
.check{display:flex;align-items:center;gap:10px;margin-top:12px}
.check input{width:24px;height:24px}
.row{display:flex;justify-content:space-between;gap:12px;padding:7px 0;border-top:1px solid var(--line)}
.row:first-of-type{border-top:0}
.row span:first-child{color:var(--muted)}
.row span:last-child{font-weight:700;text-align:right}
.links{margin:12px 0 0;font-size:15px}
.yes{color:var(--ok)}.no{color:var(--bad)}
</style></head><body><main>
<header><h1>Rover 8</h1><span class="tag" id="link">Connecting</span></header>
<section class="card idle" id="status"><p id="title">Connecting</p><p id="why">Waiting for the box.</p></section>

<section class="card"><h2>1. Mission</h2>
 <div class="row"><span>Running now</span><span id="way">Nothing</span></div>
 <label class="check"><input type="checkbox" id="newK">Use the new way to wall K</label>
 <label class="check"><input type="checkbox" id="simple">Simple start</label>
 <p class="hint"><b>Simple start on:</b> step 1 is the old one, forward out of the door and then
  90 left. Put the rover down facing the door direction. <b>Off:</b> step 1 looks for the wall
  of B and turns until it is on the left, from any start direction.</p>
 <p class="hint"><b>Off:</b> at the small pillar turn 90 right, 1.5 m, turn 90 left, drive north
  to wall G, turn 90 right, then along wall K.<br>
  <b>On:</b> at the small pillar turn 45 right, one diagonal to the K building, turn 45 right,
  then along wall K. Two steps shorter.</p>
 <div class="buttons"><button class="start" id="start">Start</button><button class="stop" id="stop">STOP</button></div>
 <p class="links"><a href="/mission">Mission mode</a></p>
</section>

<section class="card"><h2>2. Test groups</h2>
 <p class="hint">Put the rover where the first step of the group starts, facing the way that step drives.
  A group is always saved as CSV.</p>
 <label class="check"><input type="checkbox" id="newGroup">Use the new way to wall K</label>
 <div id="groups"><p class="hint">Loading the groups...</p></div>
</section>

<section class="card"><h2>3. Checks</h2>
 <div class="row"><span>Rover link</span><span id="roverOk">-</span></div>
 <div class="row"><span>IMU</span><span id="imuOk">-</span></div>
 <div class="row"><span>LiDAR</span><span id="lidarOk">-</span></div>
 <div class="row"><span>GPS</span><span id="gpsCheck">-</span></div>
</section>

<section class="card"><h2>4. Route</h2>
 <div class="row"><span>Test group</span><span id="group">-</span></div>
 <div class="row"><span>Step</span><span id="step">-</span></div>
 <div class="row"><span>Pillars</span><span id="pillars">-</span></div>
 <div class="row"><span>Walls</span><span id="walls">-</span></div>
 <div class="row"><span>Panels</span><span id="panels">-</span></div>
 <div class="row"><span>Distance (estimate)</span><span id="distance">-</span></div>
</section>

<section class="card"><h2>5. LiDAR distance</h2>
 <div class="row"><span>Front</span><span id="front">-</span></div>
 <div class="row"><span>Right</span><span id="right">-</span></div>
 <div class="row"><span>Back</span><span id="back">-</span></div>
 <div class="row"><span>Left</span><span id="left">-</span></div>
</section>

<section class="card"><h2>6. Rover</h2>
 <div class="row"><span>Wheels left / right</span><span id="wheels">-</span></div>
 <div class="row"><span>Heading / target</span><span id="heading">-</span></div>
 <div class="row"><span>Pitch / roll</span><span id="tilt">-</span></div>
 <div class="row"><span>Battery</span><span id="battery">-</span></div>
</section>

<section class="card"><h2>7. GPS and time</h2>
 <div class="row"><span>Date and time</span><span id="clock">-</span></div>
 <div class="row"><span>Latitude</span><span id="lat">-</span></div>
 <div class="row"><span>Longitude</span><span id="lon">-</span></div>
 <div class="row"><span>Fix / satellites</span><span id="gpsFix">-</span></div>
 <button id="gps">GPS On / Off</button>
</section>

<section class="card"><h2>8. Log</h2>
 <label class="check"><input type="checkbox" id="record" checked>Save this run as CSV</label>
 <div class="row" style="margin-top:10px"><span>CSV of this run</span><span id="logging">-</span></div>
 <p class="links"><a href="/log.csv">Run (CSV)</a> &middot; <a href="/steps.csv">Step times (CSV)</a>
  &middot; <a href="/turns.csv">Turns (CSV)</a> &middot; <a href="/gps.csv">GPS (CSV)</a></p>
</section>

<section class="card"><h2>9. Box</h2>
 <div class="row"><span>Free memory</span><span id="freeKb">-</span></div>
 <button id="restart" style="margin-top:10px">Restart box</button>
</section>

<script>
'use strict';
const $=id=>document.getElementById(id);
const say=(id,text)=>{$(id).textContent=text;};
const cm=v=>v>0?v+' cm':'No reading';
function check(id,ok){say(id,ok?'OK':'NOT OK');$(id).className=ok?'yes':'no';}
let groups=[];
let gpsOn=false;
let canStart=false;
const groupText=g=>'Steps '+g.first+'-'+g.last+': '+g.name;
const newWay=()=>$('newGroup').checked?1:0;
const newK=()=>$('newK').checked?1:0;
const simple=()=>$('simple').checked?1:0;

async function loadGroups(){
 try{groups=await (await fetch('/api/groups',{cache:'no-store'})).json();}
 catch(e){setTimeout(loadGroups,2000);return;}
 $('groups').textContent='';
 groups.forEach((g,i)=>{
  const b=document.createElement('button');
  b.className='group';b.textContent=groupText(g);b.disabled=!canStart;
  b.onclick=()=>fetch('/api/start?log=1&group='+(i+1)+'&new='+newWay()+'&simple='+simple(),{method:'POST'});
  $('groups').appendChild(b);
 });
}
function view(s){
 if(s.blocked)return ['wait','OBSTACLE','Waiting until the path is clear.'];
 if(s.running)return ['ok','DRIVING',s.note&&s.note!=='Driving'?s.step+' - '+s.note:s.step];
 if(s.stepNumber===22)return ['ok','FINISHED','Check the real position with your eyes.'];
 if(s.stepNumber===23)return ['bad','STOPPED BY SAFETY',s.note];
 if(!s.roverOk)return ['bad','NO ROVER','The box cannot reach the rover.'];
 if(!s.imuOk)return ['wait','WAITING FOR THE IMU','The direction sensor is not ready.'];
 if(!s.lidarOk)return ['bad','NO LIDAR','No data from the LiDAR.'];
 return ['idle','READY',s.note];
}
function show(s){
 const v=view(s);
 $('status').className='card '+v[0];say('title',v[1]);say('why',v[2]);say('link','Connected to box');
 canStart=!s.running&&s.roverOk&&s.imuOk&&s.lidarOk;
 $('start').disabled=!canStart;
 $('record').disabled=s.running;$('newGroup').disabled=s.running;
 $('newK').disabled=s.running;$('simple').disabled=s.running;
 document.querySelectorAll('.group').forEach(b=>{b.disabled=!canStart;});
 // 1. Missions
 say('way',s.running?(s.newWay?'Running, new way to K':'Running, old way to K'):'Nothing');
 // 3. Checks
 check('roverOk',s.roverOk);check('imuOk',s.imuOk);check('lidarOk',s.lidarOk);
 gpsOn=s.gpsOn;
 say('gpsCheck',!gpsOn?'Off':(s.gpsFix?'Fix':'No fix yet'));
 $('gpsCheck').className=!gpsOn?'':(s.gpsFix?'yes':'no');
 // 4. Route
 say('group',s.group>0&&groups[s.group-1]?groupText(groups[s.group-1]):'Whole route');
 say('step',s.step);say('pillars',s.pillars+' of 5');say('walls',s.walls+' of 6');say('panels',s.panels);
 say('distance',s.distanceM.toFixed(2)+' m');
 // 5. LiDAR
 say('front',cm(s.frontCm));say('right',cm(s.rightCm));say('back',cm(s.backCm));say('left',cm(s.leftCm));
 // 6. Rover
 say('wheels',s.left.toFixed(2)+' / '+s.right.toFixed(2));
 say('heading',s.headingDeg.toFixed(1)+' / '+s.targetDeg.toFixed(1));
 say('tilt',s.pitchDeg.toFixed(1)+' / '+s.rollDeg.toFixed(1)+' deg');
 say('battery',s.voltage>0?s.voltage.toFixed(1)+' V':'-');
 // 7. GPS and time
 say('clock',s.clock);
 say('lat',s.gpsFix?s.latDeg.toFixed(6):'-');
 say('lon',s.gpsFix?s.lonDeg.toFixed(6):'-');
 say('gpsFix',!gpsOn?'GPS is off':(s.gpsFix?'fix':'no fix')+', '+s.satellites+' satellites'+
  (s.fixQuality==2?' (EGNOS)':''));
 // 8. Log
 say('logging',s.logging?'Saved':'Not saved (last saved CSV kept)');
 // 9. Box
 say('freeKb',s.freeKb+' kB');
}
function offline(){
 $('status').className='card bad';say('title','NO CONNECTION');
 say('why','Join Wi-Fi CAS-Box-08. A running test can continue.');
 say('link','Not connected');canStart=false;
 $('start').disabled=true;
}
async function poll(){
 const stop=new AbortController(),timer=setTimeout(()=>stop.abort(),1500);
 try{show(await (await fetch('/api/status',{signal:stop.signal,cache:'no-store'})).json());}
 catch(e){offline();}
 finally{clearTimeout(timer);setTimeout(poll,500);}
}
const startUrl=()=>'/api/start?group=0&new='+newK()+'&simple='+simple()+'&log='+($('record').checked?1:0);
try{$('record').checked=localStorage.getItem('record')!=='0';}catch(e){}
$('record').onchange=()=>{try{localStorage.setItem('record',$('record').checked?'1':'0');}catch(e){}};
$('start').onclick=()=>fetch(startUrl(),{method:'POST'});
$('stop').onclick=()=>fetch('/api/stop',{method:'POST'});
$('gps').onclick=()=>fetch('/api/gps?on='+(gpsOn?0:1),{method:'POST'});
$('restart').onclick=()=>{
 if(confirm('Restart the box? The rover stops and the run log (CSV) is deleted. Download it first.'))
  fetch('/api/restart',{method:'POST'});
};
loadGroups();
poll();
</script></main></body></html>
)RV8NAV";
