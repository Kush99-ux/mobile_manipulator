// =====================================================================
//  dashboard.h — complete HTML/CSS/JavaScript control interface
//  Served by NodeMCU_ESP8266.ino at http://192.168.4.1/
//  Stored in flash (PROGMEM); no external files, fonts or CDNs needed,
//  because the phone has no internet while on the Robot_Control network.
// =====================================================================
#pragma once
#include <pgmspace.h>

const char DASHBOARD_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="theme-color" content="#0a0e14">
<meta name="apple-mobile-web-app-capable" content="yes">
<title>Robotic Manipulator</title>
<style>
:root{--bg:#0a0e14;--panel:#111821;--panel2:#16202c;--line:#223041;--text:#e6edf3;--mute:#8b9bb0;--acc:#22d3ee;--ok:#22c55e;--warn:#f59e0b;--bad:#ef4444;--r:14px}
*{box-sizing:border-box;margin:0;padding:0}
html,body{background:var(--bg);color:var(--text);font:15px/1.4 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;-webkit-text-size-adjust:100%}
body{min-height:100vh;padding-bottom:calc(16px + env(safe-area-inset-bottom))}
button{font:inherit;color:inherit;border:0;background:none;cursor:pointer;-webkit-tap-highlight-color:transparent;-webkit-user-select:none;user-select:none;-webkit-touch-callout:none;touch-action:manipulation}
button:disabled{opacity:.35;cursor:not-allowed}
header{position:sticky;top:0;z-index:20;display:flex;align-items:center;gap:10px 14px;padding:10px 16px;padding-top:calc(10px + env(safe-area-inset-top));background:rgba(10,14,20,.94);-webkit-backdrop-filter:blur(8px);backdrop-filter:blur(8px);border-bottom:1px solid var(--line);flex-wrap:wrap}
.brand{flex:1;min-width:0}
.brand h1{font-size:16px;letter-spacing:.14em;font-weight:800;white-space:nowrap}
.brand h1 span{color:var(--acc)}
.brand p{font-size:12px;color:var(--mute)}
.pills{display:flex;gap:6px;flex-wrap:wrap;order:3;width:100%}
@media(min-width:760px){.pills{order:0;width:auto}}
.pill{display:flex;align-items:center;gap:6px;padding:5px 10px;border:1px solid var(--line);border-radius:99px;font-size:12px;color:var(--mute);background:var(--panel)}
.dot{width:8px;height:8px;border-radius:50%;background:#475569;flex:none}
.pill.ok .dot{background:var(--ok);box-shadow:0 0 8px var(--ok)}
.pill.bad .dot{background:var(--bad);box-shadow:0 0 8px var(--bad)}
.pill.warn .dot{background:var(--warn)}
.estop{background:radial-gradient(circle at 50% 35%,#ff5a5a,#b91c1c);color:#fff;font-weight:900;letter-spacing:.08em;padding:0 18px;border-radius:12px;box-shadow:0 0 0 3px #7f1d1d,0 6px 18px rgba(239,68,68,.35);min-height:50px;font-size:15px}
.estop:active{transform:scale(.96)}
.banner{display:none;margin:12px 16px 0;padding:12px 14px;border-radius:var(--r);background:repeating-linear-gradient(45deg,#3b0d0d,#3b0d0d 12px,#2a0909 12px,#2a0909 24px);border:1px solid #7f1d1d;align-items:center;gap:12px;flex-wrap:wrap}
.banner.show{display:flex}
.banner div{flex:1;min-width:200px}
.banner b{color:#fca5a5;letter-spacing:.06em}
.banner small{display:block;color:#fecaca;opacity:.85}
.hold{position:relative;overflow:hidden;padding:0 18px;min-height:46px;border-radius:10px;background:#1f2937;border:1px solid #64748b;font-weight:800;letter-spacing:.06em;touch-action:none}
.hold i{position:absolute;left:0;top:0;bottom:0;width:0;background:rgba(34,197,94,.45)}
.hold span{position:relative}
main{display:grid;gap:14px;padding:14px 16px;grid-template-columns:minmax(0,1fr);max-width:1240px;margin:0 auto}
@media(min-width:960px){main{grid-template-columns:380px minmax(0,1fr)}#sys{grid-column:1/-1}}
.card{background:linear-gradient(180deg,var(--panel),#0e151d);border:1px solid var(--line);border-radius:var(--r);padding:14px;min-width:0}
.ch{display:flex;align-items:center;justify-content:space-between;gap:8px;margin-bottom:12px;flex-wrap:wrap}
.ch h2{font-size:12px;letter-spacing:.18em;color:var(--mute);font-weight:800}
.acts{display:flex;gap:8px;align-items:center}
.tag{font:700 12px ui-monospace,Menlo,Consolas,monospace;padding:4px 8px;border-radius:6px;background:var(--panel2);border:1px solid var(--line);white-space:nowrap}
.tag.live{color:var(--acc);border-color:#155e75}
.tag.bad{color:#fca5a5;border-color:#7f1d1d}
.dpad{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;max-width:330px;margin:0 auto}
.dbtn{aspect-ratio:1/1;border-radius:18px;background:linear-gradient(180deg,#1b2633,#131c26);border:1px solid #2a3a4d;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:4px;font-weight:800;font-size:11px;letter-spacing:.08em;color:#cbd5e1;box-shadow:inset 0 1px 0 rgba(255,255,255,.06),0 4px 10px rgba(0,0,0,.4);touch-action:none;min-height:80px}
.dbtn svg{width:40%;height:40%;fill:none;stroke:currentColor;stroke-width:3;stroke-linecap:round;stroke-linejoin:round}
.dbtn.active{background:linear-gradient(180deg,#0e7490,#155e75);border-color:var(--acc);color:#fff;box-shadow:0 0 0 2px rgba(34,211,238,.35),0 0 26px rgba(34,211,238,.35)}
.dbtn.stop{background:linear-gradient(180deg,#3a1518,#2a0f12);border-color:#7f1d1d;color:#fca5a5}
.dbtn.stop svg{fill:currentColor;stroke:none}
.locked .dbtn:not(.stop){opacity:.3}
.hint{margin:12px 0 0;text-align:center;font-size:12px;color:var(--mute)}
.wide{display:block;width:100%;margin-top:12px;min-height:48px;border-radius:12px;background:#1a1f27;border:1px solid #7f1d1d;color:#fca5a5;font-weight:800;letter-spacing:.1em}
.sbtn{min-height:40px;padding:0 14px;border-radius:10px;background:#0f2a33;border:1px solid #155e75;color:var(--acc);font-weight:800;letter-spacing:.08em;font-size:12px}
.joints{display:grid;gap:10px;grid-template-columns:minmax(0,1fr)}
@media(min-width:640px){.joints{grid-template-columns:repeat(2,minmax(0,1fr))}}
.joint{background:var(--panel2);border:1px solid var(--line);border-radius:12px;padding:12px;min-width:0}
.jh{display:flex;justify-content:space-between;align-items:baseline}
.jn{font-weight:800;letter-spacing:.1em;font-size:13px}
.jv{font:800 24px ui-monospace,Menlo,Consolas,monospace;color:var(--acc)}
.jv small{font-size:14px;color:var(--mute)}
.jrow{display:flex;align-items:center;gap:8px;margin:6px 0}
.nud{width:44px;height:44px;border-radius:10px;background:#0f1720;border:1px solid var(--line);font-size:22px;flex:none;line-height:1}
.jf{display:flex;justify-content:space-between;align-items:center;gap:8px;font-size:12px;color:var(--mute);flex-wrap:wrap}
.jf b{color:var(--text);font-family:ui-monospace,Menlo,Consolas,monospace}
.hbtn{min-height:34px;padding:0 10px;border-radius:8px;background:#0f1720;border:1px solid var(--line);font-size:11px;font-weight:800;letter-spacing:.08em;color:var(--mute)}
input[type=range]{-webkit-appearance:none;appearance:none;flex:1;min-width:0;height:44px;background:transparent;--p:50%}
input[type=range]:focus{outline:none}
input[type=range]::-webkit-slider-runnable-track{height:8px;border-radius:8px;background:linear-gradient(90deg,var(--acc) var(--p),#253244 var(--p))}
input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:28px;height:28px;margin-top:-10px;border-radius:50%;background:#e6edf3;border:5px solid var(--acc);box-shadow:0 2px 8px rgba(0,0,0,.6)}
input[type=range]::-moz-range-track{height:8px;border-radius:8px;background:#253244}
input[type=range]::-moz-range-progress{height:8px;border-radius:8px;background:var(--acc)}
input[type=range]::-moz-range-thumb{width:20px;height:20px;border-radius:50%;background:#e6edf3;border:5px solid var(--acc)}
input[type=range]:disabled{opacity:.35}
.kv{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:8px}
@media(min-width:760px){.kv{grid-template-columns:repeat(6,minmax(0,1fr))}}
.kv div{background:var(--panel2);border:1px solid var(--line);border-radius:10px;padding:8px 10px;min-width:0}
.kv small{display:block;font-size:11px;color:var(--mute);letter-spacing:.06em}
.kv b{display:block;font-size:13px;overflow:hidden;text-overflow:ellipsis;white-space:nowrap}
.kv .span2{grid-column:span 2}
.log{list-style:none;margin-top:10px;font:12px ui-monospace,Menlo,Consolas,monospace;color:var(--mute);max-height:160px;overflow:auto}
.log li{padding:4px 0;border-bottom:1px dashed var(--line)}
.log li.bad{color:#fca5a5}.log li.ok{color:#86efac}
#toast{position:fixed;left:50%;bottom:calc(18px + env(safe-area-inset-bottom));transform:translateX(-50%) translateY(20px);opacity:0;transition:.2s;background:#111827;border:1px solid var(--line);padding:10px 14px;border-radius:10px;font-size:13px;z-index:50;max-width:calc(100% - 32px);pointer-events:none}
#toast.show{opacity:1;transform:translateX(-50%) translateY(0)}
#toast.bad{border-color:#7f1d1d;color:#fecaca}
.offline main{filter:saturate(.4)}
</style>
</head>
<body class="locked">
<header>
  <div class="brand"><h1>ROBOTIC <span>MANIPULATOR</span></h1><p>Mobile manipulator &middot; manual control</p></div>
  <div class="pills">
    <div class="pill" id="pWifi"><span class="dot"></span><span>Wi-Fi</span></div>
    <div class="pill" id="pCar"><span class="dot"></span><span>Car</span></div>
    <div class="pill" id="pArm"><span class="dot"></span><span>Arm</span></div>
  </div>
  <button class="estop" id="estopBtn" aria-label="Emergency stop">E-STOP</button>
</header>

<div class="banner show" id="banner">
  <div><b id="banTitle">SYSTEM LOCKED</b><small id="banText">Connecting to robot&hellip;</small></div>
  <button class="hold" id="resetBtn"><i id="resetFill"></i><span>HOLD TO RESET</span></button>
</div>

<main>
  <section class="card" id="carCard">
    <div class="ch"><h2>DRIVE</h2><span class="tag" id="motion">STOPPED</span></div>
    <div class="dpad">
      <span></span>
      <button class="dbtn" data-d="F"><svg viewBox="0 0 24 24"><path d="M5 15l7-7 7 7"/></svg>FORWARD</button>
      <span></span>
      <button class="dbtn" data-d="L"><svg viewBox="0 0 24 24"><path d="M15 5l-7 7 7 7"/></svg>LEFT</button>
      <button class="dbtn stop" id="stopBtn"><svg viewBox="0 0 24 24"><rect x="6" y="6" width="12" height="12" rx="2"/></svg>STOP</button>
      <button class="dbtn" data-d="R"><svg viewBox="0 0 24 24"><path d="M9 5l7 7-7 7"/></svg>RIGHT</button>
      <span></span>
      <button class="dbtn" data-d="B"><svg viewBox="0 0 24 24"><path d="M5 9l7 7 7-7"/></svg>BACKWARD</button>
      <span></span>
    </div>
    <p class="hint">Press and hold to move &middot; release to stop<br>Keyboard: W A S D / arrows &middot; Space = stop &middot; Esc = E-STOP</p>
    <button class="wide" id="stopAll">STOP ALL MOTORS</button>
  </section>

  <section class="card" id="armCard">
    <div class="ch"><h2>ROBOTIC ARM</h2><div class="acts"><span class="tag" id="armState">&mdash;</span><button class="sbtn" id="homeAll">HOME ALL</button></div></div>
    <div class="joints" id="joints"></div>
  </section>

  <section class="card" id="sys">
    <div class="ch"><h2>SYSTEM</h2><span class="tag live">MODE: MANUAL</span></div>
    <div class="kv">
      <div class="span2"><small>STATUS</small><b id="sysMsg">Connecting&hellip;</b></div>
      <div><small>UPTIME</small><b id="kUp">&ndash;</b></div>
      <div><small>CLIENTS</small><b id="kCl">&ndash;</b></div>
      <div><small>I&sup2;C ERRORS</small><b id="kIe">&ndash;</b></div>
      <div><small>LATENCY</small><b id="kLat">&ndash;</b></div>
      <div class="span2"><small>CAR CONTROLLER (0x08)</small><b id="kCar">&ndash;</b></div>
      <div class="span2"><small>ARM CONTROLLER (0x09)</small><b id="kArm">&ndash;</b></div>
      <div class="span2"><small>LAST EVENT</small><b id="kEv">&ndash;</b></div>
    </div>
    <ul class="log" id="log"></ul>
  </section>
</main>
<div id="toast"></div>

<script>
(function(){
'use strict';
var $=function(id){return document.getElementById(id);};
var NAMES=['Base','Shoulder','Elbow','Wrist','Gripper'];
var DIRS={F:'FORWARD',B:'BACKWARD',L:'LEFT',R:'RIGHT',S:'STOPPED'};
var ARM_ERR=['','corrupted frame','bad joint','angle outside limits','locked by e-stop','unknown command','queue overflow'];
var st={link:false,fails:0,estop:true,carOn:false,armOn:false,armReady:false,lastEv:0,first:true,last:null,ready:false,reason:'Waiting for status'};
var seq=0;

/* ---------- helpers ---------- */
function api(path,method){
  var ctl=('AbortController' in window)?new AbortController():null;
  var t=setTimeout(function(){if(ctl)ctl.abort();},1500);
  var opt={method:method||'POST',cache:'no-store'};if(ctl)opt.signal=ctl.signal;
  return fetch(path,opt).then(function(r){
    return r.json().catch(function(){return {};}).then(function(j){j.http=r.status;return j;});
  }).then(function(j){clearTimeout(t);return j;},function(e){clearTimeout(t);throw e;});
}
var toastT=0;
function toast(msg,kind){var t=$('toast');t.textContent=msg;t.className='show '+(kind||'');clearTimeout(toastT);toastT=setTimeout(function(){t.className='';},2200);}
function log(msg,kind){var li=document.createElement('li');var d=new Date();
  li.textContent=d.toTimeString().slice(0,8)+'  '+msg;if(kind)li.className=kind;
  var l=$('log');l.insertBefore(li,l.firstChild);while(l.children.length>30)l.removeChild(l.lastChild);}
function pill(id,state,text){var p=$(id);p.className='pill '+state;p.lastChild.textContent=text;}
function clamp(v,a,b){return Math.max(a,Math.min(b,v));}
function fmtUp(s){var h=Math.floor(s/3600),m=Math.floor(s/60)%60,x=s%60;return (h?h+'h ':'')+m+'m '+x+'s';}

/* ---------- DRIVE (hold-to-move) ---------- */
var activeDir=null,activeBtn=null,activePtr=null,driveTimer=null,driveBusy=false,keyHeld=null;
function btnFor(d){return document.querySelector('.dbtn[data-d="'+d+'"]');}
function sendDrive(d){
  if(driveBusy)return;driveBusy=true;
  api('/api/drive?d='+d+'&q='+(++seq)).then(function(r){
    driveBusy=false;
    if(!r.ok&&activeDir===d){endDriveLocal();toast(r.err||'Drive rejected','bad');}
  },function(){driveBusy=false;});
}
function sendStop(){
  var q=++seq;
  api('/api/drive?d=S&q='+q).catch(function(){});
  setTimeout(function(){api('/api/drive?d=S&q='+q).catch(function(){});},120);
}
function startDrive(d,btn){
  if(activeDir)return false;               /* one direction at a time */
  if(!st.link){toast('Not connected to robot','bad');return false;}
  if(!st.ready){toast((st.estop?'E-STOP active — hold RESET to unlock':'Locked: '+st.reason),'bad');return false;}
  activeDir=d;activeBtn=btn;if(btn)btn.classList.add('active');
  $('motion').textContent=DIRS[d];$('motion').className='tag live';
  sendDrive(d);
  driveTimer=setInterval(function(){sendDrive(d);},150);
  return true;
}
function endDriveLocal(){
  if(driveTimer){clearInterval(driveTimer);driveTimer=null;}
  if(activeBtn)activeBtn.classList.remove('active');
  activeDir=null;activeBtn=null;activePtr=null;keyHeld=null;
}
function stopDrive(){var was=activeDir;endDriveLocal();if(was)sendStop();}

Array.prototype.forEach.call(document.querySelectorAll('.dbtn[data-d]'),function(btn){
  var d=btn.getAttribute('data-d');
  btn.addEventListener('pointerdown',function(e){
    e.preventDefault();
    if(activeDir)return;
    try{btn.setPointerCapture(e.pointerId);}catch(_){}
    if(startDrive(d,btn))activePtr=e.pointerId;
  });
  function up(e){if(activePtr!==null&&e.pointerId===activePtr)stopDrive();}
  btn.addEventListener('pointerup',up);
  btn.addEventListener('pointercancel',up);
  btn.addEventListener('lostpointercapture',up);
  btn.addEventListener('contextmenu',function(e){e.preventDefault();});
});
$('stopBtn').addEventListener('pointerdown',function(e){e.preventDefault();stopDrive();sendStop();});
$('stopBtn').addEventListener('click',function(){sendStop();});
$('stopAll').addEventListener('click',function(){stopDrive();api('/api/stop').then(function(){toast('All motors stopped');}).catch(function(){toast('Stop request failed','bad');});});
window.addEventListener('blur',stopDrive);
window.addEventListener('pagehide',stopDrive);
document.addEventListener('visibilitychange',function(){if(document.hidden)stopDrive();});

var KEYS={ArrowUp:'F',KeyW:'F',ArrowDown:'B',KeyS:'B',ArrowLeft:'L',KeyA:'L',ArrowRight:'R',KeyD:'R'};
document.addEventListener('keydown',function(e){
  if(e.code==='Escape'){e.preventDefault();estop();return;}
  if(e.target&&e.target.tagName==='INPUT'&&e.code.indexOf('Arrow')===0)return; /* arrows adjust a focused slider */
  if(e.code==='Space'){e.preventDefault();stopDrive();sendStop();return;}
  var d=KEYS[e.code];if(!d)return;
  e.preventDefault();if(e.repeat||activeDir)return;
  if(startDrive(d,btnFor(d)))keyHeld=e.code;
});
document.addEventListener('keyup',function(e){if(keyHeld&&e.code===keyHeld)stopDrive();});

/* ---------- E-STOP and RESET ---------- */
var lastEstop=0;
function estop(){
  lastEstop=Date.now();
  stopDrive();st.estop=true;
  if(st.last){st.last.estop=true;st.last.reason='user';}   /* lock locally until the next status confirms */
  applyLock();
  api('/api/estop').then(function(r){if(r.ok)log('EMERGENCY STOP sent','bad');},function(){toast('E-STOP request failed — use the physical switch!','bad');});
  setTimeout(function(){api('/api/estop').catch(function(){});},150);
}
$('estopBtn').addEventListener('pointerdown',function(e){e.preventDefault();estop();});
$('estopBtn').addEventListener('click',function(e){e.preventDefault();if(Date.now()-lastEstop>600)estop();}); /* keyboard Enter/Space */

var holdStart=0,raf=0,HOLD_MS=1500;
function holdTick(){
  if(!holdStart)return;
  var p=Math.min(1,(Date.now()-holdStart)/HOLD_MS);
  $('resetFill').style.width=(p*100)+'%';
  if(p>=1){holdEnd();doReset();}else raf=requestAnimationFrame(holdTick);
}
function holdEnd(){holdStart=0;cancelAnimationFrame(raf);$('resetFill').style.width='0';}
/* A successful reply means the NodeMCU read back "e-stop released" from both
   Unos. The controls are still only enabled by the next status poll
   (applyLock/lockReason), never directly by this reply. */
function doReset(){
  api('/api/reset').then(function(r){
    if(!r.ok){toast(r.err||'Reset failed','bad');log(r.err||'Reset failed','bad');return fetchStatus();}
    return fetchStatus().then(function(){
      if(st.ready){log('Unlock confirmed by car and arm controllers','ok');toast('Unlocked — controls enabled');}
      else toast('Still locked: '+st.reason,'bad');
    });
  },function(){toast('Reset request failed — still locked','bad');});
}
var rb=$('resetBtn');
rb.addEventListener('pointerdown',function(e){e.preventDefault();if(!st.link){toast('Not connected','bad');return;}try{rb.setPointerCapture(e.pointerId);}catch(_){}holdStart=Date.now();holdTick();});
['pointerup','pointercancel','lostpointercapture'].forEach(function(ev){rb.addEventListener(ev,holdEnd);});
rb.addEventListener('contextmenu',function(e){e.preventDefault();});

/* ---------- ARM ---------- */
var J=NAMES.map(function(n,i){return {i:i,n:n,min:0,max:180,home:90,touch:0,want:null,sent:null,busy:false,last:0,timer:null,el:{}};});
var wrap=$('joints');
J.forEach(function(j){
  var d=document.createElement('div');d.className='joint';
  d.innerHTML='<div class="jh"><span class="jn">'+j.n.toUpperCase()+'</span><span class="jv"><span class="v">--</span><small>&deg;</small></span></div>'+
   '<div class="jrow"><button class="nud" data-s="-5" aria-label="Decrease '+j.n+'">&minus;</button>'+
   '<input type="range" min="0" max="180" step="1" value="90" disabled aria-label="'+j.n+' angle">'+
   '<button class="nud" data-s="5" aria-label="Increase '+j.n+'">+</button></div>'+
   '<div class="jf"><span class="lim">0&deg;&ndash;180&deg;</span><span title="Angle currently sent to the servo (ramped). Not measured: there are no joint encoders.">output <b class="act">--</b>&deg;</span><button class="hbtn">HOME <span class="hv">90</span>&deg;</button></div>';
  wrap.appendChild(d);
  var e=j.el;e.v=d.querySelector('.v');e.r=d.querySelector('input');e.act=d.querySelector('.act');
  e.lim=d.querySelector('.lim');e.hv=d.querySelector('.hv');e.home=d.querySelector('.hbtn');e.nud=d.querySelectorAll('.nud');
  e.r.addEventListener('input',function(){j.touch=Date.now();var a=+e.r.value;showCmd(j,a);queueServo(j,a,false);});
  e.r.addEventListener('change',function(){j.touch=Date.now();queueServo(j,+e.r.value,true);}); /* final value on release */
  Array.prototype.forEach.call(e.nud,function(b){b.addEventListener('click',function(){
    if(!canArm())return;
    var a=clamp((+e.r.value)+(+b.getAttribute('data-s')),j.min,j.max);
    e.r.value=a;j.touch=Date.now();showCmd(j,a);queueServo(j,a,true);
  });});
  e.home.addEventListener('click',function(){
    if(!canArm())return;
    j.touch=Date.now();e.r.value=j.home;showCmd(j,j.home);
    api('/api/home?j='+j.i).then(function(r){if(!r.ok)toast(r.err||'Home rejected','bad');else j.sent=j.home;},function(){toast('Home request failed','bad');});
  });
});
function showCmd(j,a){j.el.v.textContent=a;var span=(j.max-j.min)||1;j.el.r.style.setProperty('--p',((a-j.min)/span*100)+'%');}
function canArm(){
  if(!st.ready){toast((st.estop?'E-STOP active — hold RESET to unlock':'Locked: '+st.reason),'bad');return false;}
  return true;
}
/* Throttle: max one request per joint per 100 ms while dragging,
   one request in flight per joint, newest value always wins. */
var THROTTLE_MS=100;
function queueServo(j,a,now){
  j.want=a;
  if(now){if(j.timer){clearTimeout(j.timer);j.timer=null;}pump(j);return;}
  if(j.timer)return;
  var wait=Math.max(0,THROTTLE_MS-(Date.now()-j.last));
  j.timer=setTimeout(function(){j.timer=null;pump(j);},wait);
}
function pump(j){
  if(j.busy||j.want===null||j.want===j.sent)return;
  var a=j.want;j.busy=true;j.last=Date.now();
  api('/api/servo?j='+j.i+'&a='+a).then(function(r){
    j.busy=false;
    if(r.ok){j.sent=a;}else{j.want=null;toast(NAMES[j.i]+': '+(r.err||'rejected'),'bad');}
    if(j.want!==null&&j.want!==j.sent)queueServo(j,j.want,false);
  },function(){j.busy=false;j.want=null;toast(NAMES[j.i]+': request failed','bad');});
}
$('homeAll').addEventListener('click',function(){
  if(!canArm())return;
  api('/api/home').then(function(r){
    if(r.ok){J.forEach(function(j){j.touch=Date.now();j.el.r.value=j.home;showCmd(j,j.home);j.sent=j.home;});log('Home all joints','ok');}
    else toast(r.err||'Home rejected','bad');
  },function(){toast('Home request failed','bad');});
});

/* ---------- STATUS ---------- */
/* Motion is enabled ONLY when every condition below holds, as reported by
   the latest /api/status (never on the strength of a reset reply alone):
   NodeMCU reachable, NodeMCU not latched, car online and reporting e-stop
   released, arm online and reporting e-stop released, arm limits loaded. */
function lockReason(s){
  if(!st.link)return 'No response from NodeMCU';
  if(!s)return 'Waiting for status';
  if(s.estop)return 'Emergency stop latched';
  if(!s.car.online||!s.car.valid)return 'Car controller offline';
  if(s.car.flags&1)return 'Car controller still reports e-stop';
  if(!s.arm.online||!s.arm.valid)return 'Arm controller offline';
  if(s.arm.flags&1)return 'Arm controller still reports e-stop';
  if(!s.arm.limits)return 'Arm joint limits not loaded yet';
  return '';
}
function applyLock(){
  st.reason=lockReason(st.last);
  st.ready=(st.reason==='');
  var locked=!st.ready;
  if(locked&&activeDir)stopDrive();
  document.body.classList.toggle('locked',locked);
  $('banner').className='banner'+(locked?' show':'');
  $('resetBtn').style.display=(st.link&&st.estop)?'':'none';
  if(locked&&st.link&&st.estop){
    var T={boot:['SYSTEM LOCKED AFTER POWER-UP','Check that the area is clear, then hold RESET to enable motion.'],
           reset_failed:['RESET FAILED — STILL LOCKED','A controller did not confirm the unlock. Check the Car/Arm status, then hold RESET again.']};
    var t=T[st.last&&st.last.reason]||['EMERGENCY STOP ACTIVE','All motion is locked. Make the robot safe, then hold RESET to unlock.'];
    $('banTitle').textContent=t[0];$('banText').textContent=t[1];
  }else if(locked&&st.link){
    $('banTitle').textContent='WAITING FOR CONTROLLERS';
    $('banText').textContent=st.reason+'. Motion stays disabled until both controllers are online and unlocked.';
  }
  if(st.link&&st.last){
    var s=st.last;
    $('sysMsg').textContent=(!s.car.online&&!s.arm.online)?'No controllers on I²C bus':(locked?'Locked: '+st.reason:'All systems ready');
  }
  var armOff=locked;
  J.forEach(function(j){j.el.r.disabled=armOff;j.el.home.disabled=armOff;Array.prototype.forEach.call(j.el.nud,function(b){b.disabled=armOff;});});
  $('homeAll').disabled=armOff;
}
function setLink(ok){
  if(ok===st.link&&!st.first)return;
  st.link=ok;document.body.classList.toggle('offline',!ok);
  pill('pWifi',ok?'ok':'bad',ok?'Wi-Fi':'No link');
  if(!ok){stopDrive();$('banTitle').textContent='CONNECTION LOST';$('banText').textContent='Reconnect to the Robot_Control Wi-Fi network. The car stops automatically.';$('sysMsg').textContent='No response from NodeMCU';log('Connection to NodeMCU lost','bad');}
  else if(!st.first)log('Connected to NodeMCU','ok');
  applyLock();
}
function apply(s){
  st.last=s;
  st.estop=!!s.estop;st.carOn=s.car.online;st.armOn=s.arm.online;
  st.armReady=s.arm.online&&s.arm.valid&&s.arm.limits;
  pill('pCar',s.car.online?'ok':'bad',s.car.online?'Car':'Car offline');
  pill('pArm',st.armReady?'ok':(s.arm.online?'warn':'bad'),st.armReady?'Arm':(s.arm.online?'Arm syncing':'Arm offline'));
  if(!activeDir){var m=st.estop?'LOCKED':(DIRS[s.car.motion]||s.car.motion);$('motion').textContent=m;$('motion').className='tag'+(st.estop?' bad':(s.car.motion!=='S'?' live':''));}
  var af=s.arm.flags;
  $('armState').textContent=!s.arm.online?'OFFLINE':(af&1?'FROZEN':(af&2?'HOLDING':(af&16?'MOVING':(af&32?'READY':'STARTING'))));
  if(s.arm.valid){
    var now=Date.now();
    J.forEach(function(j,i){
      if(s.arm.limits){j.min=s.arm.min[i];j.max=s.arm.max[i];j.home=s.arm.home[i];
        j.el.r.min=j.min;j.el.r.max=j.max;j.el.lim.textContent=j.min+'°–'+j.max+'°';j.el.hv.textContent=j.home;}
      j.el.act.textContent=s.arm.cur[i];
      /* sliders follow the arm's real target unless the user is using them,
         so the arm never jumps to a stale slider value after reconnect */
      if(now-j.touch>1500&&!j.busy&&!j.timer){j.el.r.value=s.arm.tgt[i];showCmd(j,s.arm.tgt[i]);j.sent=s.arm.tgt[i];j.want=null;}
    });
  }
  var cf=s.car.flags,cTxt=!s.car.online?'offline':((DIRS[s.car.motion]||'?')+(cf&1?' · e-stop':'')+(cf&2?' · timeout stop':''));
  $('kCar').textContent=cTxt;
  $('kArm').textContent=!s.arm.online?'offline':(st.armReady?'ready':'syncing')+(af&1?' · frozen':'')+(af&2?' · comm lost':'')+(af&64?' · pose restored':'')+(s.arm.err?' · last err: '+ARM_ERR[s.arm.err]:'');
  $('kUp').textContent=fmtUp(s.uptime);$('kCl').textContent=s.clients;$('kIe').textContent=s.i2cErr;
  (s.ev||[]).forEach(function(e){if(e[0]>st.lastEv){st.lastEv=e[0];log(e[1],/LOST|STOP|rejected|lost/.test(e[1])?'bad':'');$('kEv').textContent=e[1];}});
  applyLock();
}
function fetchStatus(){
  var t0=Date.now();
  return api('/api/status','GET').then(function(s){
    st.fails=0;$('kLat').textContent=(Date.now()-t0)+' ms';
    if(s.ok){setLink(true);st.first=false;apply(s);}
  },function(){if(++st.fails>=3||st.first){setLink(false);st.first=false;}});
}
function poll(){fetchStatus().then(function(){setTimeout(poll,400);});}
applyLock();poll();
})();
</script>
</body>
</html>
)rawliteral";
