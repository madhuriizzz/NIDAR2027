# flake8: noqa
"""The operator web page served by gcs_display (HTML, CSS and JavaScript, no internet needed)."""
PAGE = r'''<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<title>RescueSwarm GCS</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
:root{--bg:#0f1418;--panel:#182027;--line:#2a3640;--text:#e4ebf0;--muted:#8a9aa6;
--ok:#3fbf6f;--warn:#e0a526;--bad:#e5484d;--uav1:#4ea8ff;--uav2:#c77dff;--orange:#ff7a1a}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--text);
font:14px/1.35 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif}
header{display:flex;align-items:center;gap:16px;padding:8px 14px;border-bottom:1px solid var(--line)}
header h1{font-size:16px;margin:0;font-weight:600;letter-spacing:.3px}
.badge{padding:3px 10px;border-radius:999px;font-weight:600;font-size:12px;background:#33414c}
.badge.RUNNING{background:#1f6f43}.badge.READY{background:#2b5a8a}.badge.COMPLETE{background:#2f7d4a}
.badge.ABORTED{background:#8a2b2e}.badge.RETURNING{background:#7a5a12}
#clock{font:600 22px ui-monospace,Menlo,Consolas,monospace}
.grow{flex:1}
button{font:600 14px system-ui;border:0;border-radius:8px;padding:9px 16px;cursor:pointer;color:#fff}
#start{background:#1f7a4a}#abort{background:#b3261e}#load{background:#33414c}
button:disabled{opacity:.4;cursor:default}
main{display:grid;grid-template-columns:minmax(0,1fr) 380px;gap:10px;padding:10px;height:calc(100vh - 54px)}
#mapwrap{position:relative;background:var(--panel);border:1px solid var(--line);border-radius:10px;overflow:hidden;min-height:300px}
canvas{width:100%;height:100%;display:block}
aside{display:flex;flex-direction:column;gap:10px;overflow:auto}
.card{background:var(--panel);border:1px solid var(--line);border-radius:10px;padding:10px 12px}
.card h2{font-size:12px;text-transform:uppercase;letter-spacing:.8px;color:var(--muted);margin:0 0 8px}
.bar{height:8px;background:#26313a;border-radius:4px;position:relative;overflow:hidden;margin:4px 0 2px}
.bar>i{position:absolute;left:0;top:0;bottom:0;background:var(--ok)}
.bar .mark{position:absolute;top:-2px;bottom:-2px;width:2px;background:#fff8}
.row{display:flex;justify-content:space-between;gap:8px}
.kv{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;text-align:center}
.kv b{display:block;font-size:20px}.kv span{color:var(--muted);font-size:11px}
.drone{border-left:4px solid var(--c);padding:6px 8px;margin:6px 0;background:#1d262e;border-radius:6px}
.drone .t{font-weight:600}.muted{color:var(--muted)}.ok{color:var(--ok)}.bad{color:var(--bad)}.warn{color:var(--warn)}
table{width:100%;border-collapse:collapse;font-size:13px}td,th{padding:3px 4px;text-align:left;border-bottom:1px solid var(--line)}
th{color:var(--muted);font-weight:500}
#videos{display:grid;grid-template-columns:1fr 1fr;gap:6px}
#videos figure{margin:0;background:#000;border-radius:6px;overflow:hidden;position:relative;aspect-ratio:4/3}
#videos img{width:100%;height:100%;object-fit:contain;display:block}
#videos figcaption{position:absolute;left:6px;top:4px;font-size:12px;font-weight:600;text-shadow:0 1px 2px #000}
#events{font:12px ui-monospace,Menlo,Consolas,monospace;max-height:160px;overflow:auto;white-space:pre}
#msg{color:var(--muted);font-size:12px}
#stale{display:none;position:absolute;inset:0;background:#000a;color:var(--bad);font-weight:700;font-size:20px;align-items:center;justify-content:center}
</style></head><body>
<header>
 <h1>RescueSwarm</h1><span id="state" class="badge">…</span><span id="clock">00:00</span>
 <span id="msg" class="grow"></span>
 <input type="file" id="kml" accept=".kml,.kmz" hidden>
 <button id="load">Load KML</button><button id="start">Start</button><button id="abort">Abort</button>
</header>
<main>
 <div id="mapwrap"><canvas id="map"></canvas><div id="stale">No data from the fleet</div></div>
 <aside>
  <div class="card"><h2>Mission</h2>
   <div class="row"><span>Time (bonus 15 min, limit 30 min)</span><span id="tleft" class="muted"></span></div>
   <div class="bar"><i id="tbar"></i><div class="mark" style="left:50%"></div></div>
   <div class="row"><span>Area covered</span><span id="cov">0%</span></div>
   <div class="bar"><i id="cbar" style="background:#4ea8ff"></i></div>
   <div class="kv" style="margin-top:8px"><div><b id="found">0</b><span>found</span></div>
    <div><b id="conf">0</b><span>confirmed</span></div><div><b id="deliv">0</b><span>kits dropped</span></div>
    <div><b id="kits">0</b><span>kits left</span></div></div>
  </div>
  <div class="card"><h2>Drones</h2><div id="drones"></div></div>
  <div class="card"><h2>Live video</h2><div id="videos"></div></div>
  <div class="card"><h2>Survivors</h2><table><thead><tr><th>#</th><th>East</th><th>North</th><th>Seen</th><th>Status</th></tr></thead><tbody id="surv"></tbody></table></div>
  <div class="card"><h2>Events</h2><div id="events"></div></div>
 </aside>
</main>
<script>
const COLORS={uav1:'#4ea8ff',uav2:'#c77dff'};
const SC={DETECTED:'#b08a6a',CONFIRMED:'#ff7a1a',ASSIGNED:'#ffd166',DELIVERED:'#3fbf6f',FAILED:'#e5484d'};
let S=null, view=null;
const $=id=>document.getElementById(id);
const fmt=s=>{s=Math.max(0,Math.floor(s));return String(Math.floor(s/60)).padStart(2,'0')+':'+String(s%60).padStart(2,'0')};
function color(id,i){return COLORS[id]||['#4ea8ff','#c77dff','#56d6c3','#f2c14e'][i%4]}
async function post(url,body,headers){
  const m=$('msg'); m.dataset.hold=1; setTimeout(()=>{delete m.dataset.hold;},4000);
  try{const r=await fetch(url,{method:'POST',body:body,headers:headers||{}});const j=await r.json();m.textContent=j.message||'';}
  catch(e){m.textContent='display not reachable';}
}
$('start').onclick=()=>{ if(confirm('Start the mission?')) post('/api/start'); };
$('abort').onclick=()=>{ if(confirm('ABORT: all drones return to launch. Continue?')) post('/api/abort'); };
$('load').onclick=()=>$('kml').click();
$('kml').onchange=async e=>{const f=e.target.files[0]; if(!f) return;
  post('/api/kml', await f.arrayBuffer(), {'X-Filename':f.name}); e.target.value='';};

function buildVideos(drones){
  const v=$('videos'); if(v.dataset.built) return; v.dataset.built=1;
  drones.forEach((d,i)=>{const f=document.createElement('figure');
    f.innerHTML=`<img src="/video/${d.id}.mjpg" alt="${d.id} camera"><figcaption style="color:${color(d.id,i)}">${d.id}</figcaption>`;
    v.appendChild(f);});
}
function update(){
  const m=S.mission||{};
  const st=m.state||'NO MISSION NODE';
  $('state').textContent=st; $('state').className='badge '+st;
  const el=m.elapsed||0; $('clock').textContent=fmt(el);
  $('tbar').style.width=Math.min(100,el/1800*100)+'%';
  $('tbar').style.background= el>1500?'#e5484d':(el>900?'#e0a526':'#3fbf6f');
  $('tleft').textContent= st==='RUNNING'||st==='RETURNING' ? (el<900?fmt(900-el)+' to bonus':fmt(Math.max(0,1800-el))+' to limit') : '';
  $('cov').textContent=(m.coverage||0).toFixed(0)+'%'; $('cbar').style.width=(m.coverage||0)+'%';
  $('found').textContent=m.found||0; $('conf').textContent=m.confirmed||0;
  $('deliv').textContent=m.delivered||0; $('kits').textContent=m.kits_left||0;
  if(!$('msg').dataset.hold) $('msg').textContent=(m.message||'')+(S.last_action?'  ·  '+S.last_action:'');
  $('start').disabled= st!=='READY'; $('abort').disabled= !(st==='RUNNING'||st==='RETURNING'||st==='READY');
  $('stale').style.display = (S.fleet_age===null||S.fleet_age>3)?'flex':'none';
  buildVideos(S.drones);
  $('drones').innerHTML=S.drones.map((d,i)=>{
    const task=(m.tasks||{})[d.id]||'';
    const bat=d.battery===undefined?'?':(d.battery<0?'?':d.battery.toFixed(0)+'%');
    const batc=d.battery>=0&&d.battery<30?'bad':'';
    const link=d.lost?'<span class="bad">LOST</span>':(d.link?'<span class="ok">link ok</span>':'<span class="warn">no ground hb</span>');
    const pos=d.x===undefined?'no position':`E ${d.x.toFixed(1)}  N ${d.y.toFixed(1)}  alt ${d.z.toFixed(1)} m`;
    const vid=d.video_age===null?'<span class="warn">no video</span>':(d.video_age>3?'<span class="warn">video stale</span>':'<span class="ok">video</span>');
    return `<div class="drone" style="--c:${color(d.id,i)}"><div class="row"><span class="t">${d.id}</span><span>${d.phase||'?'} · ${d.mode||''}${d.armed?' · armed':''}</span></div>
      <div class="row"><span>${task||'&nbsp;'}</span><span>kits ${d.kits===undefined||d.kits<0?'?':d.kits}</span></div>
      <div class="row muted"><span>${pos}</span></div>
      <div class="row"><span class="${batc}">battery ${bat}</span><span>${link} · ${d.connected?'<span class="ok">FCU</span>':'<span class="bad">no FCU</span>'} · ${vid}</span></div></div>`;}).join('');
  $('surv').innerHTML=S.survivors.map(s=>`<tr><td>${s.id}</td><td>${s.x.toFixed(1)}</td><td>${s.y.toFixed(1)}</td><td>${s.n}</td>
     <td style="color:${SC[s.status]||'#fff'}">${s.status}${s.assigned&&s.status!=='DELIVERED'?' → '+s.assigned:''}${s.drop?' ('+Math.hypot(s.drop[0]-s.x,s.drop[1]-s.y).toFixed(1)+' m)':''}</td></tr>`).join('')
     || '<tr><td colspan="5" class="muted">none yet</td></tr>';
  $('events').textContent=S.events.join('\n');
  draw();
}
function bounds(){
  let pts=S.boundary.slice();
  if(!pts.length){ S.drones.forEach(d=>{ if(d.x!==undefined) pts.push([d.x,d.y]); }); pts.push([-30,-30],[30,30]); }
  let x0=Infinity,x1=-Infinity,y0=Infinity,y1=-Infinity;
  pts.forEach(p=>{x0=Math.min(x0,p[0]);x1=Math.max(x1,p[0]);y0=Math.min(y0,p[1]);y1=Math.max(y1,p[1]);});
  const pad=0.06*Math.max(x1-x0,y1-y0,20); return [x0-pad,x1+pad,y0-pad,y1+pad];
}
function draw(){
  const c=$('map'), r=c.getBoundingClientRect(), dpr=window.devicePixelRatio||1;
  c.width=r.width*dpr; c.height=r.height*dpr;
  const g=c.getContext('2d'); g.setTransform(dpr,0,0,dpr,0,0);
  g.fillStyle='#1b2a1e'; g.fillRect(0,0,r.width,r.height);
  const [x0,x1,y0,y1]=bounds(); const s=Math.min(r.width/(x1-x0), r.height/(y1-y0));
  const ox=(r.width-(x1-x0)*s)/2, oy=(r.height-(y1-y0)*s)/2;
  const P=(x,y)=>[ox+(x-x0)*s, r.height-oy-(y-y0)*s];
  // boundary
  if(S.boundary.length){ g.beginPath(); S.boundary.forEach((p,i)=>{const q=P(p[0],p[1]); i?g.lineTo(q[0],q[1]):g.moveTo(q[0],q[1]);});
    g.closePath(); g.fillStyle='#24382a'; g.fill(); g.strokeStyle='#e5484d'; g.lineWidth=2; g.stroke(); }
  // lanes
  S.drones.forEach((d,i)=>{const L=S.lanes[d.id]; if(!L||!L.length) return;
    const prog=((S.mission||{}).progress||{})[d.id]||0, done=Math.floor(prog*L.length);
    g.lineWidth=1; g.setLineDash([4,4]);
    for(let k=0;k<L.length-1;k++){ const a=P(L[k][0],L[k][1]), b=P(L[k+1][0],L[k+1][1]);
      g.strokeStyle= k<done ? color(d.id,i)+'aa' : color(d.id,i)+'44';
      g.beginPath(); g.moveTo(a[0],a[1]); g.lineTo(b[0],b[1]); g.stroke(); }
    g.setLineDash([]);});
  // pad
  const pa=P(-1.83,1.83), pb=P(1.83,-1.83); g.fillStyle='#2fbf5a'; g.fillRect(pa[0],pa[1],Math.max(4,pb[0]-pa[0]),Math.max(4,pb[1]-pa[1]));
  // trails
  S.drones.forEach((d,i)=>{ if(!d.trail.length) return; g.strokeStyle=color(d.id,i); g.lineWidth=1.5; g.beginPath();
    d.trail.forEach((p,k)=>{const q=P(p[0],p[1]); k?g.lineTo(q[0],q[1]):g.moveTo(q[0],q[1]);}); g.stroke(); });
  // survivors
  S.survivors.forEach(sv=>{ const q=P(sv.x,sv.y), col=SC[sv.status]||'#fff';
    if(sv.drop){ const dq=P(sv.drop[0],sv.drop[1]); g.strokeStyle='#3fbf6f'; g.lineWidth=2;
      g.beginPath(); g.moveTo(dq[0]-4,dq[1]-4); g.lineTo(dq[0]+4,dq[1]+4); g.moveTo(dq[0]+4,dq[1]-4); g.lineTo(dq[0]-4,dq[1]+4); g.stroke(); }
    g.beginPath(); g.arc(q[0],q[1],6,0,7); g.fillStyle= sv.status==='DETECTED'?'transparent':col; g.fill();
    g.strokeStyle=col; g.lineWidth=2; g.stroke();
    g.fillStyle='#fff'; g.font='600 12px system-ui'; g.fillText('#'+sv.id, q[0]+8, q[1]-6); });
  // drones
  S.drones.forEach((d,i)=>{ if(d.x===undefined) return; const q=P(d.x,d.y), a=(d.yaw||0)*Math.PI/180;
    g.save(); g.translate(q[0],q[1]); g.rotate(a); g.beginPath(); g.moveTo(0,-11); g.lineTo(7,8); g.lineTo(0,4); g.lineTo(-7,8); g.closePath();
    g.fillStyle=d.lost?'#e5484d':color(d.id,i); g.fill(); g.strokeStyle='#000'; g.lineWidth=1; g.stroke(); g.restore();
    g.fillStyle='#fff'; g.font='600 12px system-ui'; g.fillText(`${d.id} ${d.z.toFixed(0)} m`, q[0]+10, q[1]+14); });
  // scale bar and north
  const len=50*s; g.strokeStyle='#fff'; g.lineWidth=2; g.beginPath(); g.moveTo(14,r.height-16); g.lineTo(14+len,r.height-16); g.stroke();
  g.fillStyle='#fff'; g.font='12px system-ui'; g.fillText('50 m',14,r.height-22); g.fillText('N ↑',r.width-34,20);
}
async function poll(){
  try{ const r=await fetch('/state',{cache:'no-store'}); S=await r.json(); update(); }
  catch(e){ $('state').textContent='DISPLAY OFFLINE'; $('state').className='badge ABORTED'; }
  setTimeout(poll,500);
}
window.onresize=()=>{ if(S) draw(); };
poll();
</script></body></html>
'''
