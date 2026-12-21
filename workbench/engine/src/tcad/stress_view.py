"""Self-contained surface stress report for a solved linear tetrahedral study."""
import json
from itertools import combinations


def _surface(cells):
    owners = {}
    for index, nodes in enumerate(cells):
        for face in combinations(sorted(nodes), 3):
            if face in owners:
                if owners[face] is None:
                    raise ValueError("Non-manifold surface")
                owners[face] = None
            else:
                owners[face] = index
    return [[*face, owner] for face, owner in owners.items() if owner is not None]


def render(data: dict, result: dict) -> str:
    if data.get("schema") != "tcad.solid/1" or result.get("schema") != "tcad.solid-result/1":
        raise ValueError("Expected a solid study and solid results")
    nodes = data["nodes_mm"]
    cells = data["tetrahedra"]
    stress = result["von_mises_mpa"]
    motion = result["displacements_mm"]
    if len(nodes) != len(motion) or len(cells) != len(stress) or not cells:
        raise ValueError("Mesh and result sizes disagree")
    payload = {
        "nodes": nodes, "faces": _surface(cells), "stress": stress, "motion": motion,
        "strength": result["material"]["yield_strength_mpa"],
        "balanced": result["elastic_crosscheck"]["within_tolerance"],
        "screeningReason": result.get("screening_reason"),
        "mismatches": sum(not r["within_tolerance"] for r in result["displacement_comparisons"]),
    }
    encoded = json.dumps(payload, allow_nan=False, separators=(",", ":")).replace("<", r"\u003c")
    return _PAGE.replace("__DATA__", encoded)


_PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline'">
<title>TCAD | Solid stress study</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#0b141e;color:#e4eef9;font:15px/1.5 system-ui,sans-serif;font-variant-numeric:tabular-nums}
main{max-width:1140px;margin:auto;padding:clamp(12px,3vw,36px)}
header,section,nav,.legend{display:flex;align-items:center;justify-content:space-between;flex-wrap:wrap;gap:12px}
header{margin-bottom:18px}
small{color:#70dbd0;text-transform:uppercase;font-weight:650;letter-spacing:.14em}
h1{margin:2px 0 0;font-size:clamp(22px,4vw,32px);font-weight:600}
section{justify-content:start;gap:12px 32px}
b{display:block;color:#f6f9ff;font-size:19px}
section,footer,#count,.guide{color:#a9bdd1;font-size:13px}
article{overflow:hidden;border-radius:14px;border:1px solid #314257;background:#142334}
nav{padding:12px 16px}
label,span,output{display:inline-flex;align-items:center;gap:6px}
label{flex-wrap:wrap}
input{accent-color:#66cbc0;cursor:pointer;max-width:30vw}
button{border:1px solid #49617b;background:#20374d;color:inherit;border-radius:6px;padding:6px 12px;cursor:pointer;font:inherit}
button:hover{background:#345271}
canvas{display:block;width:100%;height:clamp(285px,53vw,510px);touch-action:none;cursor:grab;background:radial-gradient(#192f43,#0d1b28)}
canvas:active{cursor:grabbing}
output{min-width:58px;color:#87ebde}
.legend{padding:12px 16px;font-size:13px}
#ramp{flex:1;height:10px;border-radius:4px}
#picked{color:#88efe3;display:block;min-height:24px}
.guide{margin-top:14px}
#warning{color:#ffc070;font-weight:650}
footer{margin-top:14px;border-top:1px solid #314257;padding-top:12px}
</style></head><body><main>
<header><div><small>TCAD / Linear solid</small><h1>Von Mises stress</h1><div id="count"></div></div>
<section><div>Peak stress<b id="peak"></b></div><div>Yield strength<b id="yield"></b></div>
<div>Peak displacement<b id="disp"></b></div></section></header>
<p role="alert" id="warning" hidden></p>
<article>
<nav><label>Deformation <input id="scale" type="range" min="0" value="0" step="any"><output for="scale" id="factor"></output></label>
<label><input type="checkbox" id="edges">Mesh</label>
<span><button id="base">Original</button><button id="true">Actual</button><button id="auto">Amplify</button></span>
<span><button id="out" aria-label="Zoom out">&#8722;</button><button id="in" aria-label="Zoom in">+</button><button id="reset">Reset</button></span></nav>
<canvas tabindex="0" aria-label="Stress on exterior faces. Rotate with arrow keys, zoom with plus and minus."></canvas>
<div class="legend">0<div id="ramp"></div><span id="limit"></span></div></article>
<p class="guide">Drag to rotate &nbsp; / &nbsp; Scroll to zoom &nbsp; / &nbsp; Select a face to inspect its element</p>
<output id="picked" aria-live="polite"></output>
<footer>Exterior faces show constant stress per tetrahedron. Peak values include interior elements.
Deformation scaling changes geometry only. Check mesh convergence, restraints and loads independently.
This linear elastic study does not verify the design.</footer>
</main>
<script type="application/json" id="data">__DATA__</script>
<script>
"use strict";
const $ = id => document.getElementById(id);
const {nodes,faces,stress,motion,strength,balanced,screeningReason,mismatches} = JSON.parse($("data").textContent);
const canvas = document.querySelector("canvas"), ctx = canvas.getContext("2d");
const peak = Math.max(...stress), maxDisp = Math.max(...motion.map(v=>Math.hypot(...v)));
const fmt = v => Number(v.toPrecision(5)).toString();
$("peak").textContent = fmt(peak)+" MPa";
$("yield").textContent = fmt(strength)+" MPa";
$("disp").textContent = fmt(maxDisp)+" mm";
$("count").textContent = nodes.length+" nodes / "+stress.length+" tetrahedra";
const warnings = [];
if (screeningReason) warnings.push(screeningReason);
if (peak >= strength) warnings.push("Yield strength reached. Linear stresses may be unreliable.");
if (!balanced) warnings.push("Equilibrium check failed.");
if (mismatches) warnings.push(mismatches+" displacement checks outside tolerance.");
$("warning").textContent = warnings.join(" ");
$("warning").hidden = !warnings.length;
const stops = [[49,73,166],[26,156,213],[50,207,163],[247,214,84],[252,126,45],[208,42,73]];
$("ramp").style.background = peak ? "linear-gradient(to right,"+stops.map(v=>"rgb("+v+")").join(",")+")" : "rgb("+stops[0]+")";
$("limit").textContent = fmt(peak)+" MPa";
const colors = stress.map(v=>{
  const t = peak ? (v/peak)*(stops.length-1) : 0, k = Math.min(Math.floor(t),stops.length-2);
  return stops[k].map((c,i)=>c+(t-k)*(stops[k+1][i]-c));
});
const center = [0,1,2].map(i=>{
  const vs = nodes.map(p=>p[i]);
  return (Math.max(...vs)+Math.min(...vs))/2;
});
const radius = Math.max(...nodes.map(p=>Math.hypot(...p.map((x,i)=>x-center[i]))));
const amplify = maxDisp ? Math.max(1,Math.round(.12*radius/maxDisp)) : 1;
$("scale").max = 2*amplify;
let yaw, pitch, zoom, selected, owner, frame;
function update(){
  if (!frame) frame = requestAnimationFrame(draw);
}
function rotate([x,y,z]){
  const a = Math.cos(yaw), b = Math.sin(yaw), c = Math.cos(pitch), d = Math.sin(pitch);
  return [a*x-b*y, -c*z-d*(b*x+a*y), d*z-c*(b*x+a*y)];
}
function draw(){
  frame = 0;
  const w = canvas.width, h = canvas.height, unit = Math.min(w,h)*.39*zoom/radius;
  const factor = Number($("scale").value);
  $("factor").textContent = fmt(factor)+"×";
  const projected = nodes.map((p,n)=>{
    const [x,y,z] = rotate(p.map((v,i)=>v-center[i]+factor*motion[n][i]));
    return [w/2+unit*x,h/2+unit*y,z];
  });
  const image = ctx.createImageData(w,h), rgba = image.data;
  const depth = new Float64Array(w*h).fill(-Infinity);
  owner = new Int32Array(w*h).fill(-1);
  const edges = $("edges").checked;
  // Depth and element IDs share the same pixels, including through holes and concave surfaces.
  for (const [i,j,k,id] of faces){
    const [x,y,z] = projected[i], [u,v,s] = projected[j], [p,q,t] = projected[k];
    const det = (u-x)*(q-y)-(p-x)*(v-y);
    if (Math.abs(det)<1e-10) continue;
    const x0 = Math.max(0,Math.ceil(Math.min(x,u,p))), x1 = Math.min(w-1,Math.floor(Math.max(x,u,p)));
    const y0 = Math.max(0,Math.ceil(Math.min(y,v,q))), y1 = Math.min(h-1,Math.floor(Math.max(y,v,q)));
    const line = .65*w/canvas.clientWidth/Math.abs(det);
    const l1 = line*Math.hypot(p-x,q-y), l2 = line*Math.hypot(u-x,v-y), l3 = line*Math.hypot(u-p,v-q);
    const rgb = colors[id];
    for(let row=y0;row<=y1;row++) for(let col=x0;col<=x1;col++){
      const a = ((col-x)*(q-y)-(row-y)*(p-x))/det;
      const b = ((row-y)*(u-x)-(col-x)*(v-y))/det;
      if(a < -1e-9 || b < -1e-9 || a+b>1+1e-9) continue;
      const d = z+a*(s-z)+b*(t-z), n = row*w+col;
      if(d<=depth[n]) continue;
      depth[n]=d; owner[n]=id;
      const edge = a<l1 || b<l2 || 1-a-b<l3;
      const color = edge && selected===id ? [255,255,255] : edge && edges ? [13,27,40] : rgb;
      rgba[4*n]=color[0]; rgba[4*n+1]=color[1]; rgba[4*n+2]=color[2]; rgba[4*n+3]=255;
    }
  }
  ctx.putImageData(image,0,0);
  const scale = w/canvas.clientWidth;
  ctx.save(); ctx.scale(scale,scale); ctx.translate(46,canvas.clientHeight-46);
  ctx.font = "bold 12px system-ui"; ctx.textAlign="center"; ctx.textBaseline="middle";
  ["X","Y","Z"].forEach((name,i)=>{
    const [x,y] = rotate([0,1,2].map(j=>Number(j===i)));
    ctx.strokeStyle = ctx.fillStyle = ["#fc9893","#80e8c7","#8fbdff"][i];
    ctx.beginPath(); ctx.moveTo(0,0); ctx.lineTo(26*x,26*y); ctx.stroke(); ctx.fillText(name,35*x,35*y);
  });
  ctx.restore();
  $("picked").textContent = selected < 0 ? "Peak element #"+stress.indexOf(peak)+" · "+fmt(peak)+" MPa" :
    "Element #"+selected+" · "+fmt(stress[selected])+" MPa · "+fmt(stress[selected]/strength*100)+"% of yield strength";
}
function reset(){
  yaw=-.32; pitch=1.30; zoom=1.25; selected=-1; $("scale").value=0; $("edges").checked=false; update();
}
function magnify(by){ zoom=Math.max(.35,Math.min(6,zoom*by)); update(); }
$("reset").onclick=reset;
$("in").onclick=()=>magnify(1.2);
$("out").onclick=()=>magnify(1/1.2);
for (const [id,value] of [["base",0],["true",1],["auto",amplify]]){
  $(id).onclick=()=>{ $("scale").value=value; update(); };
}
$("scale").oninput=$("edges").onchange=update;
canvas.onwheel=e=>{ e.preventDefault(); magnify(e.deltaY>0 ? 1/1.1 : 1.1); };
canvas.onkeydown=e=>{
  if(e.key==="ArrowLeft") yaw-=.1;
  else if(e.key==="ArrowRight") yaw+=.1;
  else if(e.key==="ArrowUp") pitch+=.1;
  else if(e.key==="ArrowDown") pitch-=.1;
  else if(e.key==="+"||e.key==="=") magnify(1.2);
  else if(e.key==="-") magnify(1/1.2);
  else return;
  e.preventDefault(); update();
};
let drag;
canvas.onpointerdown=e=>{
  if(drag) return;
  canvas.setPointerCapture(e.pointerId);
  drag={id:e.pointerId,x:e.clientX,y:e.clientY,yaw,pitch,moved:false};
};
canvas.onpointermove=e=>{
  if(!drag || e.pointerId!==drag.id) return;
  const x=e.clientX-drag.x, y=e.clientY-drag.y;
  if(Math.hypot(x,y)>3) drag.moved=true;
  if(drag.moved){ yaw=drag.yaw+x*.009; pitch=drag.pitch+y*.009; update(); }
};
canvas.onpointerup=e=>{
  if(!drag || drag.id!==e.pointerId) return;
  if(!drag.moved && owner){
    const r=canvas.getBoundingClientRect();
    const x=Math.floor((e.clientX-r.left)*canvas.width/r.width);
    const y=Math.floor((e.clientY-r.top)*canvas.height/r.height);
    selected=owner[y*canvas.width+x] ?? -1;
    update();
  }
  drag=null;
};
canvas.onlostpointercapture=e=>{ if(drag && drag.id===e.pointerId) drag=null; };
new ResizeObserver(()=>{
  const ratio = Math.min(1.5,window.devicePixelRatio || 1);
  canvas.width=Math.round(canvas.clientWidth*ratio);
  canvas.height=Math.round(canvas.clientHeight*ratio);
  update();
}).observe(canvas);
reset();
</script></body></html>"""
