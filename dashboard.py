import asyncio, math, time
from fastapi import FastAPI
from fastapi.responses import HTMLResponse
import uvicorn
from arm_safety_gate import URMLArmSafetyGate

app = FastAPI()
gate = URMLArmSafetyGate()
state = {
    "q": [0.0, 0.5, -0.8, -1.2, 0.0, 0.0],
    "human_x": 1.55, "human_y": 0.20, "human_z": 0.35,
    "human_speed": 0.0, "auto_walk": True, "sprint": False, "sensor_fault": False,
    "diry": -1, "dirb": 1, "t": 0.0,
    "zone": "GREEN", "scale": 1.0, "dist_m": 1.0, "closest_link": "FOREARM",
    "sp_red_m": 0.372, "sp_yellow_m": 0.923, "manipulability": 0.717,
    "rule": "NOMINAL",
    "pts": [[0,0,0],[0,0,0.163],[0.37,0,0.37],[0.75,0,0.25],[0.8,0,0.15],[0.8,0,0.05]],
    "events": []
}
last_rule = "NOMINAL"

def log(tag, msg):
    state["events"].insert(0, {"ts": time.strftime("%H:%M:%S"), "tag": tag, "msg": msg})
    state["events"] = state["events"][:6]

@app.on_event("startup")
async def start():
    asyncio.create_task(control_loop())

async def control_loop():
    global last_rule
    while True:
        await asyncio.sleep(0.05)
        if state["sensor_fault"]:
            state.update({"zone": "RED", "scale": 0.0, "rule": "SENSOR_DROPOUT_HOLD"})
            if last_rule != "SENSOR_DROPOUT_HOLD":
                log("SENSOR_DROPOUT_HOLD", "LiDAR/camera stream lost -> fail-safe 0%")
                last_rule = "SENSOR_DROPOUT_HOLD"
            continue
        v_h = 1.6 if state["sprint"] else (0.6 if state["auto_walk"] else 0.0)
        state["human_speed"] = v_h
        if state["auto_walk"]:
            state["human_x"] += v_h * 0.05 * state["diry"]
            if state["human_x"] > 1.95: state["diry"] = -1
            if state["human_x"] < 0.60: state["human_x"] = 0.60; state["diry"] = 1
        q = list(state["q"])
        res = gate.evaluate(q, (state["human_x"], state["human_y"], state["human_z"]), human_speed_mps=v_h)
        state.update(res)
        dt_scale = res["scale"]
        state["t"] += 0.05 * dt_scale
        q[0] += 0.042 * dt_scale * state["dirb"]
        if q[0] > 1.25: state["dirb"] = -1
        if q[0] < -1.25: state["dirb"] = 1
        q[3] = -(q[1] + q[2]) - 1.57 + 0.16 * math.sin(state["t"] * 2.0)
        q[4] = 0.28 * math.sin(state["t"] * 1.4)
        q[5] = (q[5] + 0.09 * dt_scale) % (2 * math.pi)
        state["q"] = q
        if res["rule"] != last_rule:
            log(res["rule"], f"d={res['dist_m']}m ({res['closest_link']}) | Sp={res['sp_red_m']}m | v={int(res['scale']*100)}%")
            last_rule = res["rule"]

@app.get("/api/state")
def get_state(): return state

@app.get("/api/human")
def set_human(x: float):
    state["auto_walk"] = False
    state["human_x"] = x
    return {"ok": True}

@app.get("/api/toggle/{s}")
def toggle(s: str):
    if s == "auto":
        state["auto_walk"] = not state["auto_walk"]
        state["q"][2] = -0.8
        state["sensor_fault"] = False
    elif s == "sprint":
        state["sprint"] = not state["sprint"]
    elif s == "fault":
        state["sensor_fault"] = not state["sensor_fault"]
    elif s == "singularity":
        state["q"][2] = -0.05
    return {"ok": True}

HTML = """<html><head><title>URML-Arm-Guard // UR5e 6-DOF Digital Twin</title>
<script src="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"></script>
<script src="https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/controls/OrbitControls.js"></script>
<style>
*{box-sizing:border-box}
body{background:#04070d;color:#e2e8f0;font-family:ui-monospace,SFMono-Regular,monospace;margin:0;padding:14px;height:100vh;display:flex;flex-direction:column;overflow:hidden}
.hdr{display:flex;justify-content:space-between;align-items:baseline;margin-bottom:12px}
h1{color:#38bdf8;margin:0;font-size:19px;letter-spacing:.04em}
.sub{color:#64748b;font-size:11px}
.badge{background:#0c2233;border:1px solid #0ea5e9;color:#7dd3fc;padding:3px 9px;border-radius:99px;font-size:11px}
.grid{display:grid;grid-template-columns:1.72fr 1fr;gap:14px;flex:1;min-height:0}
.card{background:#0b1220;border:1px solid #1e293b;border-radius:10px;padding:12px;display:flex;flex-direction:column;min-height:0}
#vp{flex:1;min-height:0;width:100%;border-radius:8px;overflow:hidden;border:1px solid #1e293b;position:relative}
.hud-tl{position:absolute;top:10px;left:12px;font-size:11px;color:#94a3b8;background:rgba(4,7,13,0.72);padding:4px 8px;border-radius:5px;border:1px solid #1e293b;pointer-events:none}
.hud-br{position:absolute;bottom:10px;right:10px;display:flex;gap:6px}
.cam-btn{background:rgba(15,23,42,0.85);color:#cbd5e1;border:1px solid #334155;padding:4px 8px;border-radius:5px;font-size:10px;cursor:pointer}
.cam-btn:hover{border-color:#38bdf8;color:#fff}
.ctrl{display:flex;flex-wrap:wrap;align-items:center;gap:6px;margin-top:10px}
button{background:#111c2d;color:#e2e8f0;border:1px solid #38bdf8;padding:7px 11px;border-radius:6px;cursor:pointer;font-family:inherit;font-size:11px}
button:hover{background:#38bdf8;color:#04070d}
.big{font-size:32px;font-weight:bold;margin:0 0 4px 0;letter-spacing:.03em}
.kpi{display:flex;justify-content:space-between;padding:4px 0;border-bottom:1px solid #172033;font-size:12px}
.qgrid{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin:8px 0}
.qbox{background:#060b14;border:1px solid #1e293b;border-radius:5px;padding:4px 7px;font-size:11px}
.qrow{display:flex;justify-content:space-between;margin-bottom:3px}
.bar{height:3px;background:#1e293b;border-radius:2px;overflow:hidden}
.bar>i{display:block;height:100%;background:#38bdf8}
.tag{padding:2px 5px;border-radius:4px;margin-right:6px;font-weight:bold;font-size:10px}
.URML_ESTOP_HOLD{background:#7f1d1d;color:#fecaca} .URML_SSM_RAMP{background:#78350f;color:#fde68a} .NOMINAL{background:#14532d;color:#bbf7d0} .SINGULARITY_GUARD{background:#581c87;color:#e9d5ff} .SENSOR_DROPOUT_HOLD{background:#701a75;color:#f5d0fe}
canvas.chart{width:100%;height:130px;flex:none;background:#060b14;border:1px solid #1e293b;border-radius:6px;margin-top:6px}
</style></head><body>
<div class="hdr">
  <div>
    <h1>URML-ARM-GUARD // UR5e 6-DOF INDUSTRIAL DIGITAL TWIN</h1>
    <div class="sub">ISO/TS 15066 Speed &amp; Separation Monitoring · 4-Link Capsule Distance · Yoshikawa Singularity Guard</div>
  </div>
  <div class="badge">LIVE 20 Hz SUPERVISOR</div>
</div>
<div class="grid">
  <div class="card">
    <div id="vp">
      <div class="hud-tl" id="hud">CELL: UR5e-01 · J1–J6 ACTIVE · DRAG TO ORBIT</div>
      <div class="hud-br">
        <button class="cam-btn" onclick="setCam(1.85,2.0,3.1,0.55,0.85,0)">Cell View</button>
        <button class="cam-btn" onclick="setCam(0.4,3.4,0.8,0.45,0.6,0)">Top-Down</button>
        <button class="cam-btn" onclick="setCam(1.05,1.45,1.3,0.35,1.05,0)">Wrist Close-Up</button>
      </div>
    </div>
    <div class="ctrl">
      <button onclick="fetch('/api/toggle/auto')">Auto-Walk / Reset</button>
      <button onclick="fetch('/api/toggle/sprint')">Human Sprint (1.6 m/s)</button>
      <button onclick="fetch('/api/toggle/singularity')">Singularity Test</button>
      <button onclick="fetch('/api/toggle/fault')" style="border-color:#f43f5e">Sensor Dropout</button>
      <span style="font-size:11px;color:#94a3b8;margin-left:auto">Human X: <input type="range" min="0.45" max="2.1" step="0.05" value="1.55" oninput="fetch('/api/human?x='+this.value)" style="width:170px;vertical-align:middle"></span>
    </div>
  </div>
  <div class="card">
    <div style="color:#64748b;font-size:10px;letter-spacing:.08em">ACTIVE SAFETY ZONE</div>
    <div class="big" id="zone" style="color:#a3e635">GREEN</div>
    <div class="kpi"><span>Supervisor Rule</span><b id="rule">NOMINAL</b></div>
    <div class="kpi"><span>Min Link Distance</span><b id="dist">-- m</b></div>
    <div class="kpi"><span>Closest Link</span><b id="link">--</b></div>
    <div class="kpi"><span>Dynamic Sp (Red / Yellow)</span><b id="sp">--</b></div>
    <div class="kpi"><span>Manipulability (w)</span><b id="widx">--</b></div>
    <div class="kpi"><span>Speed Scaling</span><b id="scale">100%</b></div>
    <div class="qgrid" id="qgrid"></div>
    <div style="font-size:10px;color:#64748b;letter-spacing:.05em">TELEMETRY: <span style="color:#38bdf8">DIST(m)</span> · <span style="color:#ef4444">S_p RED(m)</span> · <span style="color:#a3e635">SPEED(%)</span></div>
    <canvas id="chart" class="chart" width="400" height="110"></canvas>
    <div style="margin-top:8px;font-size:10px;color:#64748b;letter-spacing:.05em">DETERMINISTIC EVENT STREAM<div id="ev" style="margin-top:6px;color:#cbd5e1;font-size:11px;line-height:1.6"></div></div>
  </div>
</div>
<script>
const vp=document.getElementById("vp");
const scene=new THREE.Scene(); scene.background=new THREE.Color(0x050911);
scene.fog=new THREE.Fog(0x050911,7,18);
const cam=new THREE.PerspectiveCamera(40,vp.clientWidth/vp.clientHeight,0.05,50);
cam.position.set(1.85,2.0,3.1);
const renderer=new THREE.WebGLRenderer({antialias:true});
renderer.setSize(vp.clientWidth,vp.clientHeight); window.addEventListener("resize",()=>{cam.aspect=vp.clientWidth/vp.clientHeight;cam.updateProjectionMatrix();renderer.setSize(vp.clientWidth,vp.clientHeight);}); renderer.setPixelRatio(Math.min(window.devicePixelRatio,2));
renderer.shadowMap.enabled=true; renderer.shadowMap.type=THREE.PCFSoftShadowMap;
vp.appendChild(renderer.domElement);
const controls=new THREE.OrbitControls(cam,renderer.domElement);
controls.target.set(0.55,0.85,0); controls.enableDamping=true; controls.update();
function setCam(x,y,z,tx,ty,tz){cam.position.set(x,y,z);controls.target.set(tx,ty,tz);controls.update();}

// Studio Industrial Lighting
scene.add(new THREE.HemisphereLight(0xcfe8ff,0x111827,0.75));
const key=new THREE.DirectionalLight(0xffffff,1.25); key.position.set(3.5,6.5,4.2); key.castShadow=true;
key.shadow.mapSize.set(1024,1024); scene.add(key);
const rim=new THREE.DirectionalLight(0x38bdf8,0.8); rim.position.set(-3.5,3.5,-2.5); scene.add(rim);

// Factory Floor & Subtle Hazard Tape Grid
const floor=new THREE.Mesh(new THREE.PlaneGeometry(18,18),new THREE.MeshStandardMaterial({color:0x0a111f,roughness:0.82,metalness:0.12}));
floor.rotation.x=-Math.PI/2; floor.receiveShadow=true; scene.add(floor);
scene.add(new THREE.GridHelper(7,28,0x1e293b,0x0f172a));

// Industrial Optical Workbench (0.78m height) + T-Slot Plate
const TABLE_H=0.78;
const matDarkSteel=new THREE.MeshStandardMaterial({color:0x1e293b,metalness:0.75,roughness:0.35});
const matFrame=new THREE.MeshStandardMaterial({color:0x334155,metalness:0.8,roughness:0.3});
const matYellow=new THREE.MeshStandardMaterial({color:0xfacc15,roughness:0.35,metalness:0.1});
const matBlack=new THREE.MeshStandardMaterial({color:0x0f172a,roughness:0.5});
const topPlate=new THREE.Mesh(new THREE.BoxGeometry(1.05,0.055,1.05),matDarkSteel);
topPlate.position.set(0,TABLE_H-0.0275,0); topPlate.castShadow=true; topPlate.receiveShadow=true; scene.add(topPlate);
const trim=new THREE.Mesh(new THREE.BoxGeometry(1.07,0.018,1.07),new THREE.MeshStandardMaterial({color:0x475569,metalness:0.9,roughness:0.2}));
trim.position.set(0,TABLE_H-0.055,0); scene.add(trim);
[[-0.46,-0.46],[0.46,-0.46],[-0.46,0.46],[0.46,0.46]].forEach(([x,z])=>{
  const l=new THREE.Mesh(new THREE.BoxGeometry(0.055,TABLE_H-0.06,0.055),matFrame);
  l.position.set(x,(TABLE_H-0.06)/2,z); l.castShadow=true; scene.add(l);
  const foot=new THREE.Mesh(new THREE.CylinderGeometry(0.045,0.05,0.02,12),matBlack);
  foot.position.set(x,0.01,z); scene.add(foot);
});
// Pick-and-Place Crates + Workpieces
const mkCrate=(x,z,c)=>{
  const g=new THREE.Group(); g.position.set(x,TABLE_H,z);
  const b=new THREE.Mesh(new THREE.BoxGeometry(0.18,0.08,0.18),new THREE.MeshStandardMaterial({color:c,roughness:0.45}));
  b.position.y=0.04; b.castShadow=true; g.add(b);
  const part=new THREE.Mesh(new THREE.CylinderGeometry(0.032,0.032,0.05,16),new THREE.MeshStandardMaterial({color:0xe2e8f0,metalness:0.85,roughness:0.2}));
  part.position.y=0.095; g.add(part); scene.add(g);
};
mkCrate(0.36,0.30,0x0284c7); mkCrate(0.36,-0.30,0xd97706);

// Striped Safety Bollards + Overhead Safety LiDAR Stanchion
[[-1.15,-1.15],[1.15,-1.15],[-1.15,1.15]].forEach(([x,z])=>{
  const g=new THREE.Group(); g.position.set(x,0,z);
  const post=new THREE.Mesh(new THREE.CylinderGeometry(0.036,0.036,0.72,16),matYellow); post.position.y=0.36; post.castShadow=true;
  const band=new THREE.Mesh(new THREE.CylinderGeometry(0.037,0.037,0.09,16),matBlack); band.position.y=0.56;
  const cap=new THREE.Mesh(new THREE.SphereGeometry(0.036,12,8),matBlack); cap.position.y=0.72;
  g.add(post,band,cap); scene.add(g);
});
// LiDAR Safety Dome Mast
const mast=new THREE.Mesh(new THREE.CylinderGeometry(0.022,0.026,1.65,12),matFrame); mast.position.set(-0.95,0.825,-0.95); scene.add(mast);
const lidar=new THREE.Mesh(new THREE.CylinderGeometry(0.055,0.055,0.07,20),new THREE.MeshStandardMaterial({color:0x0ea5e9,emissive:0x0369a1,emissiveIntensity:0.5}));
lidar.position.set(-0.95,1.68,-0.95); scene.add(lidar);

// Realistic UR5e-Style 6-DOF Cobot (White anodized tubes + Blue joint caps)
const cobot=new THREE.Group(); cobot.position.y=TABLE_H; scene.add(cobot);
const matURWhite=new THREE.MeshStandardMaterial({color:0xe5e7eb,metalness:0.35,roughness:0.28});
const matURBlue=new THREE.MeshStandardMaterial({color:0x0ea5e9,metalness:0.55,roughness:0.25});
const matJointBody=new THREE.MeshStandardMaterial({color:0x374151,metalness:0.8,roughness:0.25});
const ped=new THREE.Mesh(new THREE.CylinderGeometry(0.11,0.145,0.10,24),matFrame); ped.position.y=0.05; cobot.add(ped);
const pedRing=new THREE.Mesh(new THREE.CylinderGeometry(0.09,0.09,0.06,24),matURBlue); pedRing.position.y=0.13; cobot.add(pedRing);

const mkTube=(r)=>new THREE.Mesh(new THREE.CylinderGeometry(r*0.92,r,1,20),matURWhite);
const mkCap=(r)=>new THREE.Mesh(new THREE.CylinderGeometry(r,r,1,12),new THREE.MeshBasicMaterial({color:0x38bdf8,transparent:true,opacity:0.12,depthWrite:false}));
const l1=mkTube(0.048), l2=mkTube(0.039), l3=mkTube(0.030), l4=mkTube(0.023);
const c1=mkCap(0.092), c2=mkCap(0.082), c3=mkCap(0.062);
[l1,l2,l3,l4].forEach(m=>{m.castShadow=true;}); cobot.add(l1,l2,l3,l4,c1,c2,c3);

// Cylindrical Joint Drums with Signature UR Blue End-Caps
const mkDrum=(r,w)=>{
  const g=new THREE.Group();
  const body=new THREE.Mesh(new THREE.CylinderGeometry(r,r,w,20),matJointBody); body.rotation.x=Math.PI/2;
  const cap=new THREE.Mesh(new THREE.CylinderGeometry(r*0.95,r*0.95,w+0.014,20),matURBlue); cap.rotation.x=Math.PI/2;
  g.add(body,cap); return g;
};
const jS=mkDrum(0.062,0.09), jE=mkDrum(0.052,0.08), jW1=mkDrum(0.039,0.068), jW2=mkDrum(0.032,0.055);
cobot.add(jS,jE,jW1,jW2);

// Tool Flange Status Halo + Animated Parallel Gripper
const gripper=new THREE.Group();
const halo=new THREE.Mesh(new THREE.TorusGeometry(0.036,0.008,10,24),new THREE.MeshBasicMaterial({color:0xa3e635}));
halo.rotation.x=Math.PI/2;
const fBase=new THREE.Mesh(new THREE.BoxGeometry(0.045,0.032,0.078),matDarkSteel); fBase.position.y=-0.02;
const fL=new THREE.Mesh(new THREE.BoxGeometry(0.012,0.068,0.016),matURWhite);
const fR=fL.clone(); fL.position.set(0,-0.06,0.028); fR.position.set(0,-0.06,-0.028);
gripper.add(halo,fBase,fL,fR); cobot.add(gripper);

// Distance-to-Link Laser Line
const lineGeo=new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(),new THREE.Vector3()]);
const lineMat=new THREE.LineBasicMaterial({color:0xa3e635});
const distLine=new THREE.Line(lineGeo,lineMat); scene.add(distLine);

// Articulated Human Operator with Boots, Reflective Vest & Hard-Hat
const human=new THREE.Group();
const mSkin=new THREE.MeshStandardMaterial({color:0xe2b49a,roughness:0.6});
const mVest=new THREE.MeshStandardMaterial({color:0xf97316,roughness:0.5});
const mRefl=new THREE.MeshBasicMaterial({color:0xf1f5f9});
const mPants=new THREE.MeshStandardMaterial({color:0x1e293b,roughness:0.8});
const torso=new THREE.Mesh(new THREE.CylinderGeometry(0.145,0.125,0.46,18),mVest); torso.position.y=0.96; torso.castShadow=true;
const s1=new THREE.Mesh(new THREE.CylinderGeometry(0.143,0.14,0.045,18),mRefl); s1.position.y=0.90;
const s2=new THREE.Mesh(new THREE.CylinderGeometry(0.146,0.143,0.035,18),mRefl); s2.position.y=1.02;
const head=new THREE.Mesh(new THREE.SphereGeometry(0.105,18,18),mSkin); head.position.y=1.34; head.castShadow=true;
const hat=new THREE.Mesh(new THREE.SphereGeometry(0.116,18,12,0,Math.PI*2,0,Math.PI*0.56),matYellow); hat.position.y=1.37;
const brim=new THREE.Mesh(new THREE.CylinderGeometry(0.132,0.132,0.014,18),matYellow); brim.position.set(-0.02,1.36,0);
const legG=new THREE.CylinderGeometry(0.056,0.046,0.68,14);
const bootG=new THREE.BoxGeometry(0.15,0.06,0.085);
const legL=new THREE.Group(); const lLm=new THREE.Mesh(legG,mPants); lLm.position.y=-0.34; const bL=new THREE.Mesh(bootG,matBlack); bL.position.set(-0.02,-0.68,0); legL.add(lLm,bL); legL.position.set(0,0.72,0.075);
const legR=new THREE.Group(); const lRm=new THREE.Mesh(legG,mPants); lRm.position.y=-0.34; const bR=new THREE.Mesh(bootG,matBlack); bR.position.set(-0.02,-0.68,0); legR.add(lRm,bR); legR.position.set(0,0.72,-0.075);
const armG=new THREE.CylinderGeometry(0.042,0.036,0.44,12);
const armL=new THREE.Mesh(armG,mVest); armL.position.set(0,0.92,0.195);
const armR=new THREE.Mesh(armG,mVest); armR.position.set(0,0.92,-0.195);
human.add(torso,s1,s2,head,hat,brim,legL,legR,armL,armR); scene.add(human);

// Dynamic ISO/TS 15066 Floor Rings
const mkRing=(r,c)=>{const m=new THREE.Mesh(new THREE.RingGeometry(r-0.024,r,64),new THREE.MeshBasicMaterial({color:c,side:THREE.DoubleSide,transparent:true,opacity:0.85})); m.rotation.x=-Math.PI/2; m.position.y=0.012; return m;};
const redRing=mkRing(0.37,0xef4444), yelRing=mkRing(0.92,0xfacc15); scene.add(redRing,yelRing);

function orient(mesh,a,b){
  const v1=new THREE.Vector3(a[0],a[2],-a[1]), v2=new THREE.Vector3(b[0],b[2],-b[1]);
  const dir=new THREE.Vector3().subVectors(v2,v1); const len=Math.max(0.001,dir.length());
  mesh.position.copy(v1).add(v2).multiplyScalar(0.5); mesh.scale.set(1,len,1);
  mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0,1,0),dir.normalize());
}

const histD=[], histSp=[], histV=[];
function drawChart(){
  const c=document.getElementById("chart"), ctx=c.getContext("2d");
  ctx.clearRect(0,0,c.width,c.height);
  ctx.strokeStyle="#132035"; ctx.lineWidth=1;
  for(let y=22;y<c.height;y+=22){ctx.beginPath();ctx.moveTo(0,y);ctx.lineTo(c.width,y);ctx.stroke();}
  const plot=(arr,col,maxV)=>{
    ctx.strokeStyle=col; ctx.lineWidth=2; ctx.beginPath();
    arr.forEach((v,i)=>{const x=i*(c.width/60), y=c.height-Math.min(1,v/maxV)*(c.height-10)-5; if(i===0) ctx.moveTo(x,y); else ctx.lineTo(x,y);});
    ctx.stroke();
  };
  plot(histV,"#a3e635",1.1); plot(histSp,"#ef4444",2.2); plot(histD,"#38bdf8",2.2);
}

let walkPhase=0;
async function tick(){
  const d=await (await fetch("/api/state")).json();
  const col=d.zone==="RED"?"#ef4444":d.zone==="YELLOW"?"#facc15":"#a3e635";
  document.getElementById("zone").textContent=d.zone; document.getElementById("zone").style.color=col;
  document.getElementById("rule").textContent=d.rule;
  document.getElementById("dist").textContent=d.dist_m+" m";
  document.getElementById("link").textContent=d.closest_link;
  document.getElementById("sp").textContent=d.sp_red_m+" / "+d.sp_yellow_m+" m";
  document.getElementById("widx").textContent=d.manipulability;
  document.getElementById("scale").textContent=Math.round(d.scale*100)+"%";
  document.getElementById("qgrid").innerHTML=d.q.map((v,i)=>{
    const pct=Math.min(100,Math.max(4,(Math.abs(v)/3.14)*100));
    return `<div class="qbox"><div class="qrow"><span style="color:#64748b">J${i+1}</span><b>${v.toFixed(2)}</b></div><div class="bar"><i style="width:${pct}%"></i></div></div>`;
  }).join("");
  orient(l1,d.pts[1],d.pts[2]); orient(l2,d.pts[2],d.pts[3]);
  orient(l3,d.pts[3],d.pts[4]); orient(l4,d.pts[4],d.pts[5]);
  orient(c1,d.pts[1],d.pts[2]); orient(c2,d.pts[2],d.pts[3]); orient(c3,d.pts[3],d.pts[5]);
  [c1,c2,c3].forEach(m=>m.material.color.set(col));
  jS.position.set(d.pts[1][0],d.pts[1][2],-d.pts[1][1]); jS.rotation.y=d.q[0];
  jE.position.set(d.pts[2][0],d.pts[2][2],-d.pts[2][1]); jE.rotation.y=d.q[0];
  jW1.position.set(d.pts[3][0],d.pts[3][2],-d.pts[3][1]); jW1.rotation.y=d.q[0];
  jW2.position.set(d.pts[4][0],d.pts[4][2],-d.pts[4][1]); jW2.rotation.y=d.q[0];
  gripper.position.set(d.pts[5][0],d.pts[5][2],-d.pts[5][1]);
  gripper.rotation.y=d.q[5];
  const jaw=0.022+0.010*Math.sin(d.t*3.0); fL.position.z=jaw; fR.position.z=-jaw;
  halo.material.color.set(col);
  human.position.set(d.human_x,0,-d.human_y);
  human.rotation.y=d.diry>0?Math.PI:0;
  if(d.human_speed>0){
    walkPhase+=d.human_speed*0.28;
    const sw=Math.sin(walkPhase)*0.42;
    legL.rotation.z=sw; legR.rotation.z=-sw; armL.rotation.z=-sw*0.65; armR.rotation.z=sw*0.65;
  }
  const idxMap={UPPER_ARM:2,FOREARM:3,WRIST:4,TOOL_TCP:5};
  const lp=d.pts[idxMap[d.closest_link]||3];
  lineGeo.setFromPoints([new THREE.Vector3(lp[0],lp[2]+TABLE_H,-lp[1]),new THREE.Vector3(d.human_x,0.95,-d.human_y)]);
  lineMat.color.set(col);
  redRing.scale.setScalar(d.sp_red_m/0.37); yelRing.scale.setScalar(d.sp_yellow_m/0.92);
  histD.push(d.dist_m); histSp.push(d.sp_red_m); histV.push(d.scale);
  if(histD.length>61){histD.shift(); histSp.shift(); histV.shift();}
  drawChart();
  document.getElementById("ev").innerHTML=d.events.map(e=>`<div style="margin:3px 0">${e.ts} <span class="tag ${e.tag}">${e.tag}</span> ${e.msg}</div>`).join("");
  controls.update(); renderer.render(scene,cam);
}
setInterval(tick,55); tick();
</script></body></html>"""

@app.get("/", response_class=HTMLResponse)
def index(): return HTML

if __name__ == "__main__":
    uvicorn.run(app, host="0.0.0.0", port=8003, log_level="error")
