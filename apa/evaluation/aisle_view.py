"""从遥测生成本地俯视回放。仅作运行后审计。"""
import json
import numpy as np
from apa.evaluation.benchmark import load
from apa.localization import rear_pose
from apa.planning.motion import footprint
from apa.scenarios.catalog import record


def render(folder, rows, inputs):
    static = record("maps", "town05_parked")
    runs = []
    for r in rows:
        if r.get("outcome") != "PARKED" or "min_gap_m" not in r:
            continue
        f = folder / r["id"]
        t = load(f / "telemetry.json")
        start = load(f / "summary.json")["events"][0]["frame"] - t["log"][0]["frame"]
        rear = np.stack(
            [
                rear_pose(p, np.zeros(3), inputs["config"]["rig"])
                for p in np.asarray(t["truth"][start:])
            ]
        )
        boxes = footprint(rear, inputs["config"]["rig"])
        runs.append(
            dict(
                name=r["id"],
                target=r["reference"],
                gap=r["min_gap_m"],
                area=r["max_other_m2"],
                bodies=boxes.round(4).tolist(),
                path=rear[:, :2].round(4).tolist(),
                phase=[x["phase"] for x in t["log"][start:]],
                parked={**static, **load(f / "parked_actors.json")},
            )
        )
    data = json.dumps([inputs["reference"]["slots"], runs], allow_nan=False).replace(
        "<", r"\u003c"
    )
    (folder / "maneuvers.html").write_text(
        PAGE.replace("__DATA__", data), encoding="utf8"
    )


PAGE = """<!doctype html><html lang="zh"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Town05 | 车身与邻位</title>
<style>body{background:#10202f;color:#eee;max-width:740px;margin:2vh auto;padding:0 12px;font:16px/1.6 system-ui}canvas{width:100%;max-height:68vh;object-fit:contain}button,select{font:inherit;padding:4px 10px}input{width:100%;accent-color:#5de6bf}a{color:#5de6bf}</style>
<a href="report.html">← 全部结果</a><h2>车身扫掠 · 泊入终态回放</h2>
<select id="case"></select> <button id="go">播放 / 暂停</button> <span id="status"></span>
<canvas width="750" height="840" id="view"></canvas>
<input id="time" type="range" min="0" value="0"><p id="metrics"></p>
<p>俯视真值，从搜位停车起算。青色为目标，灰色为停放车辆，蓝线为前进，橙线为倒车。路径表示后轴中心。拖动查看车身与标线关系。</p>
<script>
const [slots,runs]=__DATA__, el=k=>document.getElementById(k),sel=el('case'),t=el('time'),ctx=el('view').getContext('2d');
const xy=([x,y])=>[375-36*(x+1.5),420-36*(y+27.5)];
function poly(q,fill,line){
ctx.beginPath();q.forEach((p,i)=>i?ctx.lineTo(...xy(p)):ctx.moveTo(...xy(p)));ctx.closePath();
ctx.fillStyle=fill;ctx.fill();ctx.strokeStyle=line;ctx.stroke()}
function hull(q){
const a=q.slice().sort((a,b)=>a[0]-b[0]||a[1]-b[1]);
function half(points){let s=[];for(const p of points){while(s.length>=2){let [u,v]=s.slice(-2);if((v[0]-u[0])*(p[1]-u[1])>(v[1]-u[1])*(p[0]-u[0]))break;s.pop()}s.push(p)}return s.slice(0,-1)}
return half(a).concat(half(a.reverse()))}
let timer=null;
function draw(){
let r=runs[sel.selectedIndex],i=Number(t.value);ctx.clearRect(0,0,750,840);
ctx.lineWidth=1.5;for(const s of slots)poly(s.corners,s.id===r.target?'#115a51':'#1a3044','#7695ac');
for(let q of Object.values(r.parked))poly(hull(q),'#53667c','#9ab1be');
ctx.fillStyle='white';ctx.font='15px system-ui';for(let s of slots)ctx.fillText(s.id,...xy(s.corners.reduce((a,p)=>[a[0]+p[0]/4,a[1]+p[1]/4],[0,0])));
ctx.lineWidth=3;for(let j=1;j<=i;j++){ctx.beginPath();ctx.moveTo(...xy(r.path[j-1]));ctx.lineTo(...xy(r.path[j]));ctx.strokeStyle=r.phase[j]==='REVERSE'?'#ffad56':'#67bcff';ctx.stroke()}
poly(r.bodies[i],'#52eac770','#76f9df');
ctx.fillStyle='white';ctx.beginPath();ctx.arc(...xy(r.path[i]),5,0,7);ctx.fill();
el('status').textContent=(i*.05).toFixed(2)+' s · '+r.phase[i];
el('metrics').textContent='全程最小车距 '+(100*r.gap).toFixed(1)+' cm　最大单邻位侵占 '+r.area.toFixed(4)+' ㎡'}
function pause(){clearInterval(timer);timer=null}
runs.forEach(r=>sel.add(new Option(r.name)));
sel.onchange=()=>{pause();t.max=runs[sel.selectedIndex].path.length-1;t.value=t.max;draw()};
t.oninput=()=>{pause();draw()};el('go').onclick=()=>{if(timer)return pause();if(t.value===t.max)t.value=0;timer=setInterval(()=>{t.value=Number(t.value)+1;draw();if(t.value===t.max)pause()},50)};
if(runs.length)sel.onchange();else document.body.textContent='无到达泊入终态的轨迹';
</script></html>"""
