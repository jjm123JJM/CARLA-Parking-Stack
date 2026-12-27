"""本地独立 HTML 汇总，离线浏览，不嵌入原始帧或计算机路径。"""
import json


def render(out, summary, rows):
    data = json.dumps([summary, rows], ensure_ascii=False, allow_nan=False).replace(
        "<", r"\u003c"
    )
    (out / "index.html").write_text(PAGE.replace("__PAYLOAD__", data), encoding="utf8")


PAGE = """<!doctype html>
<html lang="zh"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>CARLA-Parking-Stack | 48 次闭环</title>
<style>
body{background:#f3f6f8;color:#122f45;font:15px/1.6 system-ui;margin:3vw auto;padding:0 3vw;max-width:1220px}
a{color:#006960}article{padding:20px;margin-top:18px;background:white;border-radius:14px;overflow:auto}
h1{font-size:clamp(24px,4vw,42px);margin:.2em 0}h2{margin:0 0 10px}
table{width:100%;white-space:nowrap;font-variant-numeric:tabular-nums;border-collapse:collapse}
td,th{text-align:right;padding:8px 10px;border-bottom:1px solid #dae2e6}td:first-child,th:first-child{text-align:left}
th{color:#476072}tr:hover{background:#f1f8f7}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(175px,1fr));gap:10px}
.grid div{background:#133347;color:white;padding:16px 20px;border-radius:12px}
strong{font-size:28px;display:block}button,select{padding:7px 14px;border:1px solid #b5c7d3;border-radius:6px;background:white;color:inherit;margin:5px}
.good{color:#007469}.bad{color:#ad390f}
meter{width:100px;accent-color:teal}small{color:#506879}
</style>
<header>CARLA-Parking-Stack　 /　 Town05_Opt　 /　 CARLA 0.9.16</header>
<h1>自动泊车 · 48 次闭环与离线扰动</h1>
<p>同一通道，8 个条件 × 2 种方法 × 3 次重复。相同场景的重复仅反映本次波动。保持停车与泊入分别计分。</p>
<div class="grid" id="cards"></div>
<p><a href="preview.html">抽查弱标签</a>　<a href="runs.csv">逐次 CSV</a>　<a href="summary.json">统计 JSON</a>　<a href="index.jsonl">样本索引</a>　<a href="labels.json">20 个弱标注</a>　<a href="../../benchmarks/native-comparison/report.html">原生配对</a>　<a href="../../benchmarks/offsets-comparison/report.html">扰动配对</a></p>
<article><h2>01　实际闭环</h2><div id="cases"></div>
<p>搜索失败含预算耗尽及换向条件不满足。NO_TARGET 在干预前结束，不计作受阻安全保持。仅未知和含障碍按首次规划被细网格拒绝的路径计数。后轴误差只对有泊入终态的运行给出。总通过数含持续阻挡。</p>
<label>场景<select id="case"></select></label><label>结果<select id="result"><option value="">全部</option><option>FAIL</option><option>PASS</option><option>ERROR</option></select></label>
<div id="runs"></div></article>
<article><h2>02　停稳时的感知与决策</h2><div id="geo"></div>
<p>入口和角点仅计算匹配对。参考为人工复测，约 10 cm 容差。计入完整落在网格内的参考框，未剔除外物遮挡。危险误放指已标占用位被判断为空闲。</p>
<h3>同一批 baseline 记录的首次规划消融</h3><div id="ablation"></div>
<p>保持检测、占用和地图一致。边界项含证据不足转未知，风险项再调整目标与分边余量。末列比较同一次回放的编号，非跨会话跟踪。可行目标数不等于实际泊入成功数。</p></article>
<article><h2>03　传感器压力回放</h2><p>每次搜位末帧分别扰动。改变侧相机标定俯仰，或对融合图作数字增益。雷达独立删点，以固定标注框考察单帧证据。表中为离线比例。</p>
<div id="camera"></div><h3>激光雷达</h3><div id="lidar"></div></article>
<article><h2>04　定位与终态敏感性</h2><p>固定已行驶轨迹，从首次规划时刻开始注入定位误差。只计算有后续运动记录的任务。位置、后轴偏差和速度取各次指标中位数。超预算指误差本身达到 5 cm 或 2°。超速指差分估计超过 2.5 m/s，车辆没有重新执行。</p><div id="nav"></div>
<h3>定位扰动如何影响搜位地图</h3><p>首行比较在线密集图与未注噪的稀疏重建图。其余行均以同采样无注噪地图为参照。占用变空闲反映相对不一致，并非真实漏障数。</p><div id="maps"></div><h3>参考几何余量首次低于 8 cm 的残差</h3><div id="margin"></div>
<p>在实测终点独立平移或旋转后轴，步长 5 mm 或 0.1°。仅考察标注框几何，实际绝对精度受标注误差限制。</p></article>
<script>
const [s,rows]=__PAYLOAD__;
const $=id=>document.getElementById(id),v=s.variants,d=s.dataset;
const fmt=(x,m=1)=>x==null?'—':(x*m).toFixed(2);
const rate=(n,t)=>t?'<meter min="0" max="'+t+'" value="'+n+'"></meter> '+n+'/'+t:'—';
function table(id,head,body){$(id).innerHTML='<table><thead><tr>'+head.split('|').map(x=>'<th>'+x+'</th>').join('')+'</tr></thead><tbody>'+body.map(r=>'<tr>'+r.map(c=>'<td>'+c+'</td>').join('')+'</tr>').join('')+'</tbody></table>'}
const methods=['baseline','robust'];
$('cards').innerHTML=[...methods.map(k=>[k+' 通过',v[k].all_cases.passed+'/24']),['碰撞运行',rows.filter(r=>r.collisions>0).length+'/'+rows.filter(r=>r.collisions!=null).length],['同步关键帧',d.frames],['搜索监督帧',d.search]].map(([k,x])=>'<div>'+k+'<strong>'+x+'</strong></div>').join('');
const names={clear:'晴天',crossing:'行人横穿',persistent:'持续阻挡',overcast:'阴天',left:'向左 20 cm',right:'向右 20 cm',yaw_minus:'航向 −3°',yaw_plus:'航向 +3°'};
table('cases','条件|baseline 通过|robust 通过|基线无解|默认无解|基线触发干预|默认触发干预',Object.entries(s.cases).map(([k,c])=>[names[k],...methods.map(m=>rate(c[m].all_cases.passed,3)),...methods.map(m=>rows.filter(r=>r.case==k&&r.variant==m&&r.outcome=='NO_TARGET').length),...methods.map(m=>rows.filter(r=>r.case==k&&r.variant==m&&r.intervention_triggered).length)]));
$('case').add(new Option('全部',''));for(const k of Object.keys(s.cases))$('case').add(new Option(names[k],k));
function show(){table('runs','证据|方法|判定|终态或失败环节|停车横偏 cm|航向偏差 °|初检侧线 / 拟合入口 °|空闲 / 可行|仅未知 / 含障碍|后轴 cm|相对目标 / 参考轴 °|参考余量 cm|最慢规划 ms|碰撞',rows.filter(r=>(!$('case').value||r.case==$('case').value)&&(!$('result').value||r.status==$('result').value)).map(r=>{
 const base='../../benchmarks/'+r.suite+(r.variant=='robust'?'-robust':'')+'/'+r.id+'/';
 return ['<a href="'+base+'scenario.json">'+r.id+'</a> '+(r.outcome?'<a href="'+base+'decisions.json">决策</a>':'<a href="'+base+'failure.txt">错误</a>'),r.variant,'<b class="'+(r.status=='PASS'?'good':'bad')+'">'+r.status+'</b>',r.stage,fmt(r.search_end_lateral_m,100),fmt(r.search_end_yaw_deg),fmt(r.raw_side_deg)+' / '+fmt(r.fit_entry_deg),r.free_candidates+' / '+r.accepted,fmt(r.position_m,100),fmt(r.heading_deg)+' / '+fmt(r.axis_deg),fmt(r.margin_m,100),fmt(r.planning_ms),r.collisions??'—']}))}
$('case').onchange=$('result').onchange=show;show();
table('geo','方案|参考匹配|检出中匹配|正确空闲|危险误放|平均 IoU|入口 cm|角点 cm|方向 °',methods.map(k=>{let a=v[k];return [k,rate(a.matched,a.eligible),rate(a.matched,a.detected),rate(a.correct_free,a.free),a.false_free,fmt(a.mean_iou),fmt(a.mean_entry_m,100),fmt(a.mean_corner_m,100),fmt(a.mean_angle_deg)]}));
table('ablation','处理项|有可行解|通过候选总数|余量拒绝总数|相对上一项选择改变',Object.entries(s.ablation).map(([k,x])=>[k,rate(x.solved,x.n),x.accepted,x.margin,x.changed??'—']));
table('camera','亮度倍率|俯仰偏差 °|空位匹配|匹配平均 IoU|零匹配帧',s.stress.camera.map(r=>[r.gain,r.pitch_deg,rate(r.hits,r.eligible),fmt(r.hits?r.iou_sum/r.hits:null),r.empty+'/'+r.n]));
table('lidar','删点率|空闲证据|占用证据|误放',s.stress.lidar.map(r=>[r.drop*100+'%',rate(r.free_support,r.free),rate(r.occupied_support,r.occupied),r.false_free]));
table('nav','扰动|数值|位置 RMSE cm|相对 RMSE cm|后轴 P95 cm|速度峰值 m/s|超速|超预算',s.stress.localization.map(r=>[({drift_m:'横向漂移 m',drift_deg:'航向漂移 °',sigma:'白噪声 σ m',latency:'延迟 s'})[r.model],r.level,fmt(r.position_rmse_m,100),fmt(r.relative_rmse_m,100),fmt(r.rear_p95_m,100),fmt(r.speed_peak),r.overspeed+'/'+r.n,r.outside+'/'+r.n]));
table('maps','扰动|数值|障碍 IoU 中位|变化格数中位|原占用变空闲 / 原占用',s.stress.maps.map(r=>[r.model,r.level,fmt(r.median_iou),r.changed_median,r.flipped+'/'+r.occupied]));
table('margin','残差方向|有边界次数|最小值|中位数|最大值',['long_m_minus','long_m_plus','lat_m_minus','lat_m_plus','yaw_deg_minus','yaw_deg_plus'].map(k=>{let a=rows.map(r=>r.sensitivity?.[k]).filter(x=>x!=null).sort((x,y)=>x-y),n=a.length;return [k,n,fmt(a[0],1),n?fmt((a[Math.floor(n/2)]+a[Math.floor((n-1)/2)])/2):'—',fmt(a[n-1])]}));
</script></html>"""
