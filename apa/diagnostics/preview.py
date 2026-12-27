"""抽查训练加载器实际输出。网页端叠加监督区域，原图与标签独立保存。"""
import json
import cv2
from apa.diagnostics.dataset import model_example
from apa.evaluation.benchmark import load


def overlay(mask):
    import numpy as np

    rgba = np.zeros((*mask.shape, 4), np.uint8)
    rgba[mask == 1] = (92, 173, 255, 255)
    rgba[mask == 0] = (213, 237, 116, 150)
    return rgba


def preview(out, root):
    latest = {}
    with (out / "index.jsonl").open(encoding="utf8") as stream:
        for line in stream:
            item = json.loads(line)
            if item["supervised"]:
                latest[item["session"]] = item
    records = []
    folder = out / "preview"
    folder.mkdir()
    for i, item in enumerate(latest.values()):
        batch = item["path"].split("/")[0]
        pair = model_example(root, item, load(root / batch / "inputs.json"), bev=True)
        if pair is None:
            continue
        x, y = pair
        for key, array in [
            ("bev", x["bev"][::-1].transpose(1, 2, 0)),
            ("overlay", overlay(y["weak_mask"])),
        ]:
            cv2.imencode(".png", array)[1].tofile(folder / f"{i}_{key}.png")
        records.append(
            [i, batch, item["run"], item["frame"], [s["id"] for s in y["slots"]]]
        )
    data = json.dumps(records).replace("<", r"\u003c")
    (out / "preview.html").write_text(PAGE.replace("__DATA__", data), encoding="utf8")


PAGE = """<!doctype html><html lang="zh"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>搜位样本抽检</title>
<style>
body{background:#102138;color:#eff6ff;font:16px/1.7 system-ui;width:min(95%,800px);margin:2em auto}
a,b{color:#74edd5}strong{color:#ffad5c}select,input{font:inherit;accent-color:#74edd5}
div{position:relative;width:min(100%,70vh);margin:auto}img,canvas{width:100%;display:block}
canvas{position:absolute;inset:0}select{max-width:100%}
</style>
<a href="index.html">← 闭环实验报告</a><h1>搜位末帧 · 监督区域抽查</h1>
<select id="sample"></select>　<label>叠加强度 <input id="opacity" type="range" min="0" max="100" value="60"></label>
<p id="info"></p>
<div><img id="bev" alt="环视鸟瞰图"><canvas id="mask" width="500" height="500"></canvas></div>
<p><strong>橙色为侧线带</strong>，<b>青色为车位内部</b>，透明区域忽略。上方为车头，边长 20 m。未扣除外部遮挡。拖动滑块至零查看输入。</p>
<script>
const items=__DATA__,el=k=>document.getElementById(k),sel=el('sample'),canvas=el('mask');
items.forEach(([i,b,r,f],j)=>sel.add(new Option(b+' / '+r+' / '+f,j)));
el('opacity').oninput=()=>canvas.style.opacity=el('opacity').value/100;
el('opacity').oninput();
sel.onchange=()=>{
 if(!items.length){el('info').textContent='没有可用样本';return}
 const [i,b,r,f,slots]=items[sel.selectedIndex],im=new Image();
 el('info').textContent='静态空位　'+slots.join(' · ');
 el('bev').src='preview/'+i+'_bev.png';

 canvas.style.visibility='hidden';
 im.onload=()=>{
 if(items[sel.selectedIndex][0]!==i)return;
 const ctx=canvas.getContext('2d');
 ctx.clearRect(0,0,canvas.width,canvas.height);
 ctx.drawImage(im,0,0);
 canvas.style.visibility='visible';
 };
 im.src='preview/'+i+'_overlay.png';
};sel.onchange();
</script></html>"""
