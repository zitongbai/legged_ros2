"""Local four-step calibration UI. Only explicit confirmation writes YAML."""

from http.server import BaseHTTPRequestHandler, HTTPServer
import json
from pathlib import Path

import numpy as np
from recorder import arguments, energy, lever_arm_observability, Recorder
from solver import save_yaml, solve


PAGE = """<!doctype html><html lang="zh"><meta charset="utf-8">
<title>雷达外参标定</title>
<style>
body{font:16px/1.6 system-ui;color:#17283a;background:#f2f5f8;margin:3em auto;max-width:840px}
section{padding:16px 24px;margin:14px;background:white;border-radius:12px}
h2{font-size:18px}
button{background:#185885;color:white;padding:10px 18px;border:0;border-radius:6px}
select{font:inherit;padding:4px}button:disabled{opacity:.45}progress{width:85%;accent-color:#218773}canvas{width:100%}
pre{white-space:pre-wrap}#path{overflow-wrap:anywhere}#error{color:#b23224}
</style><h1>雷达外参标定</h1>
<section><h2>1　检查数据源</h2><div id="status"></div>
<label>标定模式 <select id="mode">
<option value="cad_prior">cad_prior · CAD 软约束</option>
<option value="full">full · 自由求解</option>
<option value="rotation_only">rotation_only · 仅旋转</option>
</select></label></section>
<section><h2>2　三轴激励</h2>依次绕三个轴转动，改变转速。进度条表示累计角速度能量，仅供参考。
<div id="bars"></div><p id="lever"></p><button id="fit" disabled>结束采集并求解</button></section>
<section><h2>3　检查对齐结果</h2>
<span style="color:#185885">机身 IMU</span>　<span style="color:#dc6526">校正后的雷达</span>
<p>角速度（rad/s）</p><canvas id="gyro" width="780" height="300"></canvas>
<div hidden id="accPanel">杆臂与零偏补偿后的比力（m/s²）
<canvas id="acc" width="780" height="300"></canvas></div>
<strong id="warning"></strong>
<pre id="report"></pre><div id="error"></div></section>
<section><h2>4　保存固定外参</h2>
<span id="notice"></span>确认三轴波形重合并核对输出路径后再保存。
<div id="path"><div id="record"></div><div id="output"></div></div>
<button id="save" disabled>确认写入 YAML</button></section>
<script>
const el=id=>document.getElementById(id);
async function request(path,body) {
 const res=await fetch('/'+path,body?{method:'POST',body:JSON.stringify(body),
  headers:{'X-Calibration':'1','Content-Type':'application/json'}}:{});
 const data=await res.json();
 if(!res.ok)throw Error(data.error);
 return data;
}
function plot(id,rows,offset){
 const g=el(id).getContext('2d');
 g.clearRect(0,0,780,300);
 for(let i=0;i<3;i++){
   const peak=Math.max(.01,...rows.map(r=>Math.max(Math.abs(r[i+offset]),Math.abs(r[i+offset+3]))));
   g.fillText('XYZ'[i]+' ±'+peak.toFixed(2),2,50+100*i);
   for(let j=0;j<2;j++){
     g.beginPath();g.strokeStyle=j?'#dc6526':'#185885';g.setLineDash(j?[5,3]:[]);
     rows.forEach((r,k)=>g.lineTo(55+720*k/(rows.length-1),50+100*i-43*r[i+offset+j*3]/peak));
     g.stroke();
   }
 }
}
async function refresh(){
 try{
  const d=await request('status');
  el('status').textContent=d.count.map((n,k)=>(n?'🟢 ':'🔴 ')+d.frames[k]+' '+n+' 帧').join('　');
  el('bars').innerHTML=d.energy.map((e,k)=>
    'XYZ'[k]+' <progress max="1" value="'+e+'"></progress> '+
    e.toFixed(2)).join('<br>');
  const obs=d.observability;
  el('lever').textContent=obs?'机身预估平移标准差 XYZ（mm）　'+
    obs.translation_std_mm.map(v=>v===null?'不可观':v.toFixed(1)).join(' / ')+
    (obs.translation_observable?'　已达到自由解门槛，最终以双路重叠段为准':'　需要多轴变速旋转'):
    !d.count.every(n=>n>=20)?'等待双 IMU 数据':'里程计或旧录制文件只能选择 rotation_only';
  el('record').textContent=(d.replay?'回放输入　':'录制文件　')+d.record;
  el('output').textContent='标定结果　'+d.path;
  el('fit').disabled=!d.count.every(n=>n>=20);
 }catch(e){el('error').textContent=e.message}
}
const mode=el('mode');
function reset(){
 el('notice').textContent=mode.value==='rotation_only'?'平移沿用 CAD。':'同时写入校准后的 XYZ 与 RPY。';
 el('save').disabled=true;el('save').textContent='确认写入 YAML';
 el('report').textContent='';el('warning').textContent='';el('error').textContent='';
 el('accPanel').hidden=true;el('gyro').getContext('2d').clearRect(0,0,780,300);
}
mode.onchange=reset;reset();
let timer=setInterval(refresh,600);refresh();
el('fit').onclick=async()=>{
 reset();clearInterval(timer);mode.disabled=true;el('fit').disabled=true;
 try{
  const d=await request('solve',{mode:mode.value});
  plot('gyro',d.curves,1);
  if(d.report.acc_rms_m_s2){el('accPanel').hidden=false;plot('acc',d.curves,7)}
  if(!d.report.rotation_observable)el('warning').textContent='旋转激励不足，姿态或时差可能不可靠。';
  if(d.report.translation_observable===false)el('warning').textContent+=' 平移激励不足，结果受 CAD 先验约束。';
  el('report').textContent=JSON.stringify(d.report,null,2);
  el('save').disabled=false;
 }catch(e){el('error').textContent=e.message;timer=setInterval(refresh,600)}
 finally{mode.disabled=false;el('fit').disabled=false}
};
el('save').onclick=async()=>{
 try{await request('save',{});el('save').textContent='已保存';el('save').disabled=true}
 catch(e){el('error').textContent=e.message}
};
</script></html>"""


class Handler(BaseHTTPRequestHandler):
    def reply(self, body, code=200):
        html = isinstance(body, str)
        content = (body if html else json.dumps(body, allow_nan=False)).encode()
        self.send_response(code)
        kind = 'text/html; charset=utf-8' if html else 'application/json'
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(content)))
        self.end_headers()
        self.wfile.write(content)

    def do_GET(self):
        if self.path == '/':
            return self.reply(PAGE)
        if self.path == '/status':
            data = recorder.data()
            dual = bool(len(data['robot_imu']) and len(data['lidar_imu']))
            obs = lever_arm_observability(data['robot_imu']) if dual else None
            return self.reply(dict(frames=recorder.frames, count=list(map(len, recorder.rows)),
                                   energy=energy(data['robot_gyro']), observability=obs,
                                   replay=bool(args.input),
                                   record=str((args.input or recorder.record_path).resolve()),
                                   path=str(args.output.resolve())))
        self.send_error(404)

    def do_POST(self):
        if self.headers.get('X-Calibration') != '1':
            return self.send_error(403)
        try:
            if self.path == '/solve':
                self.server.result = None
                body = json.loads(self.rfile.read(int(self.headers.get('Content-Length', 0))) or '{}')
                if not isinstance(body, dict):
                    raise ValueError('Expected a JSON object')
                if not args.input:
                    recorder.save()
                result, report, curves = solve(recorder.data(), recorder.cad,
                                               mode=body.get('mode', 'cad_prior'))
                self.server.result = result
                return self.reply(dict(report=report, curves=curves))
            if self.path == '/save' and self.server.result:
                save_yaml(args.output, self.server.result)
                return self.reply(dict(saved=True))
            self.reply(dict(error='Solve first'), 400)
        except (ValueError, OSError, np.linalg.LinAlgError) as exc:
            self.reply(dict(error=str(exc)), 400)


if __name__ == '__main__':
    parser = arguments()
    parser.add_argument('--output', type=Path,
                        help='Override work_dirs/calibration/<robot>/<timestamp>/lidar_extrinsics.yaml')
    parser.add_argument('--port', type=int, default=8765)
    args = parser.parse_args()
    recorder = Recorder(args)
    args.output = args.output or recorder.run_dir / 'lidar_extrinsics.yaml'
    recorder.open()
    with HTTPServer(('127.0.0.1', args.port), Handler) as server:
        server.result = None
        print(f'http://127.0.0.1:{args.port}', flush=True)
        print(f'Calibration YAML will be saved to {args.output.resolve()}', flush=True)
        try:
            while not args.input and server.result is None:
                server.timeout = 0
                server.handle_request()
                recorder.spin()
            server.serve_forever()
        except KeyboardInterrupt:
            pass
