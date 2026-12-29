'use strict';
const $=id=>document.getElementById(id);
const colors=['#3887ff','#16bda5','#e99936'], labels=['X','Y','Z'];
const fields=['x','y','z'].map($), keys=[...document.querySelectorAll('[data-j]'),$('move')];
let order=0, state={}, token='', hold='', pressing=null, plan=false, history=[], trail=[], message='', last=0;
const fmt=(n,d=2)=>Number.isFinite(n)?n.toFixed(d):'—';
const point=()=>fields.map(el=>el.valueAsNumber);
const fresh=()=>state.ready && performance.now()-last<400;
const put=(s,bad=false)=>{ $('msg').textContent=s; $('msg').classList.toggle('bad',bad); };
async function api(op,fields={}){
 const response=await fetch('/control',{method:'POST',headers:{'Content-Type':'application/json'},
   body:JSON.stringify({op,token,order:++order,...fields}),keepalive:op==='stop'||op==='release'});
 const result=await response.json();
 if(!response.ok) throw Error(result.error||'请求失败');
 return result;
}
function resetKey(){
 pressing?.classList.remove('held'); pressing=null; hold='';
}
function stop(){
 resetKey();token='';message='';
 api('stop').catch(()=>put('停发未确认，请检查下位机',true));
 render();
}
function release(){
 if(!pressing)return;
 resetKey();
 api('release').catch(()=>{if(token)stop()});
}
function error(e){message=e.message;put(message,true)}
$('stop').onclick=stop;
$('unlock').onclick=async()=>{
 if(token)return stop();
 if(state.live&&!confirm('即将控制实机。请确认工作区无人、硬件急停可用，且 ROS 和其他写入程序已停止。'))return;
 try{message='';token=(await api('arm')).token;await pollOnce()}
 catch(e){error(e)}
};
function start(e){
 if(!token||pressing||!fresh()||e.button!==0)return;
 e.preventDefault();
 const el=e.currentTarget;
 if(el===$('move')&&point().some(x=>!Number.isFinite(x)))return error(Error('请输入完整坐标'));
 el.setPointerCapture(e.pointerId);
 pressing=el;hold=crypto.randomUUID();el.classList.add('held');message='';
 const args=el.dataset.j?{jog:el.dataset.j.split(',').map(Number)}:{goal:point()};
 const id=hold;
 api('move',{hold,speed:+$('speed').value,...args}).catch(e=>{if(hold===id){resetKey();error(e)}});
}
for(const key of keys){
 key.onpointerdown=start;
 key.onpointercancel=key.onlostpointercapture=key.onpointerup=release;
 key.oncontextmenu=e=>e.preventDefault();
}
window.addEventListener('keydown',e=>{if(e.key==='Escape')stop()});
for(const name of ['blur','pagehide'])window.addEventListener(name,()=>{if(token)stop()});
document.addEventListener('visibilitychange',()=>{if(document.hidden&&token)stop()});
let pinging=false;
setInterval(async()=>{
 if(!token||pinging)return;
 if(!fresh()){stop();return}
 pinging=true;
 try{await api('ping',{hold})}catch(e){if(token){stop();error(e)}}finally{pinging=false}
},85);
function tab(jog){
 release();message='';
 $('jog').hidden=!jog;$('target').hidden=jog;$('draw').hidden=true;
 $('jogTab').classList.toggle('chosen',jog);$('targetTab').classList.toggle('chosen',!jog);$('drawTab').classList.remove('chosen');
 draw();
}
$('jogTab').onclick=()=>tab(true);$('targetTab').onclick=()=>tab(false);
$('drawTab').onclick=()=>{release();message='';$('jog').hidden=true;$('target').hidden=true;$('draw').hidden=false;document.querySelectorAll('.tabs button').forEach(b=>b.classList.remove('chosen'));$('drawTab').classList.add('chosen');drawCanvasResize()};
const drawCanvas=$('drawCanvas');let strokes=[],activeStroke=null;
const DRAW_MM=200, DRAW_Z=250, DRAW_MAX_POINTS=120;   // z=250 平面，约 200×200 mm（四角也保证可达）
function drawCanvasResize(){
 const d=devicePixelRatio||1, w=drawCanvas.clientWidth;
 if(drawCanvas.clientHeight!==w)drawCanvas.style.height=w+'px';   // 保持正方形，x/y 同比例，避免图形被拉伸
 const h=drawCanvas.clientHeight;
 if(drawCanvas.width!==Math.round(w*d)||drawCanvas.height!==Math.round(h*d)){drawCanvas.width=Math.round(w*d);drawCanvas.height=Math.round(h*d)}
 const c=drawCanvas.getContext('2d');c.setTransform(d,0,0,d,0,0);c.clearRect(0,0,w,h);c.strokeStyle='#175ee3';c.lineWidth=2;c.lineCap='round';
 for(const st of strokes){c.beginPath();st.forEach((p,i)=>i?c.lineTo(p[0],p[1]):c.moveTo(p[0],p[1]));c.stroke()}
}
function drawPoint(e){const r=drawCanvas.getBoundingClientRect();return [Math.max(0,Math.min(r.width,e.clientX-r.left)),Math.max(0,Math.min(r.height,e.clientY-r.top))]}
// 按弧长重采样，避免按序号抽样时把短笔画/拐角跳掉；点数上限受服务端请求体大小限制
function resamplePath(pts,maxN){
 if(pts.length<=maxN)return pts;
 const acc=[0];for(let i=1;i<pts.length;i++)acc.push(acc[i-1]+Math.hypot(pts[i][0]-pts[i-1][0],pts[i][1]-pts[i-1][1]));
 const total=acc[acc.length-1];if(!(total>0))return [pts[0]];
 const out=[];let j=0;
 for(let k=0;k<maxN;k++){
  const target=total*k/(maxN-1);
  while(j<pts.length-2&&acc[j+1]<target)j++;
  const seg=acc[j+1]-acc[j]||1, t=Math.max(0,Math.min(1,(target-acc[j])/seg));
  const a=pts[j], b=pts[j+1]||a;
  out.push([a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t,a[2]+(b[2]-a[2])*t]);
 }
 return out;
}
drawCanvas.onpointerdown=e=>{
 if(!token)return error(Error('请先解锁控制'));
 if(!fresh())return error(Error('等待反馈就绪'));
 drawCanvas.setPointerCapture(e.pointerId);activeStroke=[drawPoint(e)];strokes.push(activeStroke);drawCanvasResize();
};
drawCanvas.onpointermove=e=>{if(activeStroke){activeStroke.push(drawPoint(e));drawCanvasResize()}};
drawCanvas.onpointerup=drawCanvas.onpointercancel=()=>{activeStroke=null};
$('clearDraw').onclick=()=>{strokes=[];drawCanvasResize()};
$('sendDraw').onclick=async()=>{
 if(!token)return error(Error('请先解锁控制'));
 if(!strokes.length)return error(Error('请先绘制图像'));
 const r=drawCanvas.getBoundingClientRect();
 let path=strokes.flatMap(st=>st.filter((p,i)=>i===0||Math.hypot(p[0]-st[i-1][0],p[1]-st[i-1][1])>3)
   .map(p=>[(p[0]/r.width-.5)*DRAW_MM,(.5-p[1]/r.height)*DRAW_MM,DRAW_Z]));
 path=resamplePath(path,DRAW_MAX_POINTS);
 if(!path.length)return error(Error('请先绘制图像'));
 try{hold='draw';await api('draw',{path,speed:+$('speed').value,hold});strokes=[];drawCanvasResize();put('绘图任务已发送，正在执行')}catch(e){error(e)}
};
window.addEventListener('resize',drawCanvasResize);
$('speed').oninput=()=>$('v').textContent=$('speed').value+' mm/s';
function fill(p){if(p)fields.forEach((f,i)=>f.value=fmt(p[i]));draw()}
$('here').onclick=()=>fill(state.xyz);$('home').onclick=()=>fill([0,0,250]);
fields.forEach(f=>f.oninput=()=>{message='';draw()});
for(const id of ['iso','plan'])$(id).onclick=()=>{
 plan=id==='plan';$('iso').classList.toggle('chosen',!plan);$('plan').classList.toggle('chosen',plan);draw();
};
$('clear').onclick=()=>{trail=[];draw()};
$('metrics').innerHTML=labels.map((l,i)=>'<div>'+l+'<b id="m'+i+'">—</b></div>').join('');
$('axes').innerHTML=labels.map((_,i)=>'<tr><td><i style="background:'+colors[i]+'"></i>J'+(i+1)+'<small></small></td><td></td><td></td><td></td><td></td></tr>').join('');
function render(){
 const s=state, ready=fresh(), ok=s.connected&&performance.now()-last<400;
 document.body.classList.toggle('live',!!s.live);
 $('env').textContent=s.live?'实机模式':s.online?'模拟模式':'未连接';
 $('link').textContent=!ok?'下位机离线':s.moving?'运动中':s.mode?'外部控制':ready?'三轴就绪':'等待有效反馈';
 $('banner').textContent=s.live?'实机控制 · 请勿与 ROS 逆解节点、手柄或其他写入工具同时使用。':'模拟环境 · 可解锁试用，不会连接真实电机。';
 $('unlock').disabled=!token&&(!ready||s.armed||!!s.mode);
 $('unlock').textContent=token?'锁定控制':'解锁控制';
 keys.forEach(k=>k.disabled=!token||!ready||!!pressing&&pressing!==k);
 $('speed').disabled=!!pressing;
 $('tag').textContent=!ready?'反馈不可用':s.live?'实测 · 正解':'模拟 · 正解';
 $('hz').textContent=s.live&&ok?s.rate+' Hz':'—';
 for(const name of ['writes','reads'])$(name).textContent=s.live&&ok?fmt(s[name],1)+' Hz':'—';
 $('age').textContent=ok&&s.age!=null?s.age+' ms':'—';
 labels.forEach((_,i)=>{
   $('m'+i).textContent=ready?fmt(s.xyz[i],1):'—';
   const cells=$('axes').rows[i].cells;
   const online=ok&&s.online[i], q=ready?s.q[i]:null, c=ok?s.cmd?.[i]:null;
   const port=cells[0].querySelector('small');
   port.textContent=(s.ports?.[i]||'').split('/').pop()+' · '+(online?'在线':'离线');
   port.classList.toggle('bad',!online);
   cells[1].textContent=fmt(c);cells[2].textContent=fmt(q);
   cells[3].textContent=q!=null&&c!=null?fmt(c-q):'—';
   cells[4].textContent=ready?fmt(s.counts[i],0):'—';
 });
 if(!ready)put(s.note||'无新鲜反馈，控制已禁用',true);
 else if(message)put(message,true);
 else if(s.moving)put(s.drawing?'正在绘图 · 请等待完成':'正在移动 · 松开按钮停止下发');
 else if(s.note)put(s.note);
 else put(token?'已解锁 · 按住方向或定位按钮开始':s.armed||s.mode?'另一控制端正在使用':'请先解锁控制');
 draw();
}
let revision=0;
async function pollOnce(){
 const id=++revision;
 const r=await fetch('/state',{signal:AbortSignal.timeout(350)});
 if(!r.ok)throw Error('无法读取状态');
 const s=await r.json();if(id!==revision)return;state=s;last=performance.now();
 if(!s.armed&&token){resetKey();token=''}
 if(s.ready){
  const t=last/1000;
  history.push([t,s.q]);
  if(!trail.length||Math.hypot(...s.xyz.map((x,i)=>x-trail.at(-1)[i]))>.25)trail.push(s.xyz);
  if(trail.length>400)trail.shift();
 }
 render();
}
async function poll(){
 try{await pollOnce()}catch(e){if(token)stop();last=-1000;render();put('控制服务不可用，请检查本地连接',true)}
 setTimeout(poll,50);
}
function surface(id){
 const el=$(id),d=window.devicePixelRatio||1,w=el.clientWidth,h=el.clientHeight;
 if(el.width!==Math.round(w*d)||el.height!==Math.round(h*d)){el.width=Math.round(w*d);el.height=Math.round(h*d)}
 const c=el.getContext('2d');c.setTransform(d,0,0,d,0,0);c.clearRect(0,0,w,h);
 c.lineJoin=c.lineCap='round';c.font='11px monospace';
 return {c,w,h};
}
function line(c,pts,color,width=1,fill=null){
 if(!pts.length)return;
 c.beginPath();for(const [x,y] of pts)c.lineTo(x,y);
 if(fill){c.closePath();c.fillStyle=fill;c.fill()}
 c.strokeStyle=color;c.lineWidth=width;c.stroke();
}
function dot(c,[x,y],r,fill){
 c.fillStyle=fill;c.beginPath();c.arc(x,y,r,0,2*Math.PI);c.fill();
}
function draw(){
 const {c,w,h}=surface('arm'), scale=Math.min(w/620,h/(plan?530:505)),a=.55;
 const proj=([x,y,z])=>{
  const X=plan?x:x*Math.cos(a)-y*Math.sin(a), Y=plan?y:x*Math.sin(a)+y*Math.cos(a);
  return [w/2+X*scale,h/2+(plan?-Y:(z-135)*.92-Y*.39)*scale];
 };
 const path=(ps,col,size,fill)=>line(c,ps.map(proj),col,size,fill);
 const circle=(p,r)=>Array.from({length:81},(_,i)=>[p[0]+r*Math.cos(i*Math.PI/40),p[1]+r*Math.sin(i*Math.PI/40),p[2]]);
 const z=state.xyz?.[2]??250;
 for(let i=-300;i<=300;i+=30){
   path([[i,-300,z],[i,300,z]],i?'#284459':'#42647a');
   path([[-300,i,z],[300,i,z]],i?'#284459':'#42647a');
 }
 c.setLineDash([4,6]);path(circle([0,0,z],150),'#54768b',1);c.setLineDash([]);
 if(fresh()){
   const p=state.xyz,arms=state.q.map((q,i)=>{
     const t=i*2*Math.PI/3,u=Math.cos(t),v=Math.sin(t),b=q*Math.PI/180;
     const axis=(r,d)=>[u*r,v*r,d];
     return {base:axis(115,0),elbow:axis(115+150*Math.cos(b),150*Math.sin(b)),
       tip:axis(40,0).map((x,k)=>x+p[k]),offset:[-v*9,u*9,0],color:colors[i],i};
   });
   path(trail,'#36dec1',2);
   path(arms.map(j=>j.base),'#a2bfd6',3,'#304b64');
   path(circle([0,0,0],60),'#829fb5',2,'#172d43');
   for(const j of arms.sort((a,b)=>b.elbow[1]-a.elbow[1])){
     const {base,elbow,tip,offset,color,i}=j;
     for(const sign of [-1,1]){
       const rod=[elbow,tip].map(v=>v.map((x,k)=>x+sign*offset[k]));
       path(rod,'#071b2b',5);path(rod,'#bfd3e1',2.3);
     }
     path([base,elbow],'#081b2c',13);path([base,elbow],color,8);
     for(const joint of [base,elbow]){
       dot(c,proj(joint),8,'#071b2b');dot(c,proj(joint),5.5,color);dot(c,proj(joint),2,'#efffff');
     }
     const [x,y]=proj(elbow);c.fillStyle='#ecf5ff';c.fillText('J'+(i+1),x+10,y-8);
   }
   path(arms.map(j=>j.tip),'#71ffe4',2,'#168d85');
   dot(c,proj(p),6,'#0c2335');dot(c,proj(p),3,'#72ffe0');
   const goal=state.target||(!$('target').hidden?point():null);
   if(goal?.every(Number.isFinite)){
     const [x,y]=proj(goal);
     c.setLineDash([4,4]);path([p,goal],'#ffbb60');c.setLineDash([]);
     c.beginPath();c.arc(x,y,9,0,7);c.strokeStyle='#ffbb60';c.lineWidth=2;c.stroke();
   }
 }
 const anchor=[42,h-45];
 [[1,0,0],[0,1,0],[0,0,1]].forEach((v,i)=>{
   if(plan&&i===2)return;
   const end=proj(v).map((x,k)=>anchor[k]+(x-proj([0,0,0])[k])*29/scale);
   line(c,[anchor,end],colors[i],2);c.fillStyle='#ddeeff';c.fillText(labels[i],end[0]+3,end[1]+3);
 });
 plot();
}
function plot(){
 const {c,w,h}=surface('chart'),now=performance.now()/1000;
 history=history.filter(([t])=>t>now-10);
 const values=history.flatMap(x=>x[1]), lo=Math.floor(Math.min(...values,0)/5)*5-1,hi=Math.ceil(Math.max(...values,5)/5)*5+1;
 for(let i=0;i<5;i++){
   const y=10+i*(h-22)/4;
   line(c,[[31,y],[w,y]],'#e2ebf2');c.fillStyle='#60748b';c.fillText(Math.round(hi-(hi-lo)*i/4),1,y+3);
 }
 colors.forEach((color,i)=>{
  let points=[],prev=0;
  for(const [t,q] of history){
   if(t-prev>.35){line(c,points,color,2);points=[]}
   points.push([31+(w-34)*(1-(now-t)/10),10+(hi-q[i])/(hi-lo)*(h-22)]);prev=t;
  }
  line(c,points,color,2);
 });
}
window.addEventListener('resize',draw);
poll();
