const $=id=>document.getElementById(id);
const hs=Array.from({length:16},(_,i)=>i), ds=[92,96,100,104,108], names=['고전 제어','수정 ARX-MPC'];
let height=7,dist=108,index=90,records=[],playing=false,then=0,extra=0;
function role(r){return r.ok?'ok':r.status==='pass'?'other':r.status}
const labels={ok:'통과',pass:'통과',other:'직진 실패',blocked:'막힘',tip:'넘어짐',unstable:'불안정',lateral:'이탈'};
function trial(h,d,m){return db.trials[h+'_'+d][m]}
const count=(h,m)=>ds.reduce((s,d)=>s+trial(h,d,m).ok,0);
const table=(head,rows)=>'<tr>'+head.map(x=>'<th>'+x+'</th>').join('')+'</tr>'+rows.map(r=>'<tr>'+r.map(x=>'<td>'+x+'</td>').join('')+'</tr>').join('');
function makeSummary(){
 let metrics=names.map((_,m)=>{
   let s=hs.slice(1).map(h=>count(h,m)),end=s.findIndex(n=>n!==5);
   return [end<0?15:end,s.lastIndexOf(5)+1,s.findLastIndex(n=>n>0)+1,s.reduce((a,b)=>a+b)];
 });
 $('quick').innerHTML=['1 cm부터 연속 5/5','5/5 최고 턱','1회 이상 통과한 최고 턱','1~15 cm 전체 통과'].map((v,i)=>'<div><span>'+v+' · 고전 → MPC</span><b>'+metrics.map(x=>x[i]+(i===3?' / 75':' cm')).join(' → ')+'</b></div>').join('');
 $('matrix').innerHTML='<div class="label">턱 높이 (cm)</div>'+hs.map(h=>'<div class="hcell" data-h="'+h+'">'+(h||'평지')+'</div>').join('')+names.map((name,m)=>'<div class="label">'+name+'</div>'+hs.map(h=>'<button data-h="'+h+'" aria-label="'+name+' '+h+'cm">'+count(h,m)+'<br>'+ds.map(d=>'<i class="mark '+role(trial(h,d,m))+'" title="'+d+'cm · '+labels[role(trial(h,d,m))]+'"></i>').join('')+'</button>').join('')).join('');
 $('matrix').onclick=e=>{let t=e.target.closest('[data-h]');if(t)choose(+t.dataset.h,dist)};
 $('distance').innerHTML=ds.map(d=>'<button data-d="'+d+'">'+d+' cm</button>').join('');
 $('distance').onclick=e=>{if(e.target.dataset.d)choose(height,+e.target.dataset.d)};
 $('scenes').innerHTML=names.map((label,i)=>'<div class="scene"><div class="flex"><h3>'+label+'</h3><div class="badge" id="badge'+i+'"></div></div><canvas id="view'+i+'" width="1080" height="456"></canvas><div class="stats" id="stat'+i+'"></div></div>').join('');
 $('scores').innerHTML=table(['예측 시간','기존 응답','수정 응답'],[20,40,60,80,100].map(t=>[t+' ms',...db.scores.filter(x=>+x.ms===t).map(x=>(+x.feet_mm).toFixed(3)+' mm')]));
 $('repeat').innerHTML=table(['턱 높이',...names],[7,8,9,10,11].map(h=>[h+' cm',...db.repeat.filter(r=>+r.cm===h).map(r=>labels[r.original]+' → '+labels[r.repeat])]));
}
function choose(h,d){
 pause();height=h;dist=d;
 document.querySelectorAll('[data-h]').forEach(b=>b.classList.toggle('sel',+b.dataset.h===height));
 document.querySelectorAll('[data-d]').forEach(b=>b.classList.toggle('sel',+b.dataset.d===dist));
 records=db.trials[h+'_'+d].map((r,i)=>{
   const bytes=Uint8Array.from(atob(r.frames),c=>c.charCodeAt(0));
   let badge=$('badge'+i);badge.className='badge '+role(r);badge.textContent=labels[role(r)]+' · 최고 기울기 '+r.tilt.toFixed(1)+'°';
   return {...r,series:new Int16Array(bytes.buffer),last:bytes.length/142-1};
 });
 $('selection').textContent=(h?h+' cm 턱':'평지')+' · '+d+' cm 출발';
 $('progress').max=Math.max(...records.map(r=>r.last));seek(90);
}
const point=(frame,i)=>frame.slice(3*i,3*i+3);
function renderRobot(frame,i,focus){
 let ctx=$('view'+i).getContext('2d');
 ctx.setTransform(2,0,0,2,0,0);ctx.clearRect(0,0,540,228);
 let cam=$('camera').value,az=cam==='oblique'?.52:0,el=cam==='top'?Math.PI/2:cam==='side'?0:.40;
 const X=Math.cos(az),Y=Math.sin(az),Z=Math.cos(el),V=Math.sin(el);
 const map=([x,y,z])=>[270+.263*((x-focus)*X-y*Y),204-.263*((z-300)*Z+((x-focus)*Y+y*X)*V+300)];
 const line=(a,b,w,c)=>{ctx.beginPath();ctx.moveTo(...map(a));ctx.lineTo(...map(b));ctx.lineCap='round';ctx.lineWidth=w;ctx.strokeStyle=c;ctx.stroke()};
 const face=(pts,c)=>{ctx.beginPath();pts.forEach((p,j)=>j?ctx.lineTo(...map(p)):ctx.moveTo(...map(p)));ctx.closePath();ctx.fillStyle=c;ctx.fill()};
 const dot=(p,r,c)=>{ctx.beginPath();ctx.arc(...map(p),r,0,Math.PI*2);ctx.fillStyle=c;ctx.fill()};
 const h=height*10;
 face([[-4500,-3000,0],[0,-3000,0],[0,3000,0],[-4500,3000,0]],'#e6edf0');
 face([[0,-3000,0],[0,-3000,h],[0,3000,h],[0,3000,0]],'#bfd1d8');
 face([[0,-3000,h],[4500,-3000,h],[4500,3000,h],[0,3000,h]],'#deebee');
 if(cam==='side'){ctx.fillStyle='#dae6ea';ctx.fillRect(0,204,540,24);const edge=map([0,0,0])[0];ctx.fillStyle='#cbdde4';ctx.fillRect(edge,204-h*.263,1500,h*.263+30)}
 for(let x=-2500;x<=2500;x+=100){let level=x<0?0:h;line([x,-3000,level],[x,3000,level],.65,'#cad8dd');if(cam==='side')line([x,0,level],[x,0,level-(x%500?13:25)],1,'#9eb3be')}
 line([-3000,0,0],[0,0,0],1.5,'#a7bfc9');line([0,0,h],[3000,0,h],1.5,'#89acb7');
 if(h){line([0,-3000,h],[0,3000,h],2,'#3f8390');line([0,0,0],[0,0,h],2,'#3f8390')}
 const pt=j=>point(frame,j);
 function limb(j){
    const color=j%2?'#9db5c0':i?'#087c72':'#35556e';
    line(pt(j),pt(4+j),9,color);line(pt(4+j),pt(8+j),8,color);
    line(pt(8+j),pt(12+j),5,color);dot(pt(8+j),6,color);dot(pt(8+j),2.5,'#f5fafb');
    dot(pt(12+j),6.7,'#23394a');dot(pt(12+j),4.6,frame[54+j]>=50?'#fbb246':'#ebf2f4');
 }
 [1,3].forEach(limb);
 const col=i?'#086e65':'#2b465d';
 face([pt(0),pt(1),pt(3),pt(2)],col);
 line(pt(1),pt(3),25,col);line(pt(0),pt(2),26,col);line(pt(17),pt(16),15,col);
 dot(pt(16),12,col);dot(pt(16),5,'#a3e5db');
 [0,2].forEach(limb);[0,2].forEach(j=>dot(pt(j),4,'#dde9ec'));
 ctx.font='12px Malgun Gothic';ctx.fillStyle='#375267';
 ctx.fillText(i?(records[i].first?'첫 보정 '+(+records[i].first).toFixed(2)+'초':'보정 없음'):'기본 보행',12,20);
 ctx.textAlign='right';ctx.fillText(index>records[i].last?'기록 종료':index/25>=records[i].time?'정지 명령 후':'전진 명령 중',526,20);ctx.textAlign='left';
}
function seek(n){
 index=Math.max(0,Math.min(+$('progress').max,n));$('progress').value=index;
 $('time').textContent=(index/25).toFixed(2)+' / '+(+$('progress').max/25).toFixed(2)+' s';
 let frames=records.map(r=>{let a=Math.min(index,r.last)*71;return Array.from(r.series.subarray(a,a+71))});
 let focus=(frames[0][51]+frames[1][51])/2;
 frames.forEach((f,i)=>{
  renderRobot(f,i,focus);
  const vals=[(f[51]/10).toFixed(1)+' cm',(f[70]/100).toFixed(1)+'°',((Math.min(f[42],f[45])-22)/10).toFixed(1)+' cm'];
  $('stat'+i).innerHTML=['몸통 전진 위치','현재 기울기','뒷발 여유'].map((s,j)=>'<div><small>'+s+'</small><b>'+vals[j]+'</b></div>').join('');
 });
 $('legs').innerHTML=table(['발','고전 하중 (N)','MPC 하중 (N)','전후 (mm)','좌우 (mm)','상하 (mm)'],['왼앞','오른앞','왼뒤','오른뒤'].map((s,j)=>[s,...frames.map(f=>(f[54+j]/10).toFixed(1)),...[0,1,2].map(a=>(frames[1][58+3*j+a]/1000).toFixed(2))]));
}
let request;
function pause(){playing=false;cancelAnimationFrame(request);$('play').textContent='재생'}
function tick(now){
 if(!playing)return;extra+=Math.min(200,now-then)*+$('speed').value;then=now;
 if(extra>=40){seek(index+Math.floor(extra/40));extra%=40}
 if(index>=+$('progress').max)pause();else request=requestAnimationFrame(tick)
}
$('play').onclick=()=>{if(playing)return pause();if(index>=+$('progress').max)seek(0);playing=true;then=performance.now();extra=0;$('play').textContent='일시 정지';request=requestAnimationFrame(tick)};
$('progress').oninput=()=>{pause();seek(+$('progress').value)};
$('back').onclick=()=>{pause();seek(index-1)};$('next').onclick=()=>{pause();seek(index+1)};
$('camera').onchange=()=>seek(index);
$('notable').onclick=()=>choose(7,108);$('ten').onclick=()=>choose(10,108);$('limit').onclick=()=>choose(11,108);
makeSummary();choose(7,108);
