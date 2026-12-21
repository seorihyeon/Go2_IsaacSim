const $=id=>document.getElementById(id),xx=x=>92.9+69*x,yy=y=>277-69*y;
let active="baseline",entry,anim=0;
const points=a=>a.map(r=>xx(r[1])+","+yy(r[2])).join(" ");
const transform=r=>"translate("+xx(r[1])+" "+yy(r[2])+") rotate("+(-r[3]*180/Math.PI)+")";
function stop(){cancelAnimationFrame(anim);anim=0;$("play").textContent="재생"}
function show(i){
 const s=entry.noisy.track,r=s[i],t=r[0],est=entry.noisy.est;
 const j=est.findLastIndex(q=>q[0]<=t+1e-7);
 $("past").setAttribute("points",points(s.slice(0,i+1)));
 $("estimated").setAttribute("points",points(est.slice(0,j+1)));
 $("robot").setAttribute("transform",transform(r));
 const ok=j>=0&&t<=est.at(-1)[0]+1e-6;
 $("guess").style.display=ok?"":"none";
 if(ok)$("guess").setAttribute("transform",transform(est[j]));
 $("clock").textContent=t.toFixed(2)+" / "+s.at(-1)[0].toFixed(2)+" s";
 $("progress").value=i;
 $("point").textContent="실제 장애물 간격 "+(100*r[4]).toFixed(1)+" cm　·　목표까지 "+Math.hypot(r[1]-11.65,r[2]+2.75).toFixed(2)+" m　·　"+(ok?"제어기 추정 "+est[j][4].toFixed(2)+" m":"정지 후 추가 관찰")+"　·　정체 재계획 "+entry.noisy.replans.filter(e=>e<=t).length+"회";
}
function zoom(){
 const c=entry.ideal,d=entry.noisy,b=d.summary,cmd=d.est.find(p=>p[0]===b.trigger_s);
 const last=d.track.at(-1),prev=c.track.at(-1);
 const radius=Math.max(.42,...[last,prev,cmd].filter(Boolean).map(p=>Math.hypot(p[1]-11.65,p[2]+2.75)+.03)),k=138/radius;
 const x=p=>200+(p[1]-11.65)*k,y=p=>152-(p[2]+2.75)*k;
 const draw=(o,color)=>'<polyline stroke="'+color+'" opacity=".72" fill="none" stroke-width="2.6" points="'+o.track.filter(p=>p[0]>=o.track.at(-1)[0]-3.4).map(p=>x(p)+","+y(p)).join(" ")+'"/>';
 const dot=(p,color)=>'<circle cx="'+x(p)+'" cy="'+y(p)+'" r="6.7" fill="'+color+'" stroke="white" stroke-width="1.5"/>';
 $("target").innerHTML='<circle cx="200" cy="152" r="'+k*.35+'" fill="#e5edf3" stroke="#7d90a5" stroke-dasharray="6 4"/><circle cx="200" cy="152" r="'+k*.25+'" fill="#e0f3ed" stroke="#45877e"/><text x="15" y="23">35 cm</text><text x="15" y="45" style="fill:#08766c">25 cm</text><path d="M192 152h16M200 144v16" stroke="#143448" stroke-width="3"/>'+draw(c,"#7986ad")+draw(d,"#00776b")+dot(prev,"#7986ad")+(cmd?dot(cmd,"#b64a05"):"")+dot(last,"#00776b");
 $("endpoint").textContent=(cmd?"목표 판정 시 추정 거리 "+b.indicated_cm.toFixed(1)+" cm, 실제 거리 "+b.true_trigger_cm.toFixed(1)+" cm. ":"목표 판정이 없었다. ")+"종료 시 실제 거리는 무잡음 "+c.summary.final_cm.toFixed(1)+" cm, 관측 오차 조건 "+b.final_cm.toFixed(1)+" cm다.";
}
function excursion(a,b){
 const lim=Math.max(6,Math.ceil(a.summary.max_zero_movement_cm+.2),Math.ceil(b.summary.max_zero_movement_cm+.2));
 const width=Math.max(a.summary.zero_s,b.summary.zero_s),tx=t=>49+820*t/width,ty=m=>165-145*m/lim;
 const line=(o,col)=>'<polyline points="'+o.zero.map(p=>tx(p[0])+","+ty(p[1])).join(" ")+'" stroke="'+col+'" stroke-width="3" fill="none"/>';
 let h="";
 for(let t=0;t<=width+.0001;t+=.5)h+='<path d="M'+tx(t)+' 18V165" stroke="#dae3ea"/><text x="'+tx(t)+'" y="189" text-anchor="middle">'+t.toFixed(1)+' s</text>';
 for(const m of [0,2,4,5,lim])h+='<path d="M49 '+ty(m)+'H870" stroke="'+(m===5?"#c85e1f":"#d2dfe5")+'" stroke-dasharray="5 3"/><text x="39" y="'+(ty(m)+5)+'" text-anchor="end">'+m+'</text>';
 $("zero").innerHTML='<g fill="#365061" font-size="14">'+h+'<text x="878" y="'+(ty(5)+5)+'" fill="#b54c10">5 cm</text></g>'+line(a,"#7986ad")+line(b,"#00776b");
 $("maxMove").textContent="최대 변위 "+a.summary.max_zero_movement_cm.toFixed(2)+" → "+b.summary.max_zero_movement_cm.toFixed(2)+" cm";
}
function go(t){stop();show(entry.noisy.track.findIndex(p=>p[0]>=t-1e-7))}
function load(){
 stop();entry=db.trials.find(d=>(d.kind==="hold"?"hold":d.scenario)===active&&String(d.seed)===$("seed").value);
 const c=entry.ideal,d=entry.noisy,b=d.summary;
 $("objects").innerHTML=db.rooms[entry.scenario].map(o=>'<rect class="'+o[0]+'" x="'+xx(o[1]-o[3]/2)+'" y="'+yy(o[2]+o[4]/2)+'" width="'+69*o[3]+'" height="'+69*o[4]+'" rx="'+(o[0]==="seat"?5:2)+'"/>').join("");
 $("ref").setAttribute("points",points(c.track));$("future").setAttribute("points",points(d.track));
 $("progress").max=d.track.length-1;
 $("gif").href="results/"+entry.name+"/navigation.gif";$("log").href="results/"+entry.name+"/trace.csv";
 const status=b.success?"도달·정지 성공":b.status==="envelope_violation"?"형상 이탈로 중단":b.status==="stopping_violation"?"도착 후 정지 한도 초과":"도달·정지 실패";
 $("headline").textContent=status+"　·　"+b.seconds.toFixed(1)+"초　·　최소 간격 "+b.gap_cm.toFixed(1)+" cm";
 $("caption").textContent="가장 가까운 물체　"+b.nearest+"　·　목표 전송 후 "+b.at_s.toFixed(3)+"초　·　평면 위치 추정 RMSE "+Number(entry.noise.xy_rmse_cm).toFixed(1)+" cm";
 $("stopAt").disabled=b.trigger_s===null;
 $("stopAt").textContent=b.trigger_s===null?"목표 미도달":"정지 명령";
 show(d.track.length-1);zoom();excursion(c,d);
}
function choose(k){
 const old=$("seed").value;active=k;
 document.querySelectorAll("nav button").forEach(b=>b.setAttribute("aria-pressed",String(b.dataset.room===active)));
 const list=db.trials.filter(d=>(d.kind==="hold"?"hold":d.scenario)===active);
 $("seed").innerHTML=list.map(o=>'<option value="'+o.seed+'">seed '+o.seed+'</option>').join("");
 if(list.some(o=>String(o.seed)===old))$("seed").value=old;
 load()
}
$("play").onclick=()=>{
 if(anim){stop();return}
 const s=entry.noisy.track;let i=+$("progress").value;if(i===s.length-1)i=0;
 const start=performance.now(),t=s[i][0];$("play").textContent="정지";show(i);
 function step(now){
  while(i<s.length-1&&s[i+1][0]<=t+(now-start)*.004)i++;
  show(i);if(i===s.length-1)stop();else anim=requestAnimationFrame(step)
 }
 anim=requestAnimationFrame(step)
};
document.querySelectorAll("nav button").forEach(b=>b.onclick=()=>choose(b.dataset.room));
$("seed").onchange=load;$("progress").oninput=()=>{stop();show(+$("progress").value)};
$("near").onclick=()=>go(entry.noisy.summary.at_s);$("stopAt").onclick=()=>go(entry.noisy.summary.trigger_s);
choose("baseline");
