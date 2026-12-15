const overviewOnly=new URLSearchParams(location.search).get('inset')==='track';
import {parts,clamp,grade,annotate,pickBay,RAD,wrap,gates,docks,buoys,modes,parseCSV,mapScan,candidates} from './geometry.js';

const $=q=>document.querySelector(q), tabs=[...document.querySelectorAll('[data-jump]')];
const plot=$('#plot'),seek=$('#seek'),video=$('video'),sensor=$('#sensor');
const clock=t=>[Math.floor(t/60),Math.floor(t%60)].map(n=>String(n).padStart(2,'0')).join(':');
const signed=(x,p=1)=>(x>0?'+':'')+x.toFixed(p);
const toDeg=a=>wrap(a)/RAD;
const text=(sel,t)=>{const el=$(sel);if(el.textContent!==t)el.textContent=t};
const html=(sel,t)=>{const el=$(sel);if(el.dataset.value!==t){el.innerHTML=t;el.dataset.value=t}};
function ship(x,y,a,scale=1,target=false){
  const style=target?'fill="#d6eaff" fill-opacity=".08" stroke="#d6eaff" stroke-dasharray="6 4" stroke-width="2.5"':'fill="white" stroke="#092238" stroke-width="3"';
  return '<use href="#boat" transform="translate('+x+' '+y+') rotate('+a/RAD+') scale('+scale+')" '+style+'/>';
}
function path(d,attr){return '<path d="'+d+'" fill="none" '+attr+'/>'}
function line(x,y,u,v,attr){return path('M'+x+' '+y+'L'+u+' '+v,attr)}
function ray(x,y,a,len,attr){return line(x,y,x+Math.sin(a)*len,y-Math.cos(a)*len,attr)}
function dot(x,y,r,color,attr=''){return '<circle cx="'+x+'" cy="'+y+'" r="'+r+'" fill="'+color+'" '+attr+'/>'}
function point(x,y){return dot(x,y,15,'#103447','stroke="var(--mint)" stroke-width="2"')+dot(x,y,6,'var(--mint)')}
function label(x,y,t,align='middle'){return '<text x="'+x+'" y="'+y+'" text-anchor="'+align+'">'+t+'</text>'}
function legend(items){
  html('#legend',[['boat','선박'],...items].map(([sym,name])=>'<span><i class="'+sym+'"></i>'+name+'</span>').join(''));
}
function stats(...items){
  html('#metrics',items.map(([name,num,unit])=>'<div class="measure">'+name+'<strong>'+num+(unit==='°'?unit:' <small>'+unit+'</small>')+'</strong></div>').join(''));
}
const mint='class="mint"',base='class="base"',gold='class="gold"',bow='stroke="var(--gold)" stroke-width="4" marker-end="url(#amber)"';
let live=false,rows=[],idx=0,at=0,playing=false,speed=8,hasVideo=false,videoOK=false;
let catalog,selection,requestId=0,userCSV,params=[],lastGCS=0,lastScan=0,lastCam=0,scan,events,session,ros='대기',seq=-1;
function trail(project,from,step){
  let d='';
  for(let k=from;k<idx;k+=step)d+=(d?'L':'M')+project(rows[k]).join(' ');
  return d?path(d+'L'+project(rows[idx]).join(' '),'stroke="#86b5e3" stroke-width="4" stroke-linecap="round" stroke-linejoin="round"'):'';
}
const colours=['','#3985ff','#22cb8b','#ff646b','#ffd16c','#f59643'];
const signs=['?','■','●','▲'], bays=['왼쪽','가운데','오른쪽'];
function glyph(c,s){return '<span style="color:'+(colours[c]||'#b4c8dc')+'">'+(signs[s]||'?')+'</span>'}
const signName=(c,s)=>(['','파란','초록','빨간','노란','주황'][c]||'')+' '+(['미확인','네모','원','세모'][s]||'미확인');
const rowInfo=(a,b)=>'<div class="pair"><span>'+a+'</span><b>'+b+'</b></div>';
function hull(x,y,a,s){
  // Simple twin pontoons on the same metre scale as the buoys.
  let q='<g transform="translate('+x+' '+y+') rotate('+a/RAD+') scale('+s+')">';
  for(const [u,v,l,h] of parts)q+='<rect x="'+l+'" y="'+(-v)+'" width="'+(h-l)+'" height="'+(v-u)+'" fill="#d6f2ff" fill-opacity=".12" stroke="#c0d9ee" stroke-width=".035" stroke-dasharray=".12 .08"/>';
  q+='<path d="M-1 -1.41H1M-1 1.43H1" stroke="#abcae0" stroke-width=".26"/>';
  for(const cx of [-.966,.966])q+='<path transform="translate('+cx+' 0)" d="M0 -2.52Q.26 -2.1 .26 -1.68V2.38H-.26V-1.68Q-.26 -2.1 0 -2.52Z" fill="#f6fcff"/>';
  return q+'<rect x="-.7" y="-.91" width="1.4" height="1.96" rx=".18" fill="#99bbcF"/><path d="M0 -.76L.49 .41L0 .18L-.49 .41Z" fill="#0b304e"/></g>';
}
function gate(r){
  const {angle,delta,error,index,sides,min,nearest}=r.gate,cs=Math.cos(angle),sn=Math.sin(angle);
  const local=([n,e])=>[(e-r[13])*cs-(n-r[12])*sn,-(n-r[12])*cs-(e-r[13])*sn];
  const ext=sides.map(a=>local(a.center));
  const s=Math.min(34,270/(Math.max(...ext.map(a=>Math.abs(a[0])))+.8),173/(Math.max(...ext.map(a=>Math.abs(a[1])))+.8));
  const x=300,y=218,project=p=>{const [u,v]=local(p);return [x+u*s,y+v*s]};
  const [gpsX,gpsY]=project(r), tx=gpsX-error*s,ty=gpsY-delta*s;
  let pic=line(tx,0,tx,410,base)+trail(p=>project([p[12],p[13]]),Math.max(0,idx-175),2);
  for(const [j,[n,e]] of gates.entries()){
    const a=project([n,e-4.5]),b=project([n,e+4.5]);
    pic+=line(...a,...b,'stroke="#638ca7" stroke-dasharray="3 7" opacity=".58" stroke-width="1.6"');
    for(const [k,pt] of [a,b].entries()){
      const col=k?'#ff646b':'#24d790';
      pic+=dot(...pt,.75*s,col,'opacity="'+(j===sides[k].i?1:.58)+'"');
      if(j===sides[k].i)pic+='<text style="fill:#07192b;stroke:none;font-size:15px" x="'+pt[0]+'" y="'+(pt[1]+5)+'" text-anchor="middle">'+(j+1)+'</text>';
    }
  }
  for(const [k,item] of sides.entries()){
    const q=project(item.q),p=project(item.center);
    const a=Math.atan2(p[1]-q[1],p[0]-q[0]);
    const color=k?'#ff8183':'#4aefbb';
    pic+=line(...q,p[0]-Math.cos(a)*s*item.radius,p[1]-Math.sin(a)*s*item.radius,'stroke="'+color+'" stroke-width="3" stroke-dasharray="4 3"');
    if(item.d<.6)pic+=dot(...p,.75*s+5,'none','stroke="'+(item.d<=.05?'#ff525c':'#ffd16c')+'" stroke-width="3"');
  }
  pic+=hull(x,y,r[2]-angle,s)+point(tx,ty);
  const offset=wrap(r[17]-angle),len=Math.hypot(error,delta)*s;
  pic+=ray(x,y,offset,Math.max(80,Math.min(185,len-15)),mint);
  pic+=line(25,380,25+s,380,'stroke="white" stroke-width="3"')+label(25+s+9,386,'1 m','start');
  const levels={접촉:'#ff7577',위험:'#ffb558',주의:'#ffd16c',여유:'#50f2cf'};
  const severity=d=>'<span style="color:'+levels[grade(d)]+'">'+grade(d)+'</span>';
  stats(...sides.map((a,k)=>['<span style="color:'+(k?'#ff8588':'#50f2cf')+'">● '+(k?'빨강':'초록')+' '+(a.i+1)+'</span>',a.d.toFixed(2),'m']));
  html('#source',rowInfo('현재 간격 판정',severity(nearest.d))+rowInfo('누적 최소',min.d.toFixed(2)+' m　'+severity(min.d))+rowInfo('목표 게이트 '+(index+1)+'/6','LOS '+delta.toFixed(1)+' m'));
  legend([['dash','기준 경로'],['trail','항적'],['point','LOS 목표점'],['arrow','목표 방향'],['goal','선체 판정선']]);
  return pic;
}
let snapshots=[];
function dockInfo(r,sel,motion){
  const m=r[16],selected=sel>=0;
  const d=selected?(r.decision||r):r;
  const exact=d?.length>=39, vote=exact&&r.decision?pickBay(d):null;
  const time=(selected?r.decision?.[15]:r[15])??-1;
  const seen=snapshots.filter(o=>o.t<=time&&o.t>=time-6&&o.t>=51).at(-1);
  let panel=rowInfo('지정 표식',glyph(r[28],r[29])+' '+signName(r[28],r[29]));
  if(exact){
    const tally=bays.map((_,i)=>glyph(d[30+i],d[33+i])).join('　');
    panel+=rowInfo(selected&&r.decision?'선택 직전':'현재 집계',tally);
    const total=d[36]+d[37]+d[38];
    if(!selected)panel+=rowInfo('색 표 합계',total+'표　'+(total>=6?'6표 이상':'집계 중'));
  }else if(seen){
    panel+=rowInfo('카메라 ≈'+Math.round(seen.t)+'초',seen.marks.map(a=>glyph(...a)).join('　'));
  }else panel+=rowInfo('칸별 표 수','기록 없음');
  if(selected){
    panel+=rowInfo('제어기 선택',bays[sel]+' 칸'+(vote?.index===sel?' · '+vote.reason:''));
  }
  const stage=['표식 접근','표식 판별','도킹 칸 접근','뱃머리 정렬',motion<.04?'위치 유지':'옆걸음 진입','옆걸음 이탈','도크 이탈'][m-4];
  if(m===5)panel+=rowInfo(stage,(r[15]-r.since).toFixed(1)+'초 경과');
  if(m>=6)panel+=rowInfo(stage,'횡속도 '+r[4].toFixed(2)+' m/s');
  html('#metrics','');html('#source',panel);
  html('#detail',exact?'칸 아래 표시는 대표 색과 모양, 색 표 합계':seen?'카메라 표본 · 표 수 미기록':'도형은 월드 배치 · 표 수 미기록');
}
function orbit(r){
  const {center,i,dir,distance,R,turn,exit}=r.orbit;
  const x=300,y=208,s=Math.min(23,157/Math.max(distance,R));
  const project=p=>[x+(p[1]-center[1])*s,y-(p[0]-center[0])*s];
  const [sx,sy]=project(r),actual=r[16]===13;
  const col=['#ff7474','#32dd99','#ffd16c'][i],name=['빨강','초록','노랑'][i];
  let pic=dot(x,y,R*s,'none','stroke="#ffd16c" stroke-width="2" stroke-dasharray="7 6"');
  pic+=line(x,y,sx,sy,'stroke="#d6e6f8" stroke-dasharray="4 5" stroke-width="2"');
  let k=idx;
  while(k>0&&rows[k-1].orbit?.i===i)k--;
  pic+=trail(project,k,2);
  pic+=dot(x,y,18,col,'stroke="#e7f7ff" stroke-width="2"');
  const d=project(r.slice(20,22));
  if(!actual)pic+=point(...d);
  if(actual){
    const a=Math.atan2(sy-y,sx-x),l=R*s;
    const pt=b=>[x+l*Math.cos(b),y+l*Math.sin(b)];
    pic+=path('M'+pt(a+dir*.55).join(' ')+'A'+l+' '+l+' 0 0 '+(dir>0?1:0)+' '+pt(a+dir*1.36).join(' '),bow);
  }
  pic+=ray(sx,sy,r[17],Math.min(82,Math.max(42,Math.min(sx,600-sx,sy,410-sy)-9)),mint)+ship(sx,sy,r[2],.71);
  pic+=label(26,37,'N ↑','start');
  const obs=actual?r[26]:(r[16]===12?r[39]:0);
  const seen=({1:'빨강',2:'초록',4:'노랑'})[obs];
  const direction=dir>0?'↻ 시계':'↺ 반시계';
  stats(['현재 반경',distance.toFixed(2),'m'],[actual?'누적 회전':'목표 반경',actual?(r[25]*360).toFixed(0):R.toFixed(1),actual?'°':'m']);
  let info=rowInfo('<span style="color:'+col+'">● '+name+' 부표</span>',actual?direction:r[16]===11?'접근 중':'색 판별 중');
  if(actual){
    info+=rowInfo(seen?'인식 '+seen:'기본 방향 적용','목표 '+R.toFixed(1)+' m');
    info+='<div class="meter"><i style="width:'+clamp(turn/1.02*100,0,100)+'%"></i></div>'+rowInfo('회전 '+Math.max(0,turn).toFixed(2)+' / 1.02',turn<1.02?'선회 중':exit?'이탈 방향 충족':'방향 정렬 중');
  }else info+=rowInfo('인식',seen||'확정 전');
  html('#source',info);
  legend([['exit','목표 원'],['trail','실제 항적'],['arrow','목표 방향'],['bow','선회 방향']]);
  return pic;
}
function dock(r){
  // Fixed north-up view, with entrance N=22.5, rear N=29.8, target N=25.5.
  const scale=Math.min(18.7,309/Math.max(1,29.8-r[0])), X=e=>300+scale*e,Y=n=>58+(29.8-n)*scale;
  const x=X(r[1]),y=Y(r[0]),sel=r[16]>=6?docks.indexOf(r[23]):-1;
  let pic='';
  if(sel>=0)pic+='<rect x="'+X(docks[sel]-4.3)+'" y="58" width="'+8.6*scale+'" height="'+7.3*scale+'" fill="var(--mint)" opacity=".12"/>';
  const sides=[-12.9,-4.3,4.3,12.9];
  pic+=path('M'+X(-12.9)+' 58H'+X(12.9)+sides.map(e=>'M'+X(e)+' 58V'+Y(22.5)).join(''),'stroke="#7090aa" stroke-width="10" stroke-linecap="round"');
  docks.forEach((e,i)=>{
    pic+='<g transform="translate('+X(e)+' 58)"><rect x="-24" y="-24" width="48" height="48" rx="7" fill="#f5f9ff" '+(sel===i?'stroke="var(--mint)" stroke-width="4"':'')+'/>';
    pic+=['<rect x="-14" y="-14" width="28" height="28" fill="#2875ec"/>',dot(0,0,15,'#0aa461'),'<path d="M0 -18L18 15H-18Z" fill="#f5464d"/>'][i]+'</g>';
  });
  const counted=sel>=0?(r.decision||r):r;
  if(counted.length>=39){
    docks.forEach((e,j)=>{
      const tx=X(e), c=counted[30+j],shape=counted[33+j],total=counted[36+j];
      pic+='<rect x="'+(tx-47)+'" y="94" width="94" height="35" rx="7" fill="#07192bee"/>';
      pic+='<text x="'+(tx-25)+'" y="118" text-anchor="middle" style="stroke:none;fill:'+(colours[c]||'#a9c3dc')+'">'+(signs[shape]||'?')+'</text>';
      pic+='<text x="'+(tx+13)+'" y="117" text-anchor="middle" style="font-size:15px;stroke:none;fill:white">'+total+'표</text>';
    });
  }
  const motion=Math.hypot(r[3],r[4]),a=r[2]+Math.atan2(r[4],r[3]);
  const targetY=r[16]===9?Y(17):Y(25.5);
  if(sel>=0&&r[16]!==10)pic+=ship(X(r[23]),targetY,-Math.PI/2,.84,true);
  pic+=trail(p=>[X(p[1]),Y(p[0])],Math.max(0,idx-90),3);
  pic+=ray(x,y,r[2],Math.min(125,Math.max(35,Math.min(x,600-x,y,410-y)-13)),bow);
  const remaining=[8,9].includes(r[16])?Math.hypot(x-X(r[23]),y-targetY)-18:100;
  if(motion>.04&&remaining>26)pic+=ray(x,y,a,Math.min(remaining,98,28+motion*125),mint);
  pic+=ship(x,y,r[2],.85);
  pic+=path('M31 363V326M24 335L31 322L38 335','stroke="#a5bed3" stroke-width="2"')+label(31,310,'N');
  dockInfo(r,sel,motion);
  legend([['bow','선수 방향'],['arrow','이동 방향'],['goal','정지 목표'],['trail','이동 궤적']]);

  return pic;
}
function avoid(r){
  const real=live&&performance.now()-lastScan<950&&scan;
  const distances=live?real:mapScan(r);
  const skip=r[22]===5, arc=!skip&&params[16]>.5, vfh=distances&&!arc?candidates(r,distances,params):null;
  const selected=wrap(r[17]-r[2]),desired=wrap(selected-r[27]*RAD);
  // Leave room below the boat if the reference direction is behind it.
  const back=Math.max(0,-Math.cos(desired),-Math.cos(selected));
  const R=Math.min(267,345/(1+back)),y=45+R,x=300;
  let pic='';
  for(const k of [.25,.5,.75,1]){
    const d=R*k;
    pic+=path('M'+(x-d)+' '+y+'a'+d+' '+d+' 0 0 1 '+2*d+' 0','stroke="#80a4c0" stroke-opacity=".36"');
  }
  for(let i=0;i<37;i++){
    const a=(i-18)*5*RAD,col=!vfh?'#87a0b3':vfh.mask[i]?'var(--mint)':'var(--coral)';
    pic+=ray(x,y,a,R,'stroke="'+col+'" opacity=".36" stroke-width="1.5"')+dot(x+R*Math.sin(a),y-R*Math.cos(a),3.5,col);
  }
  if(distances){
    const depth=vfh?.depth??params[7]??8;
    distances.forEach((d,i)=>{
      const a=(i-36)*5*RAD;
      if(d<depth&&d>0&&Math.abs(a)<=Math.PI/2)
        pic+=dot(x+Math.sin(a)*R*d/depth,y-Math.cos(a)*R*d/depth,5,'#ff8574','stroke="#ffbeb5"');
    });
  }
  pic+=ray(x,y,0,R+8,base);
  pic+=ray(x,y,desired,R*.98,bow+' stroke-dasharray="9 7"');
  if(Math.abs(r[27])>26){
    const d=R*.39, mid=desired+r[27]*RAD/2;
    pic+=path('M'+(x+d*Math.sin(desired))+' '+(y-d*Math.cos(desired))+'A'+d+' '+d+' 0 0 '+(r[27]>0?1:0)+' '+(x+d*Math.sin(selected))+' '+(y-d*Math.cos(selected)),gold);
    pic+=label(x+(d+25)*Math.sin(mid),y-(d+25)*Math.cos(mid)+5,Math.abs(r[27]).toFixed(1)+'°');
  }
  pic+=ray(x,y,selected,R-5,mint)+ship(x,y,0,.9);
  stats(['선수 기준',signed(toDeg(selected),1),'°'],[skip?'목표 대비':params[14]===0?'기준선 대비':'출구 대비',signed(r[27]),'°']);
  legend([...(vfh?[['stop','차단'],['open','통과 가능']]:[]),['exit',skip?'목표 방향':params[14]===0?'기준 방향':'출구 방향'],['arrow','선택 방향']]);
  text('#source',(skip?'선회 생략 · VFH  /  ':'')+(arc?'호 다발 · 후보 판정 미표시':vfh?(live?'LiDAR 재계산':'지도 복원 · 추정')+'  ·  '+vfh.depth.toFixed(1)+' m  ·  '+vfh.mask.filter(Boolean).length+'/37 통과 가능':'LiDAR 수신 대기'));
  return pic;
}
function track(r,mini){
  const s=mini?2.65:4.6,x=e=>(mini?267:443)+s*e,y=n=>(mini?105:186)-s*n;
  const project=p=>[x(p[1]),y(p[0])];
  let pic='';
  for(const [n,e] of gates)pic+=line(x(e-4.5),y(n),x(e+4.5),y(n),'stroke="#7996af" stroke-width="2"')+dot(x(e-4.5),y(n),3,'#2cd989')+dot(x(e+4.5),y(n),3,'#ff7577');
  buoys.forEach(([n,e],k)=>pic+=dot(x(e),y(n),4,['#ff7577','#2cd989','#ffd16c'][k]));
  for(const e of docks)pic+=path('M'+x(e-4.3)+' '+y(22.5)+'V'+y(29.8)+'H'+x(e+4.3)+'V'+y(22.5),'stroke="#87a0b3" stroke-width="3"');
  for(const [e,n] of [[-34,-33.5],[-44,-20.5],[-54,-33.5],[-64,-20.5]])pic+=line(x(e),y(n-11),x(e),y(n+11),'stroke="#69859d" stroke-width="4"');
  pic+=trail(project,0,Math.max(1,Math.floor(idx/400)));
  if(!mini&&r[22]!==4)pic+=point(x(r[21]),y(r[20]));
  pic+=ship(...project(r),r[2],mini?.4:.62);
  if(!mini){
    stats(['전진 속도',r[3].toFixed(2),'m/s'],['선수각',signed(toDeg(r[2])),'°']);
    legend([['trail','이동 궤적'],...(r[22]===4?[]:[['point',r[22]===2?'선회 중심':'목표점']])]);
    text('#source',r[16]===18?'주행 종료':r[16]===13?'부표 선회':r[16]===17?'종료 게이트':r[16]===19?'명령 대기':r[22]===1?'위치 유지':'구간 이동');
  }
  return pic;
}

// Playback uses the CSV clock even if video decoding is unavailable.
function scene(r){
  const m=r[16];
  if(m===1)return 'gate';
  if(m>=4&&m<=10)return 'dock';
  if(r[22]===5)return 'avoid';
  if(m>=11&&m<=13)return 'orbit';
  if(m===16)return 'avoid';
  return 'track';
}
let lastPaint=0,anchor=0,anchorT=0;
function render(){
  const r=rows[idx];
  if(!r)return;
  const view=scene(r);
  $('main').dataset.view=view;
  if(view!=='dock')html('#detail','');
  const c=view==='gate'?'표면 간격 · 접촉 기준 0.05 m 이하':view==='dock'?'방위로 칸 구분　·　색과 모양 별도 투표　·　선택 순서　둘 다 일치 → 색 일치 → 중앙':view==='orbit'?'목표 반경 유지　·　1.02바퀴 이상 + 다음 지점 방향 확인':'';
  const jumps=live?'':view==='gate'?'<button data-to="min">최소 간격 보기</button>':view==='dock'?'<button data-to="look">표식 판별</button><button data-to="in">옆걸음 진입</button>':view==='orbit'?['빨강','초록','노랑'].map((v,i)=>rows.some(r=>r[16]===13&&r.orbit.i===i)?'<button data-to="'+i+'">'+v+' 선회</button>':'').join(''):'';
  html('#context',c+jumps);
  plot.innerHTML=view==='gate'?gate(r):view==='dock'?dock(r):view==='orbit'?orbit(r):view==='avoid'?avoid(r):track(r,false);
  tabs.forEach(b=>b.setAttribute('aria-current',String(view===b.dataset.jump)));
  text('time',clock(at)+'.'+Math.floor((at*10+.0001)%10));
  text('#state',modes[r[16]]);
  const photo=live&&!overviewOnly&&lastCam>0&&performance.now()-lastCam<1600;
  const showVideo=!live&&hasVideo&&videoOK;
  sensor.hidden=!photo;video.hidden=!showVideo;
  $('#mini').hidden=!!(photo||showVideo);
  $('#mini').style.display=photo||showVideo?'none':'block';
  if(!photo&&!showVideo)$('#mini').innerHTML=track(r,true);
  text('#camLabel',photo?'카메라 + 라이다 인지':showVideo?'Gazebo · R03':'전체 항적');
  if(!live)seek.value=at;
}
function syncVideo(force=false){
  if(!hasVideo||live||!videoOK)return;
  const target=Math.min(video.duration-.04,at/8);
  if(force||(!video.seeking&&Math.abs(video.currentTime-target)>.14))video.currentTime=Math.max(0,target);
  video.playbackRate=speed/8;
  if(playing&&video.paused)video.play().catch(()=>{});
  if(!playing)video.pause();
}
video.addEventListener('loadeddata',()=>{videoOK=true;syncVideo(true);render()});
video.addEventListener('error',()=>{videoOK=false;render()});
function play(value){
  playing=!!(value&&!live&&rows.length);
  anchor=performance.now();anchorT=at;
  text('#play',playing?'Ⅱ':'▶');
  $('#play').setAttribute('aria-label',playing?'일시정지':'재생');
  syncVideo();
}
function go(t,reset=true){
  if(!rows.length||live)return;
  at=Math.max(rows[0][15],Math.min(rows.at(-1)[15],t));
  let left=0,right=rows.length;
  while(left+1<right){const mid=(left+right)>>1;if(rows[mid][15]<=at+1e-6)left=mid;else right=mid}
  idx=left;
  if(reset){anchor=performance.now();anchorT=at}
  render();syncVideo(reset);
}
function tick(now){
  if(playing&&now-lastPaint>=32){
    lastPaint=now;go(anchorT+(now-anchor)*.001*speed,false);
    if(at>=rows.at(-1)[15])play(false);
  }
  requestAnimationFrame(tick);
}
function togglePlay(){
  if(live||!rows.length)return;
  if(at>=rows.at(-1)[15])go(0);
  play(!playing);
}
function jump(key){
  if(live||!rows.length)return;
  let t=selection==='R03'?{gate:24,dock:76,orbit:177,avoid:330}[key]:null;
  if(t==null||!rows.some(r=>r[15]===t&&scene(r)===key)){
    const subset=rows.filter(r=>scene(r)===key&&(key!=='dock'||r[16]===5)&&(key!=='orbit'||r[16]===13));
    if(subset.length)t=subset[Math.floor(subset.length*.5)][15];
    else t=rows.find(r=>scene(r)===key)?.[15];
  }
  if(t!=null)go(t);
}
$('#context').onclick=e=>{
  if(live||!e.target.dataset.to)return;
  const k=e.target.dataset.to;
  const subset=rows.filter(r=>k==='look'?r[16]===5:k==='in'?r[16]===8:k==='min'?r.gate:r[16]===13&&r.orbit.i===Number(k));
  const t=k==='min'?subset.at(-1)?.gate.min.time:subset[Math.floor(subset.length*(k==='in'?.4:.6))]?.[15];
  if(t!=null){play(false);go(t)}
};
function resetDisplay(){
  snapshots=[];html('#context','');html('#detail','');
  rows=[];params=[];at=idx=0;plot.innerHTML='';$('#mini').innerHTML='';
  video.hidden=sensor.hidden=true;tabs.forEach(b=>b.removeAttribute('aria-current'));
  html('#metrics','');html('#legend','');$('#mini').style.display='block';text('#camLabel','항적');text('#source','');text('time','--:--.-');text('#state','');
}
function notice(s){text('#notice',s)}
async function loadRun(id){
  play(false); const key=++requestId;
  try{
    if(!id){notice('CSV 열기에서 log_tp.csv를 선택하세요.');return}
    const raw=id==='file'?await userCSV.text():await fetch('/run/'+id).then(res=>{if(!res.ok)throw Error('기록을 찾을 수 없습니다.');return res.text()});
    if(key!==requestId||live)return;
    const data=parseCSV(raw);
    let logs=[];
    if(id!=='file')try{logs=await fetch('/snapshots/'+id).then(r=>r.json())}catch{}
    if(key!==requestId||live)return;
    snapshots=logs.map(o=>({...o,t:data.at(-1)[15]-o.toEnd}));
    data.forEach((r,i)=>annotate(r,data[i-1]));
    selection=id;rows=data;idx=0;params=[];
    hasVideo=id==='R03'&&catalog.video;
    if(hasVideo&&!video.getAttribute('src'))video.src='/video';
    if(!hasVideo)video.pause();
    seek.min=rows[0][15];seek.max=rows.at(-1)[15];
    text('#duration',clock(rows.at(-1)[15]));
    tabs.forEach(b=>b.disabled=!rows.some(r=>scene(r)===b.dataset.jump));
    $('#runs').value=id;
    notice('');go(id==='R03'?24:id==='offline'?77:rows[0][15]);
  }catch(err){notice(err.message);$('#runs').value=selection||''}
}
function updateGCS(p){
  if(!live||!p.rows?.length)return;
  if(session===p.session&&p.seq<=seq)return;
  if(session!==p.session||p.rows[0][15]<rows.at(-1)?.[15]){
    rows=[];session=p.session;seq=-1;
  }
  if(p.seq<=seq)return;
  seq=p.seq;params=p.params||[];
  for(const r of p.rows){
    annotate(r,rows.at(-1),params);
    rows.push(r);
  }
  if(rows.length>30000)rows.splice(0,5000);
  idx=rows.length-1;at=rows[idx][15];lastGCS=performance.now();
  render();health();
}
function health(){
  if(!live)return;
  const now=performance.now(),fresh=(t,ms)=>t>0&&now-t<ms;
  const g=fresh(lastGCS,1700),c=fresh(lastCam,1600),l=fresh(lastScan,950);
  for(const [key,ok,title] of [['gcs',g,'GCS'],['ros',ros==='ROS 2',ros],['lidar',l,'LiDAR'],['cam',c,'카메라']]){
    text('#'+key,title+(key==='ros'?'':ok?' 연결':' 대기'));
    $('#'+key).classList.toggle('ok',ok);
  }
  notice(g?'':rows.length?(rows.at(-1)[16]===18?'주행 종료':'GCS 수신 중단 · 마지막 기록 표시 중'):'주행 데이터 대기 중 · 아래 연결 방법을 확인하세요.');
  if(!g&&rows.length){sensor.hidden=true;$('#mini').style.display='block';$('#mini').innerHTML=track(rows[idx],true);text('#camLabel','마지막 항적')}
  else if(c&&!rows.length){sensor.hidden=false;text('#camLabel','카메라 + 라이다 인지')}
  else if(!c&&!rows.length){sensor.hidden=true;text('#camLabel','카메라 대기')}
  if(!rows.length)plot.innerHTML=label(300,205,'GCS 연결 대기');
}
function changeMode(on){
  if(live===on)return;
  play(false);live=on;requestId++;
  events?.close();events=null;
  resetDisplay();notice('');
  $('#controls').hidden=on;$('#connection').hidden=!on;
  $('#live').setAttribute('aria-pressed',String(on));$('#replay').setAttribute('aria-pressed',String(!on));
  tabs.forEach(b=>b.disabled=true);
  if(!on){loadRun(selection||catalog?.ids[0]);return}
  session=null;seq=-1;scan=null;lastGCS=lastScan=lastCam=0;ros='대기';
  events=new EventSource('/live');
  const source=events;
  function listen(type,fn){source.addEventListener(type,e=>{if(events===source)fn(JSON.parse(e.data))})}
  listen('ros',v=>{ros=v;health()});
  listen('ranges',v=>{scan=v;lastScan=performance.now()});
  listen('camera',v=>{sensor.src='data:image/jpeg;base64,'+v;lastCam=performance.now()});
  listen('gcs',updateGCS);
  source.onerror=()=>{if(source===events){ros='서버 재접속 중';health()}};
  health();
}
setInterval(()=>{if(live){if(lastGCS&&performance.now()-lastGCS<1700)render();health()}},500);
$('#replay').onclick=()=>changeMode(false);
$('#live').onclick=()=>changeMode(true);
$('#help').onclick=()=>$('dialog').showModal();
$('#play').onclick=togglePlay;
$('#home').onclick=()=>go(0);
$('#speed').onchange=e=>{e.target.blur();speed=parseFloat(e.target.value);play(playing)};
$('#runs').onchange=e=>{e.target.blur();loadRun(e.target.value)};
$('#open').onclick=()=>$('#file').click();
$('#file').onchange=async e=>{
  const f=e.target.files[0];e.target.value='';if(!f)return;
  const old=userCSV;userCSV=f;
  try{parseCSV(await f.text())}catch(err){userCSV=old;notice(err.message);return}
  if(live)return;
  if(!$('#runs option[value=file]'))$('#runs').add(new Option('내 CSV','file'));
  loadRun('file');
};
seek.oninput=()=>go(Number(seek.value));
tabs.forEach(b=>b.onclick=()=>jump(b.dataset.jump));
$('#full').onclick=()=>document.fullscreenElement?document.exitFullscreen():document.documentElement.requestFullscreen();
document.addEventListener('keydown',e=>{
  if(e.ctrlKey||e.altKey||e.metaKey||$('dialog').open||e.target.tagName==='SELECT')return;
  if(e.key.toLowerCase()==='f')$('#full').click();
  if(live)return;
  if(e.key==='Home'){e.preventDefault();go(0)}
  if(e.code==='Space'){e.preventDefault();togglePlay()}
  if(e.key==='ArrowLeft'||e.key==='ArrowRight'){e.preventDefault();go(at+(e.key==='ArrowLeft'?-1:1)*(e.shiftKey?5:1))}
  if(['1','2','3','4'].includes(e.key))tabs[Number(e.key)-1].click();
});
async function init(){
  try{
    catalog=await fetch('/runs').then(r=>r.json());
    catalog.ids.forEach(id=>$('#runs').add(new Option(id==='offline'?'오프라인':id,id)));
    selection=catalog.ids.includes('R03')?'R03':catalog.ids[0];
    if(location.hash==='#live')changeMode(true);
    if(!live)await loadRun(selection);
    requestAnimationFrame(tick);
  }catch(e){notice('서버를 확인하세요. '+e.message)}
}
init();
