// All navigation coordinates use [north, east], headings clockwise from north, in radians.
export const RAD = Math.PI / 180;
export const wrap = a => Math.atan2(Math.sin(a), Math.cos(a));
export const gates = [[-26,0],[-20.5,2.6],[-15,2.6],[-9.5,0],[-4,-2.6],[1.5,-2.6]];
export const docks = [-8.6,0,8.6];
export const buoys = [[28,-31],[23,-57],[7,-42]];
export const modes = ['Wait','Gate','WP1Go','WP1Hold','DockLookGo','DockLook','DockGo','DockAlign','DockIn','DockOut','DockExit','SearchGo','SearchLook','SearchOrbit','WP2Go','WP2Hold','Avoid','Goal','Finish','CmdWait'];
export const fields='x_n,y_n,psi,u,v,r,FL,FR,FB,X,Y,N,x_true,y_true,valid,t,sf_mode,psi_cmd,u_cmd,v_cmd,x_cmd,y_cmd,gmode,dock_e,odir,turns,bcol,oa,tgt_col,tgt_shp'.split(',');
export function parseCSV(text) {
  const [header,...lines]=text.trim().split(/\r?\n/);
  const names=header.split(',').map(s=>s.trim().replaceAll('"',''));
  const cols=fields.map(k=>names.indexOf(k));
  if(extension.every(k=>names.includes(k)))cols.push(...extension.map(k=>names.indexOf(k)));
  if(cols.includes(-1))throw Error('log_tp.csv 30열 형식을 확인하세요.');
  const rows=[];
  for(const line of lines){
    if(!line.trim())continue;
    const cells=line.split(',');
    const row=cols.map(i=>cells[i]?.trim()?Number(cells[i]):NaN);
    if(!row.every(Number.isFinite)||row[15]<0||row[15]<rows.at(-1)?.[15]||!modes[row[16]])throw Error('시간 순서 또는 주행 데이터 오류');
    if(row[14]>=.5)rows.push(row);
  }
  if(!rows.length)throw Error('유효한 주행 데이터가 없습니다.');
  return rows;
}

// Track the previous endpoint as in TP_auto_gcs.m gate_src(). Never assume a
// new line segment for every camera correction within the same gate.
export function gateState(r,prev,delta=3.5) {
  const end=[r[20],r[21]];
  const index=gates.reduce((best,p,i)=>Math.hypot(p[0]-end[0],p[1]-end[1])<
    Math.hypot(gates[best][0]-end[0],gates[best][1]-end[1])?i:best,0);
  const start=prev?(prev.index===index?prev.start:prev.end):(index?gates[index-1]:r.slice(0,2));
  const angle=Math.atan2(end[1]-start[1],end[0]-start[0]);
  const error=-(r[0]-start[0])*Math.sin(angle)+(r[1]-start[1])*Math.cos(angle);
  return {index,start,end,angle,error,delta,los:angle-Math.atan(error/delta)};
}

// TP_auto_FakePercep.m world geometry: circular objects and four finite walls.
const circles=[...buoys.map(([n,e])=>[n,e,.6]),[-11,-34,.9],[-43,-44,.9],[-11,-54,.9],[-43,-64,.9],
 [-26,-31.8,.9],[-40,-31.8,.9],[-44.8,-49,.9],[-10.2,-59,.9],[-14,-67.5,.9],
 [-8.6,-39,.7],[-45.4,-59,.7],[-8.6,-67,.7],[-10,-30,.75],[-20,-30,.75],[-34,-70,.75],[-44,-70,.75]];
const edges=[];
for(const [e,n,yaw] of [[-34,-33.5,91.2],[-44,-20.5,88.6],[-54,-33.5,91.6],[-64,-20.5,88.8]]){
  const x=Math.sin(yaw*RAD),y=Math.cos(yaw*RAD);
  for(const l of [-11,11])circles.push([n+l*x,e+l*y,.9]);
  const rect=[[11,.45],[11,-.45],[-11,-.45],[-11,.45]].map(([l,h])=>[n+l*x+h*y,e+l*y-h*x]);
  rect.forEach(([a,b],i)=>edges.push([a,b,rect[(i+1)%4][0]-a,rect[(i+1)%4][1]-b]));
}
export function mapScan([n,e,psi]){
  return Array.from({length:72},(_,i)=>{
    const a=psi+(i-36)*5*RAD, x=Math.cos(a), y=Math.sin(a);
    let dist=40;
    for(const [u,v,r] of circles){
      const dx=n-u,dy=e-v,b=dx*x+dy*y,disc=b*b-dx*dx-dy*dy+r*r;
      if(disc>=0){const d=-b-Math.sqrt(disc);if(d>0)dist=Math.min(dist,d)}
    }
    for(const [u,v,s,t] of edges){
      const den=x*t-y*s;
      if(Math.abs(den)<1e-9)continue;
      const d=((u-n)*t-(v-e)*s)/den, f=((u-n)*y-(v-e)*x)/den;
      if(d>0&&f>=0&&f<=1)dist=Math.min(dist,d);
    }
    return dist;
  });
}

// Re-evaluate only the candidate mask. The selected heading is ALWAYS psi_cmd.
export function candidates([n,e,psi],scan,params=[]){
  const [look=8,keep=2.9,n0=-46,n1=-8,e0=-70,e1=-30,margin=2]=params.slice(7);
  const inside=n>n0-1&&n<n1+1&&e>e0&&e<e1;
  function test(depth){
    const mask=Array.from({length:37},(_,i)=>{
      const th=(i-18)*5*RAD;
      if(scan.some((r,k)=>{
        if(r>=depth)return false;
        const a=wrap((k-36)*5*RAD-th);
        return Math.abs(a)<Math.PI/2 && r*Math.abs(Math.sin(a))<keep && r*Math.cos(a)<depth;
      }))return false;
      const pn=n+depth*Math.cos(psi+th),pe=e+depth*Math.sin(psi+th);
      return !(inside&&pe>e0&&pe<e1&&(pn<n0+margin||pn>n1-margin));
    });
    return {depth,mask};
  }
  const first=test(look);
  return first.mask.some(Boolean)?first:test(.6*look);
}

// Actual collision envelopes used by tools/exp/exp_collision.m. Coordinates
// are forward/starboard metres. Sphere cross sections depend on part height.
export const parts=[[-2.40,2.53,-1.23,1.23,1.2],[-2.77,-2.47,.955,1.105,.50],[-2.77,-2.47,-1.105,-.955,.50],[-2.82,-2.64,.79,1.27,.05],[-2.82,-2.64,-1.27,-.79,.05]];
export const clamp=(v,a,b)=>Math.min(b,Math.max(a,v));
export const grade=d=>d<=.05?'접촉':d<.6?'위험':d<1?'주의':'여유';
export function clearance(r,n,e){
  const c=Math.cos(r[2]),s=Math.sin(r[2]),dn=n-r[12],de=e-r[13];
  const x=c*dn+s*de,y=c*de-s*dn;
  let best={d:Infinity};
  for(const [x0,x1,y0,y1,z1] of parts){
    const u=clamp(x,x0,x1),v=clamp(y,y0,y1);
    const radius=Math.sqrt(.75**2-Math.max(0,.75-z1)**2);
    const d=(Math.hypot(x-u,y-v)||-Math.min(x-x0,x1-x,y-y0,y1-y))-radius;
    if(d<best.d)best={d,q:[r[12]+u*c-v*s,r[13]+u*s+v*c],radius};
  }
  return best;
}
export function gateInfo(r,prev,delta){
  const g=gateState(r,prev,delta);
  // Use the nearest of all six buoys on each side even after a waypoint switch.
  const sides=[-1,1].map(sign=>gates.map(([n,e],i)=>{
    const center=[n,e+sign*4.5];
    return {...clearance(r,...center),center,i};
  }).reduce((a,b)=>a.d<b.d?a:b));
  const nearest=sides[0].d<sides[1].d?sides[0]:sides[1];
  const min=prev?.min?.d<=nearest.d?prev.min:{...nearest,time:r[15]};
  return {...g,sides,nearest,min};
}
export function pickBay(r){
  if(r.length<39)return null;
  const match=[0,1,2].filter(i=>r[36+i]>0&&r[30+i]===r[28]);
  const full=match.find(i=>r[33+i]===r[29]);
  return {index:full??match[0]??1,reason:full!=null?'색과 모양 일치':match.length?'색만 일치':'일치 없음 · 중앙 기본값'};
}
export function annotate(r,prev,params=[]){
  const state=r[16],before=prev?.[16];
  if(state===1)r.gate=gateInfo(r,prev?.gate,params[1]||3.5);
  r.since=before===state?prev.since:r[15];
  if(state>=6&&state<=10)r.decision=before===5?prev:prev?.decision;
  if(state>=11&&state<=13){
    const norm=(p,n,e)=>Math.hypot(n-p[0],e-p[1]);
    const closest=(n,e)=>buoys.map((p,i)=>({i,d:norm(p,n,e)})).sort((a,b)=>a.d-b.d)[0].i;
    const i=state===13?closest(r[20],r[21]):state===12?(prev?.orbit?.i??closest(r[0],r[1])):closest(r[20],r[21]);
    const center=state===13?r.slice(20,22):buoys[i];
    const dir=state===13?r[24]:0,R=params[5]||4.5;
    const distance=norm(center,r[0],r[1]);
    const q=i===2||params.searchMode===1?[-2,-28]:buoys[i+1];
    const err=dir*wrap(Math.atan2(q[1]-r[1],q[0]-r[0])-r[2]);
    r.orbit={i,center,dir,R,distance,exit:err<.6&&err>-2,turn:dir*r[25]};
  }
}
export const extension=['bay_c1','bay_c2','bay_c3','bay_s1','bay_s2','bay_s3','bay_n1','bay_n2','bay_n3','buoy_obs'];
