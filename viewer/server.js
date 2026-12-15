// Local read-only viewer. No package installation, external requests or control endpoints.
'use strict';
const http = require('node:http');
const fs = require('node:fs');
const path = require('node:path');
const dgram = require('node:dgram');
const { spawn } = require('node:child_process');
const readline = require('node:readline');
const port = Number(process.env.TP_VIEW_PORT||18765), host = '127.0.0.1';
const root = path.dirname(__dirname);
const video = path.join(root,'docs','R03_full_run_x8.mp4');
const runs = new Map();
for (let n=1;n<=5;n++) {
  const id='R0'+n;
  const csv=path.join(root,'exp_runs','FINAL','M2_FINAL_'+id,'log_tp.csv');
  if (fs.existsSync(csv)) runs.set(id,csv);
}
// Optional offline teaching run supplied alongside the slide deck.
const practice=path.join(root+'_PPT','뷰어_연습용_오프라인.csv');
if(fs.existsSync(practice))runs.set('offline',practice);
const clients=new Set();
let child, retry, idle, lastPacket, rosStatus='대기';
function send(to,type,message){
  if(!to.destroyed && to.writableLength<600000) to.write('event: '+type+'\ndata: '+JSON.stringify(message)+'\n\n');
}
function emit(type,data){for (const c of clients) send(c,type,data)}
function status(label){rosStatus=label;emit('ros',label)}
function startRos(){
  if(child || !clients.size) return;
  status('ROS 연결 중');
  const cmd='source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID='+Number(process.env.TP_VIEW_DOMAIN||7)+' && exec python3 -u -';
  const win=process.platform==='win32';
  const p=child=spawn(win?'wsl.exe':'bash',win?['--exec','bash','-c',cmd]:['-c',cmd],{windowsHide:true});
  p.stdin.on('error',()=>{});
  p.stdin.end(fs.readFileSync(path.join(__dirname,'sensors.py')));
  p.stderr.on('data',b=>process.stderr.write(b));
  p.on('error',e=>console.error(e.message));
  const lines=readline.createInterface({input:p.stdout});
  lines.on('line',line=>{
    if(child!==p) return;
    try{
      const [type,v]=JSON.parse(line);
      if(type==='ready')status('ROS 2');
      if(type==='ranges' || type==='camera')emit(type,v);
    }catch{ /* WSL startup notices */ }
  });
  p.on('close',()=>{
    if(child!==p)return;
    child=null;status('ROS 대기');
    if(clients.size)retry=setTimeout(startRos,7000);
  });
}
const udp=dgram.createSocket('udp4');
udp.on('message',buf=>{
  try{
    const packet=JSON.parse(buf.toString());
    if(!Array.isArray(packet.rows)||!packet.rows.length||!packet.rows.every(r=>Array.isArray(r)&&(r.length===30||r.length===40)&&r.every(Number.isFinite)))return;
    lastPacket={data:packet,at:Date.now()};
    emit('gcs',packet);
  }catch{ /* discard incomplete frames */ }
});
function streamFile(req,res,file,type){
  if(!file || !fs.existsSync(file))return res.writeHead(404).end();
  const size=fs.statSync(file).size;
  const match=/^bytes=(\d+)-(\d*)$/.exec(req.headers.range||'');
  const start=match?Number(match[1]):0,end=match&&match[2]?Math.min(size-1,Number(match[2])):size-1;
  if(start>end)return res.writeHead(416,{'Content-Range':'bytes */'+size}).end();
  const h={'Content-Type':type,'Accept-Ranges':'bytes','Content-Length':end-start+1};
  if(match)h['Content-Range']='bytes '+start+'-'+end+'/'+size;
  res.writeHead(match?206:200,h);
  if(req.method==='HEAD')return res.end();
  const stream=fs.createReadStream(file,{start,end});
  stream.on('error',()=>res.destroy());res.on('close',()=>stream.destroy());stream.pipe(res);
}
const assets={'/':'index.html','/app.js':'app.js','/style.css':'style.css','/geometry.js':'geometry.js'};
const server=http.createServer((req,res)=>{
  const url=req.url.split('?')[0];
  if(![host+':'+port,'localhost:'+port].includes(req.headers.host)||!['GET','HEAD'].includes(req.method))return res.writeHead(403).end();
  res.setHeader('Cache-Control','no-store');
  res.setHeader('Cross-Origin-Resource-Policy','same-origin');
  res.setHeader('Content-Security-Policy',"default-src 'self'; img-src 'self' data:; style-src 'self' 'unsafe-inline'; frame-ancestors 'none'");
  if(url==='/live'){
    res.writeHead(200,{'Content-Type':'text/event-stream','Connection':'keep-alive'});
    clients.add(res);clearTimeout(idle);clearTimeout(retry);
    send(res,'ros',rosStatus);
    if(lastPacket && Date.now()-lastPacket.at<700)send(res,'gcs',lastPacket.data);
    startRos();
    const ping=setInterval(()=>res.write(': ping\n\n'),10000);
    res.on('close',()=>{
      clearInterval(ping);clients.delete(res);
      if(!clients.size)idle=setTimeout(()=>{if(!clients.size && child)child.kill()},2000);
    });return;
  }
  if(url==='/identity')return res.writeHead(200).end('tp_auto_viewer');
  if(url.startsWith('/snapshots/')){
    const file=runs.get(url.slice(11));
    const list=[];
    if(file&&file!==practice)try{
      const folder=path.dirname(file);
      const end=JSON.parse(fs.readFileSync(path.join(folder,'params.json'),'utf8')).sim_end;
      const txt=fs.readFileSync(path.join(folder,'tp_auto_percep.log'),'utf8');
      for(const line of txt.split('\n')){
        const match=line.match(/\[([\d.]+)\].*표식 (.*)/);
        if(!match)continue;
        const marks=Array.from(match[2].matchAll(/([1-5])\/([0-3])\s+([+\-]?\d+)°/g),m=>m.slice(1).map(Number));
        if(marks.length)list.push({toEnd:end-Number(match[1]),marks});
      }
    }catch{}
    return res.writeHead(200,{'Content-Type':'application/json'}).end(JSON.stringify(list));
  }
  if(url==='/runs')return res.writeHead(200,{'Content-Type':'application/json'}).end(JSON.stringify({ids:[...runs.keys()],video:fs.existsSync(video)}));
  if(url==='/video')return streamFile(req,res,video,'video/mp4');
  if(url.startsWith('/run/'))return streamFile(req,res,runs.get(url.slice(5)),'text/csv');
  if(!Object.hasOwn(assets,url))return res.writeHead(404).end();
  streamFile(req,res,path.join(__dirname,assets[url]),url==='/'?'text/html; charset=utf-8':url.endsWith('.js')?'text/javascript; charset=utf-8':'text/css');
});
function openViewer(){
  spawn('explorer.exe',['http://'+host+':'+port+(process.argv.includes('--live')?'/#live':'/')],{windowsHide:true,detached:true,stdio:'ignore'}).unref();
}
function fail(e){
  if(e.code==='EADDRINUSE'&&process.argv.includes('--open')&&process.platform==='win32'){
    const probe=http.get('http://'+host+':'+port+'/identity',res=>{
      let id='';
      res.on('data',part=>id+=part);
      res.on('end',()=>{
        if(id!=='tp_auto_viewer'){console.error(e.message);process.exit(1)}
        openViewer();process.exit(0);
      });
    });
    probe.setTimeout(1800,()=>probe.destroy());
    probe.on('error',()=>{console.error(e.message);process.exit(1)});
    return;
  }
  console.error(e.message);process.exit(1);
}
udp.on('error',fail);server.on('error',fail);
udp.bind(port+1,host,()=>server.listen(port,host,()=>{
  console.log('TP_auto viewer   http://'+host+':'+port+'   (Ctrl+C to stop)');
  if(process.argv.includes('--open')&&process.platform==='win32')openViewer();
}));
process.on('exit',()=>{if(child)child.kill()});
