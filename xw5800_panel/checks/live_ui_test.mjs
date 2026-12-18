import {spawn} from "node:child_process";
import {once} from "node:events";
import {writeFileSync, mkdtempSync, rmSync} from "node:fs";
import {fileURLToPath} from "node:url";
import {join} from "node:path";
import {tmpdir} from "node:os";
import assert from "node:assert/strict";
const home=mkdtempSync(join(tmpdir(),"ui-check-"));
const root=fileURLToPath(new URL("../",import.meta.url));
import {createServer} from "node:http";
import {readFileSync} from "node:fs";
const sid="1234abcd-TEST-ONLY";
const initial = () => ({
 mode:"live", enabled:false, ready:true, stopped:true, busy:false, expires_ms:0, blocked:{hand:"四槽未标定"},
 arm:[42.5, -1.2, 3.8, 5.1, -0.5, null], hand:null, hand_rad:[.52,.22,.3,null], torso:[-12.5,null],
 available:["x+","x-","yaw+","waist+","knee+"], reason:"离线替身 · 测试数据",
 age_ms:25, cameras:{head:true,wrist:true,external:false},session:sid,seq:0,last:null
});
let snapshot=initial(), commandDelay=0, noFrames=false, lose=false, reject=false, stateDelay=0, frameAge=5;
let leaseReads=0, freshReads=0, calls=[], frames={};
const curveCatalog={window_max:20,max_series:8,topics:[
 {topic:"/control/left/arm/joint_states",label:"左臂关节状态",series:[
  {id:"arm.effort.6",label:"J6 力矩",unit:"N·m"},{id:"arm.effort.7",label:"J7 力矩",unit:"N·m"},
  {id:"arm.position.1",label:"J1 角度",unit:"rad"}]},
 {topic:"/control/left/hand/joint_states",label:"左手关节状态",series:[
  {id:"hand.position.0",label:"拇指 l41j",unit:"rad"}]},
 {topic:"/arm/left/tactile/finger0",label:"左手指尖触觉（拇指）",series:[
  {id:"tactile.finger0.max",label:"拇指最大压力",unit:"raw"}]}
]};
function curveReply(url){
 const u=new URL(url,"http://127.0.0.1");
 if(!u.searchParams.get("series"))return {window:10,catalog:curveCatalog};
 const ids=u.searchParams.get("series").split(",").filter(Boolean);
 const windowS=Number(u.searchParams.get("window")||10);
 const all=curveCatalog.topics.flatMap(t=>t.series.map(s=>({...s,topic:t.topic})));
 return {window:windowS,series:ids.map((id,idx)=>{
  const meta=all.find(z=>z.id===id);
  if(!meta)return {id,topic:"",label:id,unit:"",samples:[]};
  const samples=[];const n=Math.max(2,Math.round(windowS*5));
  for(let i=0;i<=n;i++)samples.push([-windowS+windowS*i/n,Math.sin(i/8+idx)*2+idx+1]);
  return {id,topic:meta.topic,label:meta.label,unit:meta.unit,samples};
 })};
}
const server=createServer(async(req,res)=>{
 const reply=(code,type,data)=>{
  res.writeHead(code,{"Content-Type":type,"Cache-Control":"no-store"});
  res.end(data);
 };
 if(req.url.startsWith("/api/state")){
  if(req.headers["x-panel-session"]===sid)leaseReads++;
  else freshReads++;
  if(stateDelay)await delay(stateDelay);
  if(lose)return reply(503,"application/json","{}");
  return reply(200,"application/json",JSON.stringify(snapshot));
 }
 if(req.url.startsWith("/api/curves"))return reply(200,"application/json",JSON.stringify(curveReply(req.url)));
 if(req.url.startsWith("/api/frame/")){
  const view=req.url.split("/").at(-1);
  if(noFrames || !frames[view])return reply(503,"text/plain","");
  if(frameAge!==null)res.setHeader("X-Panel-Frame-Age-Ms",String(frameAge));
  return reply(200,"image/jpeg",frames[view]);
 }
 if(req.url==="/api/command"){
  let raw="";for await(const chunk of req)raw+=chunk;
 const data=JSON.parse(raw);calls.push(data);
 assert.equal(data.session,sid);
 assert.deepEqual(Object.keys(data).sort(),["action","id","seq","session","step"]);
 const enabling=data.action==="enable"&&snapshot.no_auth===true;
 const recovery=data.action==="clear_fault";
 assert(!["enable","reset"].includes(data.action)||enabling);
 assert(!recovery||snapshot.recoverable===true);
 const safety=["stop","disable"].includes(data.action);
 if(!safety && !enabling && !recovery && reject)return reply(409,"application/json",JSON.stringify({...snapshot,error:"测试拒绝"}));
 if(!safety && !enabling && !recovery){
  assert.equal(data.seq,snapshot.seq);
  assert(snapshot.enabled&&!snapshot.stopped&&snapshot.ready&&!snapshot.busy&&snapshot.available.includes(data.action));
 }
 snapshot.seq++;
 if(safety){snapshot.stopped=true;snapshot.enabled=false;snapshot.expires_ms=0;}
 if(enabling){snapshot.enabled=true;snapshot.stopped=false;snapshot.ready=true;snapshot.other_page=false;snapshot.reason="离线替身 · 测试数据";snapshot.expires_ms=31536000000;}
 if(recovery){snapshot.recoverable=false;snapshot.ready=true;snapshot.stopped=false;snapshot.enabled=true;snapshot.stop_status=null;snapshot.expires_ms=31536000000;}
  snapshot.last={action:data.action, ok:true, message:"替身收到 "+data.action};
  const answer=JSON.stringify(snapshot);
  if(!safety&&commandDelay)await delay(commandDelay);
  return reply(200,"application/json",answer);
 }
 if(req.url==="/scene.js")return reply(200,"text/javascript","window.drawRobotScene=()=>{throw Error('simulation scene forbidden')}");
 const file=({"/":"index.html","/app.js":"app.js","/style.css":"style.css"})[req.url];
 if(!file)return reply(404,"text/plain","");
 reply(200,({"index.html":"text/html; charset=utf-8","app.js":"text/javascript; charset=utf-8","style.css":"text/css"})[file],readFileSync(join(root,"web",file)));
});
server.listen(0,"127.0.0.1");
const chrome=spawn("/usr/bin/google-chrome",["--headless=new","--remote-debugging-pipe","--user-data-dir="+home,"--disable-background-networking","--disable-sync","--no-first-run","--disable-default-apps","--disable-extensions","--no-default-browser-check","--no-proxy-server","--disable-component-update","--disable-features=MediaRouter,OptimizationHints","--host-resolver-rules=MAP * ~NOTFOUND,EXCLUDE 127.0.0.1","--disable-gpu","about:blank"],{stdio:["ignore","ignore","pipe","pipe","pipe"],env:{...process.env,HOME:home,XDG_CONFIG_HOME:home,XDG_CACHE_HOME:home}});
let buffer="",counter=0,tasks=new Map(),sessionId,events=[];
chrome.stderr.on("data",s=>{if(s.toString().includes("FATAL"))console.error(s.toString())});
chrome.stdio[4].setEncoding("utf8");
chrome.stdio[4].on("data",s=>{
 buffer+=s;
 while(buffer.includes("\0")){
  const i=buffer.indexOf("\0"), msg=JSON.parse(buffer.slice(0,i));buffer=buffer.slice(i+1);
  if (msg.id){ const fn=tasks.get(msg.id);tasks.delete(msg.id);fn(msg);}
  else if(msg.method==="Runtime.exceptionThrown"||msg.method==="Runtime.consoleAPICalled"&&msg.params.type==="error")events.push(msg.params);
 }
});
function cdp(method,params={},sid=sessionId){
 const id=++counter;
 return new Promise((res,rej)=>{
  tasks.set(id,m=>m.error?rej(Error(JSON.stringify(m.error))):res(m.result));
  chrome.stdio[3].write(JSON.stringify({id,sessionId:sid,method,params})+"\0");
 })
}
const delay=n=>new Promise(r=>setTimeout(r,n));
async function evaluate(expression){
 const r=await cdp("Runtime.evaluate",{expression,returnByValue:true,awaitPromise:true});
 if(r.exceptionDetails)throw Error(r.exceptionDetails.exception?.description||r.exceptionDetails.text);
 return r.result.value;
}
const wait=expression=>evaluate(`new Promise((res,rej)=>{const end=performance.now()+3000;function check(){if(${expression})res(true);else if(performance.now()>end)rej(Error("timeout " + document.body.dataset.status + " " + document.querySelector("#reason")?.textContent));else requestAnimationFrame(check)}check()})`);
async function size(width,height,dpr=1){await cdp("Emulation.setDeviceMetricsOverride",{width,height,deviceScaleFactor:dpr,mobile:false});await delay(140)}
async function snap(name){const {data}=await cdp("Page.captureScreenshot",{format:"png"});writeFileSync(name+".png",Buffer.from(data,"base64"))}
async function point(selector){return evaluate(`(()=>{const r=document.querySelector('${selector}').getBoundingClientRect();return {x:r.x+r.width/2,y:r.y+r.height/2}})()`)}
async function click(selector){
 const pt=await point(selector);
 await cdp("Input.dispatchMouseEvent",{type:"mousePressed",button:"left",buttons:1,clickCount:1,...pt});
 await cdp("Input.dispatchMouseEvent",{type:"mouseReleased",button:"left",buttons:0,clickCount:1,...pt});
}
async function key(code,repeat=0){
 const key=code.startsWith("Key")?code.slice(3).toLowerCase():code.startsWith("Digit")?code.slice(5):code==="Space"?" ":code;
 const windowsVirtualKeyCode=({Enter:13,Escape:27,Space:32})[code]||key.toUpperCase().charCodeAt(0);
 const event={code,key,windowsVirtualKeyCode};
 await cdp("Input.dispatchKeyEvent",{type:"rawKeyDown",...event});
 for(let i=0;i<repeat;++i)await cdp("Input.dispatchKeyEvent",{type:"rawKeyDown",autoRepeat:true,...event});
 await cdp("Input.dispatchKeyEvent",{type:"keyUp",...event});
}
const timeout=setTimeout(()=>{server.close();chrome.kill();process.exit(1)},100000);
try {
 if(!server.listening)await once(server,"listening");
 const url="http://127.0.0.1:"+server.address().port+"/";
 const info=await cdp("Target.getTargets");
 const id=info.targetInfos.find(x=>x.type==="page").targetId;
 sessionId=(await cdp("Target.attachToTarget",{targetId:id,flatten:true})).sessionId;
 await cdp("Page.enable");await cdp("Runtime.enable");await cdp("Page.bringToFront");
 await size(1280,720);
 for(const view of ["head","wrist"]){
  const data=await evaluate(`(()=>{const c=document.createElement("canvas");c.width=640;c.height=480;const x=c.getContext("2d");
   x.fillStyle="${view==="head"?"#23303e":"#303e37"}";x.fillRect(0,0,640,480);
   x.strokeStyle="#afc5d43b";
   for(let i=0;i<640;i+=40){x.beginPath();x.moveTo(i,0);x.lineTo(i,480);x.stroke();x.beginPath();x.moveTo(0,i);x.lineTo(640,i);x.stroke();}
   x.textAlign="center";x.fillStyle="white";x.font="24px sans-serif";x.fillText("离线测试图 · ${view}",320,248);
   return c.toDataURL("image/jpeg").split(",")[1]})()`);
  frames[view]=Buffer.from(data,"base64");
 }
 if (process.argv.includes("--http")) {
  const {integration}=await import("./wiring_ui_test.mjs");
  await integration({root,frames,cdp,evaluate,wait,click,key,delay,snap,events});
 } else {
 await cdp("Page.navigate",{url});
 await delay(500);
 const status=async s=>wait('document.body.dataset.status==="'+s+'"');
 const enabled=async()=>{snapshot.enabled=true;snapshot.stopped=false;snapshot.seq++;snapshot.expires_ms=30000;snapshot.last={action:"enable",ok:true,message:"替身终端授权"};await status("enabled");};
 const disabled=async selector=>evaluate('document.querySelector("'+selector+'").disabled');
 await status("readonly");
 assert.equal(calls.length,0);
 assert.equal(freshReads,1);
 assert(leaseReads>0);
 assert(await disabled("#reset")&&await disabled("#toggle-control")&&await disabled("#x-plus"));
 assert.equal(await evaluate('document.getElementById("session-id").textContent'),"会话 1234abcd");
 assert.equal(await evaluate('document.getElementById("value-thumb").textContent'),"0.520 rad");
 assert.equal(await evaluate('document.getElementById("value-knee").textContent'),"—");
 assert.equal(await evaluate('document.getElementById("axis-0").textContent'),"+42.5 mm");
 await key("KeyP");await key("KeyR");await key("KeyW");
 assert.equal(calls.length,0);
 await wait('document.querySelectorAll("#curve-legend .curve-chip").length===2');
 await wait('document.getElementById("curve-empty").hidden===true');
 assert.deepEqual(await evaluate('[...document.querySelectorAll("#curve-series optgroup")].map(g=>g.label)'),[
   "快捷预设","/control/left/arm/joint_states","/control/left/hand/joint_states","/arm/left/tactile/finger0"]);
 await evaluate('(()=>{const s=document.getElementById("curve-series");s.value="tactile.finger0.max";})()');
 await click("#curve-add");
 await wait('document.querySelectorAll("#curve-legend .curve-chip").length===3');
 await wait('document.getElementById("curve-value-2").textContent.includes("raw")');
 await click("#curve-remove-0");
 await wait('document.querySelectorAll("#curve-legend .curve-chip").length===2');
 await click("#curve-clear");
 await wait('document.querySelectorAll("#curve-legend .curve-chip").length===0');
 await wait('document.getElementById("curve-empty").hidden===false');
 assert.match(await evaluate('document.getElementById("curve-empty").textContent'),/添加曲线/);
 console.log("PASS realtime curve catalog, default wrist torque, add/remove/clear and empty message");
 console.log("PASS read-only, no requests, session prefix, unknown fields, terminal-only authorization");
 assert.equal(await evaluate('getComputedStyle(document.querySelector("#view-head .view-label")).display'),"flex");
 assert.equal(await evaluate('getComputedStyle(document.querySelector("#view-wrist .view-label")).display'),"flex");
 assert.equal(await evaluate('document.querySelector("#view-head .view-label").textContent'),"头部相机");
 assert.equal(await evaluate('document.querySelector("#view-wrist .view-label").textContent'),"左腕相机");
 await enabled();
 assert.equal(calls.length,0);
 assert.equal(await disabled("#x-plus"),false);
 assert.equal(await evaluate('document.getElementById("reason").textContent'),"离线替身 · 测试数据");
 snapshot.enabled=false;snapshot.stopped=true;snapshot.expires_ms=0;snapshot.seq++;await status("readonly");
 assert.equal(calls.length,0);
 assert.match(await evaluate('document.getElementById("reason").textContent'),/enable 1234abcd/);
 assert.equal(await evaluate('document.getElementById("support-hand").textContent'),"四槽未标定");
 assert.equal(await evaluate('document.getElementById("yaw-plus").dataset.reason'),"该方向缺少实测反馈");
 assert.match(await evaluate('document.getElementById("support-arm").textContent'),/支持 W S/);
 console.log("PASS terminal authorization, per-axis reasons and read-only guidance");
 await evaluate('(()=>{const s=document.getElementById("curve-series");s.value="preset:wrist";})()');
 await click("#curve-add");
 await wait('document.querySelectorAll("#curve-legend .curve-chip").length===2');
 for(const [w,h,dpr] of [[1280,720,1],[1366,768,1],[1440,900,1],[1920,1080,1],[390,844,1],[1280,720,2]]) {
  await size(w,h,dpr);
  const failures=await evaluate(`[...document.querySelectorAll("button,.live-status,.live-info")].filter(b=>{
   const r=b.getBoundingClientRect();
   if (!r.width)return false;
   const desktop=innerWidth>960;
   return r.x<0||r.right>innerWidth+1||document.documentElement.scrollWidth>innerWidth+1||
    (desktop&&(r.y<0||r.bottom>innerHeight+1))||b.scrollHeight>b.clientHeight+2||
    (desktop&&b.tagName==="BUTTON"&&document.elementFromPoint(r.x+r.width/2,r.y+r.height/2)?.closest("button")!==b);
  }).map(b=>b.id||b.className)`);
  console.log("layout",w,h,dpr,failures);
  assert.deepEqual(failures,[]);
  if(process.env.CAPTURE&&dpr===1)await snap("fixture-"+w);
 }
 await size(1280,720);
 await click("#view-wrist");
 await wait('document.querySelector("#view-wrist").dataset.slot==="primary"');
 await wait('document.querySelector("#view-wrist .frame-status").hidden');
 noFrames=true;
 await wait('document.querySelector("#view-wrist canvas").hidden');
 if(process.env.CAPTURE)await snap("fixture-no-camera");
 noFrames=false;
 await wait('document.querySelector("#view-wrist .frame-status").hidden');
 for(const invalidAge of [null,500]){
  frameAge=invalidAge;
  await wait('document.querySelector("#view-wrist canvas").hidden');
  frameAge=5;
  await wait('document.querySelector("#view-wrist .frame-status").hidden');
 }
 console.log('PASS same-origin JPEG, primary swap, no cached picture on error');
 await enabled();
 assert(!await disabled("#x-plus")&&await disabled("#yaw-plus"));
 assert(await evaluate('!document.querySelector("[data-action^=waist],[data-action^=knee]")'));
 assert(await disabled("#reset"));
 if(process.env.CAPTURE)await snap("fixture-enabled");
 await key("KeyR");
 await key("KeyO");
 assert.equal(calls.length,0);
 await click("#step-fine");
 await click("#x-plus");await key("KeyW",3);
 await delay(310);
 assert.equal(calls.length,1);assert.equal(calls[0].action,"x+");assert.equal(calls[0].step,"fine");
 await key("KeyS",3);await delay(320);
 assert.equal(calls.length,2);assert.equal(calls[1].action,"x-");
 snapshot.busy=true;await status("busy");
 await key("KeyW");await click("#x-plus");
 assert.equal(calls.length,2);
 await key("KeyP");await delay(400);
 assert.equal(calls[2].action,"disable");
 snapshot.busy=false;await enabled();
 console.log("PASS only available and measured axes, single step, repeat, busy, P disable");
 commandDelay=1000;
 await click("#x-plus");await delay(350);await key("KeyS");
 await key("Space");await delay(1100);
 assert.deepEqual(calls.slice(3).map(x=>x.action),["x+","stop"]);
 assert(await disabled("#x-plus"));
 commandDelay=0;await enabled();
 await evaluate('window.dispatchEvent(new Event("blur"))');
 await delay(300);const beats=leaseReads;
 await key("KeyW");await delay(350);assert.equal(leaseReads,beats);
 assert.equal(calls.at(-1).action,"disable");
 // A click that starts before focus returns must still switch the local step buttons.
 await click("#step-fine");
 assert.equal(await evaluate('document.getElementById("step-fine").getAttribute("aria-pressed")'),"true");
 assert.equal(await evaluate('document.getElementById("move-step").textContent'),"5 mm");
 await click("#step-normal");
 await evaluate('window.dispatchEvent(new Event("focus"))');
 await delay(350);assert(await disabled("#x-plus"));
 console.log("PASS stop wins delayed reply, focus loss disables only current session and suspends heartbeats");
 await evaluate('window.dispatchEvent(new Event("blur"))');
 await delay(250);
 await evaluate('window.dispatchEvent(new Event("focus"))');
 await enabled();
 assert.equal(freshReads,1);
 assert.match(await evaluate('document.getElementById("lease").textContent'),/剩余/);
 noFrames=true;
 await wait('document.getElementById("x-plus").disabled');
 await delay(350);assert.equal(calls.at(-1).action,"disable");
 noFrames=false;await status("readonly");
 await enabled();snapshot.expires_ms=0;await delay(450);
 assert.equal(calls.at(-1).action,"disable");await status("readonly");
 console.log("PASS fresh terminal grant after blur, disabled on image or lease loss");
 await enabled();
 snapshot.age_ms=1000;
 await status("stale");
 await delay(180);
 assert(await disabled("#x-plus"));
 assert.equal(await evaluate('document.getElementById("axis-0").textContent'),"—");
 assert.equal(calls.at(-1).action,"disable");
 snapshot.age_ms=12;snapshot.ready=false;snapshot.reason="反馈缺失";
 await status("unavailable");assert(await disabled("#x-plus"));
 snapshot.ready=true;snapshot.reason="离线替身 · 测试数据";await enabled();
 const beforeReject=calls.length;
 reject=true;await key("KeyW");await delay(500);
 assert.equal(calls.length,beforeReject+1);assert.equal(calls.at(-1).action,"x+");assert.equal(await disabled("#x-plus"),false);
 assert.match(await evaluate('document.getElementById("feedback").textContent'),/测试拒绝/);
 reject=false;
 await enabled();stateDelay=1050;await status("offline");
 assert(await disabled("#x-plus"));stateDelay=0;
 await delay(1000);assert(await disabled("#x-plus"));
 await enabled();lose=true;await status("offline");
 await delay(100);assert.equal(calls.at(-1).action,"disable");
 if(process.env.CAPTURE)await snap("fixture-offline");
 lose=false;await delay(600);assert(await disabled("#x-plus"));
 snapshot.mode="simulation";await status("offline");
 assert.equal(await evaluate('document.body.dataset.mode'),"live");
 snapshot={...initial(),no_auth:true,enabled:false,stopped:true,expires_ms:0,seq:snapshot.seq+1,last:null};
 calls.length=0;reject=false;lose=false;stateDelay=0;noFrames=false;commandDelay=0;
 await cdp("Page.reload");await delay(500);await status("readonly");
 assert.equal(await evaluate('document.getElementById("device").textContent'),"bench 免授权");
 assert.equal(await evaluate('document.getElementById("toggle-label").textContent'),"启用控制");
 assert.equal(await evaluate('document.getElementById("stop-state").textContent'),"仅停止本页动作");
 await click("#toggle-control");await status("enabled");
 assert.equal(calls.at(-1).action,"enable");
 await evaluate('window.dispatchEvent(new Event("blur"))');
 await wait('document.body.dataset.status==="paused"');
 await delay(250);assert.equal(calls.at(-1).action,"disable");
 await evaluate('window.dispatchEvent(new Event("focus"))');
 await status("enabled");assert.equal(calls.at(-1).action,"enable");
 const beforeBenchReject=calls.length;
 reject=true;await key("KeyW");await delay(500);await status("enabled");
 assert.equal(calls.length,beforeBenchReject+1);assert.equal(calls.at(-1).action,"x+");
 assert.equal(await disabled("#x-plus"),false);
 assert.match(await evaluate('document.getElementById("feedback").textContent'),/测试拒绝/);
 reject=false;
 snapshot={...initial(),no_auth:true,enabled:false,stopped:true,ready:false,other_page:true,reason:"其他页面正在使用",expires_ms:0,seq:snapshot.seq+1,last:null};
 await status("unavailable");
 assert.equal(await evaluate('document.getElementById("toggle-label").textContent'),"接管本页");
 assert.equal(await disabled("#toggle-control"),false);
 assert.match(await evaluate('document.getElementById("reason").textContent'),/接管控制/);
 await click("#toggle-control");
 await status("enabled");
 assert.equal(calls.at(-1).action,"enable");
 assert.equal(await evaluate('document.getElementById("toggle-label").textContent'),"停用本页");
 console.log("PASS bench foreground page takes over from another page");
 snapshot={...initial(),no_auth:true,enabled:false,stopped:true,ready:false,recoverable:true,stop_status:"unconfirmed",expires_ms:0,seq:snapshot.seq+1,last:{action:"disable",ok:false,message:"停止或交还未确认，请现场核对"}};
 await status("unavailable");
 assert.equal(await evaluate('document.getElementById("clear-fault").hidden'),false);
 assert.equal(await disabled("#clear-fault"),false);
 assert(await disabled("#toggle-control"));
 assert.match(await evaluate('document.getElementById("reason").textContent'),/清除异常/);
 assert(await evaluate('(()=>{const r=document.getElementById("clear-fault").getBoundingClientRect();return r.width>0&&r.height>0&&r.x>=0&&r.y>=0&&r.right<=innerWidth+1&&r.bottom<=innerHeight+1})()'));
 await click("#clear-fault");
 await status("enabled");
 assert.equal(calls.at(-1).action,"clear_fault");
 assert.equal(await evaluate('document.getElementById("clear-fault").hidden'),true);
 assert.equal(await evaluate('document.getElementById("stop-state").textContent'),"仅停止本页动作");
 console.log("PASS bench recoverable fault clears with one click and re-enables control");
 assert.deepEqual(events,[]);
 console.log("PASS bench no-auth, enable/re-enable first click, blur auto-resume, no stale stop state");
 assert.deepEqual(events,[]);
 console.log("PASS stale data, rejection, timeout, connection loss, no auto-enable or fallback, no page errors");
 }
} finally {
 clearTimeout(timeout);
 server.close();
 chrome.kill();
 await once(chrome,"exit");
 rmSync(home,{recursive:true,force:true,maxRetries:4});
}
