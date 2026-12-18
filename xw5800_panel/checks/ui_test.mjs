import {spawn} from "node:child_process";
import {once} from "node:events";
import {writeFileSync, mkdtempSync, rmSync} from "node:fs";
import {fileURLToPath} from "node:url";
import {join} from "node:path";
import {tmpdir} from "node:os";
import assert from "node:assert/strict";
const home=mkdtempSync(join(tmpdir(),"ui-check-"));
const root=fileURLToPath(new URL("../",import.meta.url));
const server=spawn(join(root,"serve"),["--port","0"],{stdio:["ignore","pipe","inherit"]});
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
const wait=expression=>evaluate(`new Promise((res,rej)=>{const end=performance.now()+3000;function check(){if(${expression})res(true);else if(performance.now()>end)rej(Error("timeout"));else requestAnimationFrame(check)}check()})`);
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
const timeout=setTimeout(()=>{server.kill();chrome.kill();process.exit(1)},100000);
try {
 const url=(await once(server.stdout,"data"))[0].toString().match(/http:\/\/127\.0\.0\.1:\d+\//)[0];
 const info=await cdp("Target.getTargets");
 const id=info.targetInfos.find(x=>x.type==="page").targetId;
 sessionId=(await cdp("Target.attachToTarget",{targetId:id,flatten:true})).sessionId;
 await cdp("Page.enable");await cdp("Runtime.enable");await cdp("Page.bringToFront");
 await size(1280,720);
 await cdp("Page.navigate",{url});
 await delay(500);
 await wait('document.body.dataset.status==="enabled"');
 const state=()=>evaluate('fetch("/api/state").then(r=>r.json())');
 const records=()=>evaluate('fetch("/api/events").then(r=>r.json()).then(r=>r.events)');
 const ready=()=>wait('document.querySelector("#x-plus").getAttribute("aria-disabled")==="false"');
 const buttonNames=await evaluate(`[...document.querySelectorAll("button")].map(b=>[b.id,b.dataset.action,b.getAttribute("aria-label"),b.getAttribute("aria-keyshortcuts")])`);
 assert.equal(buttonNames.length,32);
 assert(buttonNames.every(([id,act,label])=>id&&act&&label));
 assert.equal(new Set(buttonNames.map(b=>b[0])).size,32);
 assert.equal(new Set(buttonNames.map(b=>b[1])).size,32);
 assert(await evaluate('new Set([...document.querySelectorAll("[id]")].map(b=>b.id)).size===document.querySelectorAll("[id]").length'));
 assert.equal((await records()).length,0);
 console.log('PASS initial simulation, no POST, 32 unique buttons with labels');
 for(const [w,h,dpr] of [[1280,720,1],[1366,768,1],[1440,900,1],[1920,1080,1],[1024,768,1],[390,844,1],[360,720,1],[768,768,1],[1280,720,2]]) {
  await size(w,h,dpr);
  const metrics=await evaluate(`(()=>{
    const entries=[...document.querySelectorAll('button')].map(b=>{
     const r=b.getBoundingClientRect();
     const center=document.elementFromPoint(r.left+r.width/2,r.top+r.height/2);
     return [b.id,r.left,r.top,r.width,r.height,r.right,r.bottom,center?.closest("button")?.id===b.id,b.scrollWidth-b.clientWidth,b.scrollHeight-b.clientHeight];
    });
    const dpr=window.devicePixelRatio;
    return {
     total:[document.body.scrollWidth,document.body.scrollHeight],
     min:[Math.min(...entries.map(r=>r[3])),Math.min(...entries.map(r=>r[4]))],
     bad:entries.filter(r=>r[1]<0||r[2]<0||r[5]>innerWidth+1||r[6]>innerHeight+1||!r[7]||r[8]>1||r[9]>1),
     canvases:[...document.querySelectorAll('canvas')].every(c=>c.width===Math.round(c.getBoundingClientRect().width*dpr)&&c.height===Math.round(c.getBoundingClientRect().height*dpr))
    };
  })()`);
  assert.deepEqual(metrics.bad,[],JSON.stringify(metrics));
  assert.deepEqual(metrics.total,[w,h]);
  assert.equal(metrics.canvases,true);
  console.log("PASS layout",w,h,"DPR",dpr,"min button w/h",metrics.min.map(Math.floor));
  if(process.env.CAPTURE&&dpr===1)await snap('panel-'+w);
 }
 await size(1280,720);
 for(const name of ["wrist","external","head"]){
   await click("#view-"+name);
   await wait(`document.querySelector("#view-${name}").dataset.slot==="primary"`);
   await delay(140);
   assert(await evaluate('document.getElementById("scene-error").hidden'));
   if(process.env.CAPTURE) await snap('camera-'+name);
 }
 assert.equal((await records()).length,0);
 console.log("PASS all camera swaps, zero commands");
 for(const [step,mm,deg,pct] of [["fine",5,1,2],["coarse",30,5,10],["normal",10,2,5],["fast",50,10,20]]){
   await click("#step-"+step);
   assert.equal(await evaluate('document.querySelector("#move-step").textContent'),mm+" mm");
   assert.equal(await evaluate('document.querySelector("#turn-step").textContent'),deg+"°");
   assert.equal(await evaluate('document.querySelector("#hand-step").textContent'),pct+"%");
 }
 await click("#thumb-minus");
 await wait('document.getElementById("feedback").textContent.includes("边界")');
 assert.equal((await state()).seq,0);
 const oldBounds=await evaluate('JSON.stringify([...document.querySelectorAll(".key")].map(b=>b.getBoundingClientRect()))');
 for(const mode of ["mouse","keyboard"]){
   for(const part of ["x","y","z","roll","pitch","yaw","grip","thumb","tip","base","middle"]){
    for(const sign of ["+","-"]){
      const [id,action,label,shortcut]=buttonNames.find(b=>b[1]===part+sign);
      const before=await state();
      await (mode==="mouse"?click("#"+id):key(shortcut.length===1?"Key"+shortcut:shortcut,3));
      await wait(`document.querySelector("#seq").textContent==="#${String(before.seq+1).padStart(4,"0")}"`);
      const after=await state();
      assert.equal(after.seq,before.seq+1);
      assert.equal(after.last.action,action);
      assert(after.last.ok);
    }
   }
   console.log("PASS all 22",mode,"commands, one increment each");
 }
 assert.equal(await evaluate('JSON.stringify([...document.querySelectorAll(".key")].map(b=>b.getBoundingClientRect()))'),oldBounds);
 assert.equal((await records()).length,45);
 await key("Digit3");
 await click("#grip-plus");await ready();
 assert.deepEqual((await state()).hand,[10,10,10,10]);
 await key("Digit1");await click("#x-plus");await ready();assert.equal((await state()).arm[0],5);
 await key("Digit2");await key("Enter",2);await ready();
 assert.equal((await state()).arm[0],15);
 console.log("PASS steps, Enter single delivery, rejected limit, stable layout");
 await key("Space",2);await wait('document.body.dataset.status==="stopped" && !document.getElementById("stop").disabled');
 let count=(await records()).length;
 await key("KeyQ");await click("#x-plus");
 assert.equal((await records()).length,count);
 if(process.env.CAPTURE) await snap('stopped');
 await click("#reset");await wait('document.getElementById("feedback").textContent.includes("复原")');
 assert.equal((await state()).stopped,true);
 await key("KeyP");await ready();
 await click("#toggle-control");await wait('document.body.dataset.status==="disabled"');
 await click("#toggle-control");await ready();
 await click("#stop");await wait('document.body.dataset.status==="stopped" && !document.getElementById("stop").disabled');
 await click("#toggle-control");await ready();
 await key("Escape");await wait('document.body.dataset.status==="stopped" && !document.getElementById("stop").disabled');
 await key("KeyP");await ready();
 await key("KeyR");await ready();
 assert((await state()).hand.every(x=>x===0));
 console.log("PASS Esc, Space, stop click, locked reset and deliberate re-enable");
 const p=await point("#x-plus");
 count=(await records()).length;
 await cdp("Input.dispatchMouseEvent",{type:"mousePressed",button:"left",buttons:1,clickCount:1,...p});
 await cdp("Input.dispatchMouseEvent",{type:"mouseMoved",buttons:1,x:p.x+80,y:p.y});
 await cdp("Input.dispatchMouseEvent",{type:"mouseReleased",button:"left",buttons:0,clickCount:1,...p});
 await evaluate('document.querySelector("#x-plus").click()');
 assert.equal((await records()).length,count);
 console.log('PASS drag and synthetic click suppression');
 await evaluate('Object.defineProperty(document,"hidden",{configurable:true,value:true})');
 await key("KeyQ");await click("#x-plus");
 await evaluate('delete document.hidden');
 assert.equal((await records()).length,count);
 console.log("PASS hidden document suppression");
 await evaluate(`window.realFetch = window.fetch; window.fetch = async (url,opts) => {
   const res = await realFetch(url,opts);
   if(opts?.body && JSON.parse(opts.body).action === 'x+') await new Promise(r=>setTimeout(r,650));
   return res;
 }`);
 await click("#x-plus");await key("KeyW");await click("#y-plus");
 await key("Escape");
 await wait('document.body.dataset.status==="stopped" && !document.getElementById("stop").disabled');
 await delay(730);
 const ev=await records();
 assert.equal(ev.length,count+2);
 assert.equal(ev.at(-1).action,"stop");
 assert.equal((await state()).stopped,true);
 assert.equal(await evaluate("document.body.dataset.status"),"stopped");
 console.log('PASS busy refusal and priority stop, stale completion ignored');
 await key("KeyP");await ready();
 await evaluate('window.fetch = async ()=>{throw Error("test offline")}');
 await key("KeyQ");await wait('document.body.dataset.status==="offline"');
 assert(await evaluate('document.querySelector("#x-plus").disabled'));
 await evaluate('window.fetch=window.realFetch; window.dispatchEvent(new Event("focus"))');
 await wait('document.body.dataset.status==="stopped" && !document.getElementById("stop").disabled');
 assert(await evaluate('document.querySelector("#x-plus").disabled'));
 await key("KeyP");await ready();
 console.log("PASS disconnect fail closed, no automatic replay or resume");
 assert.deepEqual(events,[]);
 console.log('PASS browser regression complete, no page errors');
} finally {
 clearTimeout(timeout);
 server.kill();
 chrome.kill();
 await once(chrome,"exit");
 rmSync(home,{recursive:true,force:true,maxRetries:4});
}
