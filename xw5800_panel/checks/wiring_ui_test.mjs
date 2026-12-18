// Runs with the same isolated Chrome transport as the fixture tests.
import {spawn} from "node:child_process";
import {once} from "node:events";
import {createInterface} from "node:readline";
import {join} from "node:path";
import assert from "node:assert/strict";

export async function integration({root,frames,cdp,evaluate,wait,click,key,delay,snap,events}) {
 const server=spawn("/usr/bin/python3",["-I","-B",join(root,"checks/wiring_ui_server.py")],{stdio:["pipe","pipe","inherit"]});
 const output=createInterface({input:server.stdout})[Symbol.asyncIterator]();
 async function send(line){
  server.stdin.write(line+"\n");
  const reply=await output.next();
  assert(!reply.done,"offline HTTP fixture exited");
  return JSON.parse(reply.value);
 }
 try {
  const port=await send(JSON.stringify(Object.fromEntries(Object.entries(frames).map(([k,v])=>[k,v.toString("base64")]))));
  assert(Number.isInteger(port)&&port>0);
  await cdp("Page.navigate",{url:"http://127.0.0.1:"+port+"/"});
  const status=name=>wait('document.body?.dataset.status==="'+name+'"');
  await status("readonly");
  const position=()=>evaluate('[...document.querySelectorAll(".controls button.key")].map(el=>{const r=el.getBoundingClientRect();return [r.x,r.y,r.width,r.height]})');
  const before=await position();
  const prefix=await evaluate('document.querySelector("#session-id").textContent');
  assert.match(prefix,/^会话 [a-f0-9]{8}$/);
  await key("KeyP");await key("KeyR");await click("#x-plus");
  assert.deepEqual(await send("history"),[]);
  await evaluate('window.dispatchEvent(new Event("blur"))');
  await wait('document.querySelector("#feedback").textContent.includes("锁定")');
  await send("grant");
  await evaluate('window.dispatchEvent(new Event("focus"))');
  await status("enabled");
  assert.equal(await evaluate('document.querySelector("#session-id").textContent'),prefix);
  assert.equal(await evaluate('document.querySelector("#value-waist").textContent'),"+4.8°");
  assert.deepEqual(await position(),before);
  if(process.env.CAPTURE)await snap("wiring-authorized");
  console.log("PASS isolated LiveHTTPServer, same page terminal grant, stable positions, blocked axes");
  const history=[];
  assert(await evaluate('!document.querySelector("[data-action^=waist],[data-action^=knee]")'));
  for(const [selector,command,step] of [["#x-plus","x+","normal"],["#grip-plus","grip+","fine"],["#thumb-minus","thumb-","coarse"],["#x-plus","x+","fine"]]){
   await click("#step-"+step);
   await click(selector);
   history.push([command,step]);
   await delay(350);
   await status("enabled");
   assert.deepEqual(await send("history"),history);
   assert.match(await evaluate('document.querySelector("#feedback").textContent'),/到位.*交还/);
  }
  await send("delay");
  await key("KeyS",3);
  await status("busy");
  await delay(320);
  await click("#x-plus");
  await click("#stop");
  await wait('document.getElementById("feedback").textContent.includes("待确认")');
  assert.equal(await evaluate('document.querySelector("#stop-state").textContent'),"停稳未确认");
  await delay(400);
  assert(await evaluate('document.querySelector("#x-plus").disabled'));
  await wait('document.querySelector("#stop-state").textContent==="已确认停稳交还"');
  assert.deepEqual(await send("history"),[...history,["x-","fine"]]);
  assert.doesNotMatch(await evaluate('document.querySelector("#feedback").textContent'),/到位|已停稳/);
  assert.deepEqual(events,[]);
  console.log("PASS real HTTP cookies, JSON, synthetic JPEG, four mouse steps and hotkey, stop pending, no replay");
 } finally {
  server.stdin.end();
  if(server.exitCode===null)await once(server,"exit");
  assert.equal(server.exitCode,0);
 }
}
