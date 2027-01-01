import puppeteer from 'puppeteer-core'
import assert from 'node:assert/strict'
const b=await puppeteer.launch({headless:true,executablePath:'C:/Program Files/Google/Chrome/Application/chrome.exe',defaultViewport:{width:1536,height:930}})
try{
const p=await b.newPage();await p.setOfflineMode(true);let errors=[]
p.on('pageerror',e=>{console.log(e.message,e.stack?.slice(0,280));errors.push(e.message)})
p.on('console',m=>{if(m.type()==='error'){console.log(m.text().slice(0,500));errors.push(m.text().slice(0,100))}})
const url=new URL('../abb-robot-workcell.html',import.meta.url)
await p.goto(url.href+'?program=weld&test=1');await p.waitForFunction(()=>window.__ready)
console.log(await p.evaluate(()=>{
 const a=__app,{W,M,film,RJ}=a,button=id=>document.getElementById(id).click()
 const assert=(v,label)=>{if(!v)throw Error([label,W.tool,W.phase,W.action,M.runtime,W.cursor,M.step].join('/'))}
 const step=(t=1/60)=>a.advance(t)
 const until=(test,n=5000)=>{for(let i=0;i<n&&!test();i++)step();assert(test(),'timeout '+test)}
 const set=(id,v)=>{const x=document.getElementById(id);x.value=v;x.dispatchEvent(new Event('change'))}
 button('getTorch');until(()=>W.tool==='empty');button('btnEstop')
 const state=JSON.stringify(M.angles)
 step(2);assert(W.tool==='empty'&&JSON.stringify(M.angles)===state,'estop')
 button('btnEstop');button('btnStart');until(()=>!M.running)
 assert(W.tool==='torch'&&W.cursor===0&&W.quick.parent===RJ.j6&&W.hand.parent!==RJ.j6,'torch')
 button('getHand');until(()=>W.tool==='empty');button('getTorch');until(()=>!M.running)
 assert(W.tool==='torch','reverse request');button('btnStart')
 until(()=>W.flash.visible);button('btnPause');const runtime=M.runtime;step(1)
 assert(!W.flash.visible&&runtime===M.runtime,'pause')
 button('btnStart');step();assert(W.flash.visible,'flash resume')
 button('getHand');until(()=>!M.running);assert(W.tool==='hand'&&W.cursor===1,'finish previous')
 button('btnStart');until(()=>W.cursor===2);button('btnReset');assert(W.tool==='hand'&&W.marks.length===0,'reset')
 button('chkSingle');button('btnStart');until(()=>!M.running);assert(W.tool==='empty','single detach')
 button('btnStart');until(()=>!M.running);assert(W.tool==='torch','single attach')
 button('btnStart');until(()=>!M.running);assert(W.cursor===1,'single spot')
 button('chkSingle');button('btnReset')
 const logs=[]
 const movingTip=new LIB.Vector3()
 let minSlope=1,minTable=1,minPost=1,slotGap=1,check=0
 for(const [pattern,density] of [['0',36],['1',24],['2',12],['3',24],['all',12]]){
   set('pattern',pattern);set('density',density)
   button('btnStart');let maxErr=0,minJoint=999,over=0,steps=0,closed=0,last=''
   while(!W.done&&steps++<5000){
     const old=M.angles;step()
     if(W.tool==='torch'){
       const v=W.needle.getWorldPosition(movingTip)
       minTable=Math.min(minTable,v.y-.76)
       if(v.x>.744&&v.x<.919&&Math.abs(v.z-.004)<.151)minSlope=Math.min(minSlope,(v.y-.954)*Math.cos(.397)-(v.x-.744)*Math.sin(.397))
       if(v.x>.559&&v.x<.744&&Math.abs(v.z-.004)<.151)minSlope=Math.min(minSlope,v.y-.954)
       if(v.x>.105&&v.x<.515&&v.z>.134&&v.z<.48)minPost=Math.min(minPost,v.y-.925)
       check++
     }
     if(W.tool==='hand'&&W.pose[2]<.468&&W.pose[2]>.391&&W.pose[1]<1.004){
        slotGap=Math.min(slotGap,.023-.0175-Math.abs(W.pose[0]+.153))
     }
     if(W.action!==last&&W.action==='闭合轮廓')closed++;last=W.action;
     M.angles.forEach((q,i)=>{const [l,h]=a.CONFIG.robot.jointLimits[i];minJoint=Math.min(minJoint,q-l,h-q);over=Math.max(over,Math.abs(q-old[i]))})
     if(W.flash.visible)maxErr=Math.max(maxErr,W.needle.getWorldPosition(new LIB.Vector3()).distanceTo(W.activePoint.tip))
   }
   const count=density*(pattern==='all'?4:1);
   assert(W.done&&!M.running&&W.tool==='torch'&&W.marks.length===count&&W.cursor===count,'finish')
   assert(maxErr<.00001&&minJoint>=0&&over<3&&closed===count/density,'path '+JSON.stringify({over,minJoint,maxErr,closed}))
   logs.push([pattern,density,closed,maxErr,over,M.runtime])
   const prev=JSON.stringify(M.angles);step(1);assert(prev===JSON.stringify(M.angles),'hold')
 }
 button('programVideo');until(()=>!W.enabled);assert(W.tool==='hand'&&film.enabled,'film')
 a.onStart();step(21);assert(Math.abs(M.runtime-21)<.001,'film play')
 button('getTorch');until(()=>!M.running);assert(W.tool==='torch','film to gun')
 button('programSort');until(()=>!W.enabled);step(1);assert(!film.enabled,'sort')
 a.onStart();until(()=>M.part?.state==='held');button('getTorch')
 until(()=>!M.running);assert(W.tool==='torch'&&M.placed.length===1,'finish sorting then tool')
 assert(minTable>.02&&minSlope>.0218&&minPost>.05&&slotGap>.004,"distance "+JSON.stringify({minTable,minSlope,minPost,slotGap}));return {logs,minTable,minSlope,minPost,slotGap,check}
}))
await p.goto(url.href+'?program=weld');await p.waitForFunction(()=>window.__ready)
await p.click('#btnStart');await new Promise(r=>setTimeout(r,950));await p.click('#btnPause')
assert.ok(await p.evaluate(()=>__app.M.runtime>0&&!__app.M.running))
await p.click('#btnStart');await p.waitForFunction(()=>__app.W.flash.visible,{timeout:30000})
await p.click('#btnEstop');await new Promise(r=>setTimeout(r,500));assert.ok(await p.evaluate(()=>__app.M.estop&&!__app.M.running))
console.log('REAL PASS',errors)
assert.deepEqual(errors,[])
}finally{await b.close()}

