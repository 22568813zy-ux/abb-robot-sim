import puppeteer from 'puppeteer-core'
import assert from 'node:assert/strict'
const b=await puppeteer.launch({headless:true,executablePath:process.env.CHROME_PATH||'C:/Program Files/Google/Chrome/Application/chrome.exe',defaultViewport:{width:1440,height:890}})
try{
 const p=await b.newPage(),errs=[]
 await p.setOfflineMode(true)
 p.on('pageerror',e=>{console.log(e.message);errs.push(e.message)})
 const url=new URL('../abb-robot-workcell.html',import.meta.url)
 await p.goto(url.href+'?test=1');await p.waitForFunction(()=>window.__ready)
 console.log(await p.evaluate(()=>{
   const a=__app,{W,M}=a,el=k=>document.getElementById(k),btn=k=>el(k).click(),set=v=>{el('pattern').value=v;el('pattern').dispatchEvent(new Event('change'))}
   function insist(v,msg){if(!v)throw Error([msg,W.action,W.tool,W.phase,W.theta,M.count,M.runtime].join('/'))}
   let maxErr=0,jump=0,samples=0,margin=999
   function tick(){const q=M.angles;a.advance(1/60);if(W.tilt&&W.atPin){samples++;maxErr=Math.max(maxErr,W.needle.getWorldPosition(new LIB.Vector3()).distanceTo(W.pinAim)*1000)}
    M.angles.forEach((x,i)=>{jump=Math.max(jump,Math.abs(x-q[i]));const [l,r]=a.CONFIG.robot.jointLimits[i];margin=Math.min(margin,x-l,r-x)})}
   function until(test){for(let i=0;i<5500&&!test();i++)tick();insist(test(),'timeout '+test)}
   insist(el('pattern').value==='tcp','initial');btn('repeatPivot');btn('btnStart');until(()=>W.theta>2.4)
   const state=()=>JSON.stringify([M.angles,W.theta,M.runtime]);btn('btnPause');let freeze=state();a.advance(1);insist(state()===freeze,'pause')
   btn('btnStart');tick();btn('btnEstop');freeze=state();a.advance(1);insist(state()===freeze,'estop');btn('btnEstop');btn('btnStart')
   until(()=>M.count===2&&W.theta>.45);btn('repeatPivot');until(()=>W.done)
   insist(M.count===3&&W.tool==='torch'&&W.tilt===0,'repeat')
   set('all');btn('btnStart');until(()=>W.done);insist(W.cursor===48,'weld')
   set('tcp');btn('btnStart');until(()=>W.theta>4);btn('getHand');until(()=>!M.running);insist(W.tool==='hand','interrupt')
   btn('btnReset');btn('chkSingle')
   let stops=[]
   for(let i=0;i<15&&!W.done;i++){btn('btnStart');until(()=>!M.running);stops.push([W.action,Math.round(W.theta*180/Math.PI)])}
   insist(W.done&&[90,180,270,360].every(v=>stops.some(x=>x[1]===v)),'single')
   btn('chkSingle');btn('programVideo');until(()=>!W.enabled);insist(a.film.enabled,'video');btn('btnStart');a.advance(51.9);insist(!M.running,'end')
   insist(maxErr<.001&&margin>0&&jump<3,'limits '+JSON.stringify({maxErr,margin,jump}))
   return {maxErr,jump,margin,samples,stops}
 }))
 await p.goto(url.href);await p.waitForFunction(()=>window.__ready)
 await p.click('#btnStart');await p.waitForFunction(()=>__app.W.theta>1,{timeout:30000});await p.click('#btnPause')
 await p.click('#lookAtTip');await new Promise(r=>setTimeout(r,380))

 await p.click('#btnStart');await p.waitForFunction(()=>__app.W.done,{timeout:22000})
 assert.deepEqual(errs,[]); console.log('LIVE PASS')
}finally{await b.close()}
