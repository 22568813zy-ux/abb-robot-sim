// Run from abb-workcell with CHROME_PATH set if Chrome is installed elsewhere.
import puppeteer from 'puppeteer-core';
import assert from 'node:assert/strict';
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH || 'C:/Program Files/Google/Chrome/Application/chrome.exe',
  headless: true, defaultViewport: {width:1600,height:900},
});
try {
  const page = await browser.newPage();
  const errors = [];
  page.on('pageerror', error => errors.push(String(error)));
  page.on('console', m => { if (m.type()==='error') errors.push(m.text()); });
  await page.goto(new URL('../abb-robot-workcell.html?test=1&quality=high&program=sort',import.meta.url).href);
  await page.waitForFunction(()=>window.__ready);
  await page.evaluate(()=> {
    document.querySelectorAll('.panel,.hint,#toast').forEach(e=>e.style.visibility='hidden');
    __app.renderNow();
  });
  for (const action of ['start','stop','reset','green','estop']) {
    const pt = await page.evaluate(action=>{
      const {HMI,camera}=__app;
      const b=HMI.btn[action];
      const object=b ? HMI.screen : action==='green' ? HMI.btnGreen : HMI.estopCap;
      const p=object.position.clone().set(0,0,0);
      if(b) {
        const {width,height}=object.material.map.image;
        p.set(((b.x+b.w/2)/width-.5)*object.geometry.parameters.width,
              (.5-(b.y+b.h/2)/height)*object.geometry.parameters.height,0);
      } else p.z=.02;
      object.localToWorld(p).project(camera);
      return [(p.x+1)*innerWidth/2,(1-p.y)*innerHeight/2];
    },action);
    await page.mouse.click(...pt);
    const state=await page.evaluate(()=>{const {M}=__app;return [M.running,M.estop,M.started]});
    console.log(action,pt,state);
    assert.equal(state[0], action==='start'||action==='green');
    assert.equal(state[1], action==='estop');
    if (action==='reset') assert.equal(state[2],false);
  }
  console.log(await page.evaluate(()=>{
    const a=__app, {M,RJ,TYPES,DOORS}=a;
    function check(ok,msg){if(!ok)throw Error(msg)}
    a.resetAll(true);
    a.toggleDoors();a.advance(1);
    check(DOORS.interior.visible && DOORS.L.k===1 && DOORS.R.k===1,'open');
    a.toggleDoors();a.advance(1);check(!DOORS.interior.visible,'close');
    M.single=true;a.onStart();a.advance(7);
    check(!M.running && M.step===2,'single');
    M.single=false;a.resetAll(true);a.setMode('manual');
    const inputs=[...document.querySelectorAll('#jointRows input')];
    check(inputs.length===6,'sliders');
    inputs.forEach((el,i)=>{
      const old=M.angles[i];el.value=old+1;
      el.dispatchEvent(new Event('input'));check(M.angles[i]===old+1,'J'+(i+1));
    });
    a.resetAll(true);a.advance(2);
    for(const type of TYPES) {
      a.resetAll(true);a.setMode('manual');a.onAddBlock(type);a.advance(.45);
      a.onPush();a.advance(.3);check(M.push?.type===type,'push '+type);
      const x=M.push.mesh.position.x;
      a.toggleEstop();a.advance(.4);check(x===M.push.mesh.position.x,'estop');
    }
    a.resetAll(true);a.onStart();
    const report=[];
    for(let n=0;n<9;n++) {
      const type=TYPES[n%3];M.selType=type;
      let min=Infinity,grasp=false;
      for(let t=0;t<1200;t++) {
        a.advance(1/60);
        if(M.step===5 && M.part?.state==='held') {
          check(M.part.shape===type,'wrong shape');
          check(Math.abs(M.part.mesh.quaternion.w)>.99999,'flipped workpiece');
          grasp=true;
        }
        if(M.step===7||M.step===8) {
          const p=RJ.fingerL.position.clone().set(0,.1776,0);
          RJ.fingerL.localToWorld(p);
          min=Math.min(min,p.y-.925);
        }
        if(M.placed.length===n+1)break;
      }
      check(grasp && M.placed.length===n+1 && min>0,'tray '+n+' min '+min);
      const b=M.placed[n].position,pk=a.POCKETS[n];
      check(Math.hypot(b.x-pk.x,b.y-pk.y,b.z-pk.z)<.0001,'pocket');
      report.push([type,n+1,+(min*1000).toFixed(2)]);
    }
    a.resetAll(true);a.advance(2);
    for (let i=0;i<36;i++) {
      const theta=i*Math.PI/18;
      a.camera.position.set(3*Math.sin(theta),1.65,3*Math.cos(theta));
      a.advance(0);
      check(a.camera.position.z>=-2.481 && a.camera.position.y<3.1,'room');
    }
    return report;
  }));
  await page.setViewport({width:1080,height:720,deviceScaleFactor:1.25});
  await page.evaluate(()=>__app.renderNow());
  await page.screenshot();
  assert.deepEqual(errors,[]);
  console.log('PASS');
} finally {
  await browser.close();
}
