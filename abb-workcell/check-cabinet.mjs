import puppeteer from 'puppeteer-core';
import assert from 'node:assert/strict';
const browser = await puppeteer.launch({
  executablePath: process.env.CHROME_PATH || 'C:/Program Files/Google/Chrome/Application/chrome.exe',
  headless:true,defaultViewport:{width:1600,height:900}
});
try {
  const page=await browser.newPage(), errors=[];
  page.on('pageerror', e=>errors.push(String(e)));
  page.on('console',m=>{if(m.type()==='error')errors.push(m.text())});
  await page.goto(new URL('../abb-robot-workcell.html?program=video&test=1',import.meta.url).href);
  await page.waitForFunction(()=>window.__ready);
  const result=await page.evaluate(()=>{
    const a=window.__app,m=a.M, check=(ok,label)=>{if(!ok)throw Error(label)};
    const click=id=>document.getElementById(id).click();
    check(a.film.enabled,'film');
    click('btnStart');a.advance(1.25);click('btnEstop');
    a.advance(2);check(Math.abs(m.runtime-1.25)<.001,'estop');
    click('btnEstop');click('btnStart');a.advance(2);
    click('btnPause');const frozen=m.runtime;a.advance(.35);check(m.runtime===frozen,'pause');
    click('btnReset');click('chkSingle');click('btnStart');a.advance(3);
    check(!m.running && Math.abs(m.runtime-1.05)<.001,'one point');
    click('chkSingle');click('btnReset');click('btnStart');
    let ticks=0, minY=Infinity, maxJump=0;
    for(let i=0;i<3110;i++){
      const previous=m.angles;
      a.advance(1/60);
      const p=a.RJ.j6.localToWorld(a.RJ.tcp.clone());
      minY=Math.min(minY,p.y);
      m.angles.forEach((deg,j)=>{
        const [lo,hi]=a.CONFIG.robot.jointLimits[j];
        check(deg>=lo && deg<=hi,'joint '+j);
        maxJump=Math.max(maxJump,Math.abs(deg-previous[j]));
      });
      check(!m.gripper && !m.count && !m.push && !m.part && !m.beltOn,'empty tool');
      ticks++;
    }
    check(!m.running && m.runtime===51.803,'end');
    const slider=document.getElementById('videoTime');
    const center=a.scene.getObjectByName('padOrigin').getWorldPosition(a.camera.position.clone());
    for(const [time,x,z] of [[21,-.44,.321],[28,center.x,center.z],[35,-.44,.321],[42,center.x,center.z],[50,-.44,.321]]){
      slider.value=time;slider.dispatchEvent(new Event('input'));
      const tcp=a.RJ.j6.localToWorld(a.RJ.tcp.clone());
      check(Math.hypot(tcp.x-x,tcp.z-z)<.002,'seek '+time);
      if(x===center.x)check(tcp.y>center.y+.01,'slide height');
    }
    click('btnInspect');a.advance(1);
    check(a.DOORS.interior.visible && document.getElementById('cabinetAtlas').naturalWidth===1536,'cabinet');
    const sheet=document.getElementById('driveAtlas');
    check(sheet.complete && sheet.naturalWidth===1024 && sheet.naturalHeight===512,'left labels');
    const bay=a.DOORS.interior;
    bay.updateWorldMatrix(true,true);
    const pt=a.camera.position.clone();
    let front=-Infinity,decals=0;
    bay.traverse(o=>{
      if(!o.isMesh)return;
      const attr=o.geometry.attributes.position;
      if(o.material.map?.image===sheet)decals+=attr.count/6;
      for(let i=0;i<attr.count;i++){
        pt.fromBufferAttribute(attr,i).applyMatrix4(o.matrixWorld);
        if(pt.x<0)front=Math.max(front,pt.z);
      }
    });
    check(decals>=8 && front>.38 && front<.492,'left door clearance '+front);
    for(const key of ['main','upper','lower','left','exit']){
      document.querySelector('[data-bay="'+key+'"]').click();a.renderNow();
    }
    click('btnDoors');a.advance(1);check(!a.DOORS.interior.visible,'close');
    click('programSort');a.advance(1);check(!a.film.enabled,'sort');
    click('programVideo');check(a.film.enabled,'film again');
    return {ticks,minY,maxJump,front,decals};
  });
  console.log(result);
  assert.deepEqual(errors,[]);
  console.log('PASS');
} finally { await browser.close(); }
