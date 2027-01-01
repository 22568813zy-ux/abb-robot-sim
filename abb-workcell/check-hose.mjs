// Run beside check-cabinet.mjs with puppeteer-core and Chrome.
import puppeteer from 'puppeteer-core';
import assert from 'node:assert/strict';
const browser=await puppeteer.launch({
  executablePath:process.env.CHROME_PATH||'C:/Program Files/Google/Chrome/Application/chrome.exe',
  headless:true,defaultViewport:{width:1600,height:900}
});
try{
  const page=await browser.newPage(), errors=[];
  page.on('pageerror',e=>errors.push(String(e)));
  page.on('console',m=>{if(m.type()==='error')errors.push(m.text())});
  await page.goto(new URL('../abb-robot-workcell.html?program=video&test=1',import.meta.url).href);
  await page.waitForFunction(()=>window.__ready);
  const result=await page.evaluate(()=>{
    const a=__app, {RJ,M}=a, hose=a.scene.getObjectByName('robotHose');
    const pos=hose.geometry.attributes.position;
    const p=hose.position.clone(),q=p.clone(),w=p.clone();
    const inv=[RJ.j1,RJ.j2,RJ.j3].map(j=>j.matrix.clone());
    const minima={}, poses={};
    let checks=0;
    function check(){
      [RJ.j1,RJ.j2,RJ.j3].forEach((j,i)=>{j.updateMatrix();inv[i].copy(j.matrix).invert()});
      for(let i=0;i<pos.count;i+=16){
        p.fromBufferAttribute(pos,i).add(q.fromBufferAttribute(pos,i+8)).multiplyScalar(.5);
        const radius=p.distanceTo(q);
        if(Math.abs(radius-.015)>.00001)throw Error('cross section '+i);
        const gap=(key,d)=>{
          const value=d-radius;
          if(!Number.isFinite(value))throw Error('invalid point');
          if(!(value>=minima[key])){minima[key]=value;poses[key]=[i/16,...M.angles.slice(0,3)]}
        };
        const box=(key,y,z,dx,dy,dz)=>gap(key,Math.hypot(Math.max(0,Math.abs(w.x)-dx),
          Math.max(0,Math.abs(w.y-y)-dy),Math.max(0,Math.abs(w.z-z)-dz)));
        w.copy(p);
        box('socket',.086,-.16,.084,.056,.045);
        w.applyMatrix4(inv[0]);
        box('base',.26,-.005,.12,.125,.105);
        box('cover',.21,-.118,.045,.025,.015);
        w.applyMatrix4(inv[1]);
        if(Math.abs(w.x)<.153)gap('shoulder',Math.hypot(w.y,w.z)-.095);
        box('upper',.225,0,.0675,.25,.075);
        w.applyMatrix4(inv[2]);
        if(Math.abs(w.x)<.135)gap('elbow',Math.hypot(w.y,w.z)-.082);
        box('forearm',.175,0,.0575,.21,.0625);
        gap('wrist',Math.hypot(w.x,w.y-.38,w.z)-.062);
        checks++;
      }
    }
    a.onStart();
    for(let i=0;i<3110;i++){check();a.advance(1/60)}
    a.renderNow();
    const film={checks,minima:{...minima}};
    a.setMode('manual');a.advance(2);
    const sliders=document.querySelectorAll('#jointRows input');
    if(M.mode!=='manual'||sliders[0].disabled)throw Error('manual off')
    let refused=0,accepted=0;
    function change(i,val){
      sliders[i].value=val;sliders[i].dispatchEvent(new Event('input'));
      if(M.angles[i]===val)accepted++;else refused++;
    }
    for(let j=-180;j<=180;j+=30)for(let k=-40;k<=140;k+=10)for(let l=-30;l<=140;l+=10){
      change(0,j);change(1,k);change(2,l);check();
    }
    return {film,checks,minima,poses,refused,accepted};
  });
  console.log(result);
  assert.ok(result.refused>0 && result.accepted>10000);
  assert.ok(Object.values(result.minima).every(x=>x>0));
  assert.deepEqual(errors,[]);
}finally{await browser.close()}
