// 视觉工位与三路推料的相对位置，实拍空爪轨迹的顶点采样检查。
import puppeteer from 'puppeteer-core';
import assert from 'node:assert/strict';

const browser = await puppeteer.launch({
  executablePath:process.env.CHROME_PATH || 'C:/Program Files/Google/Chrome/Application/chrome.exe',
  headless:true, defaultViewport:{width:1600,height:900}
});
try {
  const p = await browser.newPage(), errors=[];
  p.on('pageerror',e=>errors.push(String(e)));
  p.on('console',m=>{if(m.type()==='error')errors.push(m.text())});
  await p.goto(new URL('../abb-robot-workcell.html?program=video&test=1',import.meta.url).href);
  await p.waitForFunction(()=>window.__ready);
  const report=await p.evaluate(()=>{
    const a=window.__app, {FEEDER:f,CONFIG,M,TYPES}=a;
    const {armY,ringY,postX,z}=CONFIG.vision, x=CONFIG.conveyor.x;
    const check=(valid,msg)=>{if(!valid)throw Error(msg)};
    check(Math.max(...Object.values(f.zs))+.063<z-.054,'post overlaps feeder');
    check(postX<f.x && z<CONFIG.conveyor.pickZ,'station order');
    const robot=a.RJ.j1.parent, point=robot.position.clone(), nodes=[];
    robot.traverse(o=>{if(o.isMesh)nodes.push(o)});
    let nearest=Infinity, time=0, last='';
    function sample(){
      const key=M.angles.join(',');
      if(key===last)return;
      last=key;
      robot.updateMatrixWorld(true);
      for(const o of nodes){
        const pos=o.geometry.attributes.position;
        for(let j=0;j<pos.count;j++){
          point.fromBufferAttribute(pos,j).applyMatrix4(o.matrixWorld);
          if(point.x>x+.15 || point.x<postX-.15 || Math.abs(point.z-z)>.15)continue;
          const dz=Math.abs(point.z-z);
          const box=(cx,cy,w,h,d)=>Math.max(Math.abs(point.x-cx)-w,Math.abs(point.y-cy)-h,dz-d);
          const gap=Math.min(
            box(postX,1.14,.03,.39,.042),
            box((x+postX)/2,armY+.006,(x-postX)/2+.024,.009,.042),
            box((x+postX)/2,armY+.095,(x-postX)/2+.026,.070,.037),
            box(x,armY-.004,.025,.098,.023),
            box(x-.050,armY-.025,.040,.080,.032),
            Math.max(Math.hypot(point.x-x,dz)-.061,Math.abs(point.y-ringY)-.012)
          );
          if(gap<nearest){nearest=gap;time=M.runtime}
        }
      }
    }
    a.onStart();
    for(let i=0;i<3110;i++){sample();a.advance(1/60)}
    check(nearest>0,'interference at '+time);
    a.resetAll(true);
    document.getElementById('programSort').click();
    a.advance(2);
    check(!a.film.enabled,'sort mode');
    for(const type of TYPES){
      a.resetAll(true);a.advance(2);
      check(a.beginPush(type,'manual'),'push '+type);
      const rod=f.stations[type].rod;
      for(let i=0;i<55;i++){
        a.advance(1/120);
        const p=M.push.mesh.position;
        rod.getWorldPosition(point);
        check(Math.abs(point.z-p.z)<1e-6,'off axis '+type);
        check(Math.abs(point.x+f.rodLen/2+f.halfWidth[type]-p.x)<1e-6,'tip '+type);
      }
      check(Math.abs(M.push.mesh.position.x-x)<1e-6,'belt center '+type);
      a.advance(1);
    }
    a.renderNow();
    return {nearest,time,lanes:TYPES};
  });
  console.log(report);
  assert.deepEqual(errors,[]);
}finally{await browser.close()}
