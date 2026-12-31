// 计数实际提交到全分辨率场景目标的帧，排除待机回调和后期全屏绘制。
import puppeteer from 'puppeteer-core';
import assert from 'node:assert/strict';
const browser=await puppeteer.launch({
  executablePath:process.env.CHROME_PATH||'C:/Program Files/Google/Chrome/Application/chrome.exe',
  headless:true,args:['--use-angle=d3d11','--enable-gpu','--hide-scrollbars'],
  defaultViewport:{width:1600,height:900}
});
try{
  const page=await browser.newPage(), errors=[];
  page.on('pageerror',e=>errors.push(String(e)));
  page.on('console',m=>{if(m.type()==='error')errors.push(m.text())});
  await page.goto(new URL('../abb-robot-workcell.html',import.meta.url).href);
  await page.waitForFunction(()=>window.__ready);
  await new Promise(r=>setTimeout(r,700));
  for(const running of [false,true]){
    await page.evaluate(run=>{
      const a=__app,r=a.renderer;
      if(run)a.onStart();
      window.trace=[];
      window.originView=a.camera.position.clone();
      if(!window.tracing){
        window.tracing=true;
        const render=r.render;
        r.render=function(scene,camera){
          if(scene===a.scene){
            const t=this.getRenderTarget();
            trace.push([performance.now(),t.width,t.height,t.samples,a.keyLight.shadow.mapSize.x]);
          }
          return render.call(this,scene,camera);
        };
      }
    },running);
    await page.mouse.move(800,250);
    await page.mouse.down();
    const start=performance.now();
    while(performance.now()-start<4100){
      const phase=(performance.now()-start)*.002;
      await page.mouse.move(800+Math.sin(phase)*190,250+Math.sin(2*phase)*25);
    }
    await page.mouse.up();
    const report=await page.evaluate(()=>{
      const tail=trace.filter(x=>x[0]-trace[0][0]>500);
      const gaps=tail.slice(1).map((f,i)=>f[0]-tail[i][0]).sort((a,b)=>a-b);
      return {frames:tail.length,fps:1000*gaps.length/(tail.at(-1)[0]-tail[0][0]),
        p95:gaps[Math.floor(.95*gaps.length)],moved:originView.distanceTo(__app.camera.position),
        targets:[...new Set(trace.map(f=>f.slice(1).join('x')))]};
    });
    console.log({running,...report});
    assert.ok(report.frames>5 && report.moved>.05);
    assert.deepEqual(report.targets,['1600x900x4x2048']);
    await new Promise(r=>setTimeout(r,600));
  }
  assert.deepEqual(errors,[]);
}finally{await browser.close()}
