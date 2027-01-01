// 垂直夹取时逐帧检查夹指、快换盘和已放件的保守包围盒。米。
import puppeteer from 'puppeteer-core';
import assert from 'node:assert/strict';
const browser=await puppeteer.launch({headless:true,executablePath:process.env.CHROME_PATH||'C:/Program Files/Google/Chrome/Application/chrome.exe',defaultViewport:{width:1440,height:900}});
try{
const p=await browser.newPage();
await p.setOfflineMode(true);
await p.goto(new URL('../abb-robot-workcell.html?program=video&test=1',import.meta.url).href);
await p.waitForFunction(()=>window.__ready);
const report=await p.evaluate(()=>{
 const a=__app,{RJ,M,CONFIG,scene}=a;
 const zones=[
 ['tray',.105,.515,.134,.48,.925],['table',.559,.744,-.147,.155,.955],
 ['disc',.607,.689,-.109,-.027,.977],['square',.611,.685,.03,.104,.977],
 ['triangle',.792,.869,-.103,-.023,1.028],['hexagon',.785,.878,.017,.114,1.032],['step1',.499,.601,-.55,-.196,.919],
 ['step2',.618,.72,-.55,-.196,1.002],['step3',.737,.84,-.55,-.196,1.085],
 ['stand',-.25,.079,.325,.469,.929],['pin',-.096,-.076,.348,.369,.965],
 ['tool',-.046,.02,.363,.434,.955],['slide',-.235,.046,.175,.297,.911],
 ['pad',-.216,-.16,.187,.285,.918],['tower',-.028,.024,.159,.313,1.01],
 ['valve',-.014,.041,.21,.245,1.089],['guide',-.599,-.281,.252,.402,.8933],
 ['belt',-.575,-.305,-.495,.495,.878],['base',-.14,.14,-.14,.14,1.03],
 ['camera',-.71,-.379,-.038,.086,1.594],['sensor',-.296,-.272,.292,.328,.933],
 ['detector',-.61,-.584,.292,.328,.933]];
 // 折板的高边在最外侧，按斜率拆成 36 个保守分段。
 for(let i=0;i<36;i++)zones.push(['wing',.744+i*.005,.749+i*.005,-.147,.155,.955+(i+1)*.005*Math.tan(.397)]);
 const tmp=RJ.j6.position.clone(), results={};
 const bounds=o=>{
   const b=new LIB.Box3().setFromObject(o,true);
   return [b.min.x,b.max.x,b.min.z,b.max.z,b.min.y]
 };
 RJ.j6.updateWorldMatrix(true,true)
 const limits=[RJ.fingerL,RJ.fingerR].map(o=>{
   const origin=o.getWorldPosition(tmp);
   const b=bounds(o);
   return [b[0]-origin.x,b[1]-origin.x,b[2]-origin.z,b[3]-origin.z,b[4]-origin.y];
 });
 function test(name,b){
   for(const [key,x,X,z,Z,y,index] of zones){
     // 当前已松开的工件仍在凹口内，按实际截面单独测量。
     if(key==='placed' && index===M.placed.length && M.released && (M.step===8||M.step===9))continue;
     const gap=Math.max(x-b[1],b[0]-X,z-b[3],b[2]-Z,b[4]-y);
     const label=name+'_'+key;
     if(!results[label]||gap<results[label][0])results[label]=[gap,M.runtime,M.step,M.placed.length];
   }
 }
const right=RJ.fingerR,inv=right.matrixWorld.clone().invert(),vertices=[];
 right.traverse(o=>{
   if(!o.isMesh)return;
   const attr=o.geometry.attributes.position,transform=inv.clone().multiply(o.matrixWorld);
   for(let i=0;i<attr.count;i++){
     const v=tmp.fromBufferAttribute(attr,i).applyMatrix4(transform);
     if(v.y>.150&&v.y<.194)vertices.push([v.x,Math.abs(v.z)]);
   }
 });
 const contacts={};
 let angles=[0,0,0,0,0,0],frames=0;
 function sample(){
   frames++;
   if(M.step===5&&M.part?.state==='held'){
     const shape=M.part.shape;
     if(!(shape in contacts)){
       let gap=Infinity;
       for(const [x,z] of vertices){
         const w=shape==='round'?Math.sqrt(Math.max(0,.028**2-z**2)):shape==='square'?.026:Math.min(.031*Math.cos(Math.PI/6),(.031-z)*Math.sqrt(3));
         gap=Math.min(gap,right.position.x+x-w);
       }
       if(!(gap>=0&&gap<.0002))throw Error('contact '+shape+' '+gap);
       contacts[shape]=gap;
     }
   }
   const q=M.angles;
   q.forEach((v,i)=>angles[i]=Math.max(angles[i],v-CONFIG.robot.jointLimits[i][1],CONFIG.robot.jointLimits[i][0]-v));
   if(Math.abs(q[1]+q[2]+q[4]-180)>.025||Math.abs(q[0]-q[5])>.01)throw Error('tilted');
   for(const [i,o] of [RJ.fingerL,RJ.fingerR].entries()){
     const {x,y,z}=o.getWorldPosition(tmp),b=limits[i];
     test('finger',[b[0]+x,b[1]+x,b[2]+z,b[3]+z,b[4]+y]);
   }
   const {x,y,z}=RJ.j6.getWorldPosition(tmp);
   test('body',[x-.066,x+.066,z-.052,z+.052,y-.12]);
   test('wrist',[x-.07,x+.07,z-.062,z+.062,y-.002]);
 }
 a.onStart();
 for(let i=0;i<3110;i++){a.advance(1/60);sample()}
 a.resetAll(true);a.setProgram(false);a.advance(1);a.onStart();
 let placed=0;
 for(let i=0;i<9000;i++){
    M.selType=a.TYPES[placed%3];a.advance(1/60);sample();
    if(M.placed.length>placed){
      const v=M.placed[placed].position;placed++;
      zones.push(['placed',v.x-.028,v.x+.028,v.z-.031,v.z+.031,v.y+.022,placed]);
    }
    if(placed===9&&M.step===0)break;
 }
 return {frames,placed,angles,contacts,min:Object.entries(results).sort((a,b)=>a[1][0]-b[1][0]).slice(0,12)};
});
console.log(JSON.stringify(report));
assert.equal(report.placed,9);assert.equal(Object.keys(report.contacts).length,3);
assert.ok(report.min[0][1][0]>0);
assert.ok(report.angles.every(v=>v===0));
}finally{await browser.close()}
