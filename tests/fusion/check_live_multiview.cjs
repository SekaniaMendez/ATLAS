// Run with playwright-core and local Chrome. Compare the same SLAM-space selection in both modes.
const {chromium} = require('playwright-core');
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const files=path.join(__dirname,'../../tools/fusion/live_photo_viewer');
const TGA=Buffer.alloc(30,92);TGA.fill(0,0,18);TGA[2]=2;TGA[12]=2;TGA[14]=2;TGA[16]=24;TGA[17]=32;
const obj='v 0 0 0\nv 2 0 0\nv 0 0 2\nvt 0 0\nvt 1 0\nvt 0 1\n# atlas_view 4 1 1 -1 1\nusemtl foto4\nf 1/1 2/2 3/3\n';
const guide='Desde la última vista, desplázate 25° a la derecha mirando la toma.';
const meta={id:'mv-1',sector:1,last_view:'4',view:'4',version:'1-4',segment:1,track_id:'obj-000001',views:3,
            status:'mesh_supported',unique_points:4,guidance:{message:guide,relative_yaw_deg:25}};
const surface={...meta, vertices_m:[[.94,-.02,1],[1.06,-.02,1],[1.06,-.02,1.08],[.94,-.02,1.08]],
               triangles:[[0,1,2],[0,2,3]],last_camera_position_m:[1,-1,1.04],
               single_view_mesh:{vertices_m:[[.94,-.02,1],[1.06,-.02,1]],triangles:[]}};
const g={status:'rgb_only'};
const latest={sector:1,view:'4',width:2,height:2,observations:[{track_id:meta.track_id,class_name:'electrical outlet',
              polygon:[[0,0],[0,1],[1,1]],confidence:.8,geometry:g,multiview:meta}]};
async function run() {
  const browser=await chromium.launch({channel:'chrome',headless:true,args:['--enable-unsafe-swiftshader']});
  try {
    const page=await browser.newPage({viewport:{width:390,height:844}});
    const errors=[];let fetchCount=0;
    page.on('pageerror',e=>errors.push(e.message));
    await page.addInitScript(()=>{
      const gl=WebGLRenderingContext.prototype;
      const draw=gl.drawElements, shader=gl.getUniformLocation, vector=gl.uniform3fv;
      const uniforms=new WeakMap();
      gl.getUniformLocation=function(program,name){const u=shader.call(this,program,name);if(u)uniforms.set(u,name);return u;};
      gl.uniform3fv=function(u,v){if(uniforms.get(u)==='eye') window.meshEye=Array.from(v);return vector.call(this,u,v);};
      gl.drawElements=function(mode,n,...args){if(mode===this.TRIANGLES) window.meshTriangleCount=n/3;return draw.call(this,mode,n,...args);};
    });
    await page.route('http://atlas.test/**',route=>{
      const p=new URL(route.request().url()).pathname;
      if(p==='/') return route.fulfill({contentType:'text/html',body:fs.readFileSync(path.join(files,'index.html'))});
      if(p==='/viewer.js') return route.fulfill({contentType:'text/javascript',body:fs.readFileSync(path.join(files,'viewer.js'))});
      if(p==='/status.json') return route.fulfill({json:{session:'test',sector:1,views:1,segment:1,surfaces:[meta]}});
      if(p==='/objetos.json')return route.fulfill({json:{state:'ready',session:'test',latest,tracks:[
        {id:meta.track_id,class_name:'electrical outlet',geometry:g,multiview:meta}],total_tracks:1}});
      if(p==='/superficies/mv-1.json'){fetchCount++;return route.fulfill({json:surface});}
      if(p.endsWith('sector.obj'))return route.fulfill({body:obj});
      if(p.endsWith('.tga'))return route.fulfill({body:TGA});
      return route.fulfill({status:404,body:''});
    });
    await page.goto('http://atlas.test/?vista=toma');
    await page.waitForFunction(()=>window.meshTriangleCount===2 && !document.querySelector('#surface-panel').hidden);
    const eye=await page.evaluate(()=>window.meshEye);
    assert.ok(Math.abs(eye[0]-1)<1e-5 && eye[1]<-.02 && eye[1]>-.8 && Math.abs(eye[2]-1.04)<.001,JSON.stringify(eye));
    await page.locator('#surface-single').click();
    await page.waitForFunction(()=>window.meshTriangleCount===0);
    assert.deepEqual(await page.evaluate(()=>window.meshEye),eye);
    assert.match(await page.locator('#surface-counts').innerText(),/2 retornos en contorno · 0 triángulos/);
    await page.locator('#surface-context').click();
    await page.locator('#surface-fused').click();
    await page.waitForFunction(()=>window.meshTriangleCount===2);
    assert.deepEqual(await page.evaluate(()=>window.meshEye),eye);
    await page.locator('#show-objects').click();
    await page.locator('#object-accumulation').waitFor();
    assert.equal(await page.locator('#surface-panel').isVisible(),false);
    assert.equal(await page.locator('#object-surface-guide').innerText(),guide);
    await page.locator('#inspect-surface').click();
    await page.locator('#surface-focus').waitFor();
    assert.deepEqual(await page.evaluate(()=>window.meshEye),eye);
    assert.ok(fetchCount<=2,`Repeated transfer for the same revision: ${fetchCount}`);
    assert.deepEqual(errors,[]);
    console.log('Foco SLAM, triángulos compuestos, vista individual, orientación, contexto y selección móvil verificados.');
  } finally {await browser.close();}
}
run().catch(e=>{console.error(e);process.exitCode=1;});
