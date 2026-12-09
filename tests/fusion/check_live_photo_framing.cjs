// Run with Node, playwright-core, and Chrome installed. Exercises the real WebGL viewer.
const {chromium} = require('playwright-core');
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');

const root = path.join(__dirname, '../../tools/fusion/live_photo_viewer');
const texture = Buffer.alloc(18+12, 190);
texture.fill(0, 0, 18);
texture[2] = 2;
texture.writeUInt16LE(2, 12);
texture.writeUInt16LE(2, 14);
texture[16] = 24;
texture[17] = 32;
const materials = ['11','12','13'];
const obj = [
  'v -1 0 0', 'v 1 0 0', 'v 0 0 2', 'vt 0 0', 'vt 1 0', 'vt .5 1',
  ...materials.flatMap(k => ['usemtl foto'+k, 'f 1/1 2/2 3/3']),
  '# atlas_view 11 0 -3 0 1', '# atlas_view 12 0 0 3 1', '# atlas_view 13 0 6 0 1'
].join('\n');

async function inspect(browser, hasCamera) {
  const page = await browser.newPage({viewport:{width:600,height:450}});
  let revision = 2;
  const requested = [], errors = [];
  page.on('pageerror', e=>errors.push(e.message));
  await page.addInitScript(() => {
    const gl = WebGLRenderingContext.prototype;
    const uniform = gl.uniform3fv, location = gl.getUniformLocation;
    const names = new WeakMap();
    gl.getUniformLocation = function(program,name) {
      const handle = location.call(this,program,name);
      if (handle) names.set(handle,name);
      return handle;
    };
    gl.uniform3fv = function(handle,vec) {
      if (names.get(handle)==='eye') window.testEye = Array.from(vec);
      return uniform.call(this,handle,vec);
    };
  });
  await page.route('http://atlas.test/**', route=>{
    const p = new URL(route.request().url()).pathname;
    if (p==='/') return route.fulfill({contentType:'text/html', body:fs.readFileSync(path.join(root,'index.html'))});
    if (p==='/viewer.js') return route.fulfill({contentType:'application/javascript', body:fs.readFileSync(path.join(root,'viewer.js'))});
    if (p==='/status.json') return route.fulfill({json:{session:'scan',sector:1,views:revision}});
    if (p.endsWith('sector.obj')) return route.fulfill({body: hasCamera ? obj : obj.replace(/^#.*$/gm,'')});
    if (p.endsWith('.tga')) {requested.push(p); return route.fulfill({body:texture});}
    return route.fulfill({status:404,body:''});
  });
  await page.goto('http://atlas.test');
  await page.waitForFunction(()=>document.querySelector('#status').textContent.includes('2 vistas') && window.testEye);
  assert.deepEqual(requested, ['/sector-1/11.tga','/sector-1/12.tga']);
  const initial = await page.evaluate(()=>window.testEye);
  if (hasCamera) {
    assert.ok(initial[1]>1 && Math.abs(initial[0])<1e-6 && Math.abs(initial[2]-1)<1e-6);
  }
  await page.locator('#view').focus();
  await page.keyboard.press('ArrowLeft');
  await page.waitForFunction(before=>Math.abs(before[0]-window.testEye[0])>1e-4,initial);
  const manual = await page.evaluate(()=>window.testEye);
  revision=3;
  await page.waitForFunction(()=>document.querySelector('#status').textContent.includes('3 vistas'));
  assert.deepEqual(await page.evaluate(()=>window.testEye), manual);
  assert.equal(requested.at(-1),'/sector-1/13.tga');
  await page.locator('#follow').click();
  if (hasCamera) await page.waitForFunction(()=>window.testEye[0]>1 && Math.abs(window.testEye[1])<1e-6);
  assert.deepEqual(errors,[]);
  await page.close();
}

(async()=>{
  const browser = await chromium.launch({channel:'chrome',headless:true,args:['--enable-unsafe-swiftshader']});
  try {
    await inspect(browser,true);
    await inspect(browser,false);
    console.log('Revisión publicada, lado de captura, órbita manual y OBJ sin pose verificados.');
  } finally {
    await browser.close();
  }
})().catch(error=>{console.error(error);process.exitCode=1;});
