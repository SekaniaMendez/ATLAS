'use strict';

// ATLAS writes each camera observation once and appends it to the active OBJ.
// A material ID is also the immutable texture filename for that observation.
function readSector(text) {
  const positions = [], uvs = [], groups = new Map();
  let group;
  for (const line of text.split(/\r?\n/)) {
    const [kind, ...v] = line.trim().split(/\s+/);
    if (kind === 'v') positions.push(v.map(Number));
    if (kind === 'vt') uvs.push(v.map(Number));
    if (kind === 'usemtl') {
      if (!/^foto\d+$/.test(v[0])) throw Error('Material desconocido');
      group = [];
      groups.set(v[0].slice(4), group);
    }
    if (kind !== 'f') continue;
    if (!group || v.length !== 3) throw Error('Triángulo incompleto');
    for (const ref of v) {
      const [p, t] = ref.split('/').map(Number);
      const xyz = positions[p-1], uv = uvs[t-1];
      if (!xyz || xyz.length !== 3 || !uv || uv.length !== 2 ||
          !xyz.every(Number.isFinite) || !uv.every(Number.isFinite)) throw Error('Coordenadas inválidas');
      group.push(...xyz, uv[0], 1-uv[1]); // The TGA rows run from top to bottom.
    }
  }
  if (!groups.size || Array.from(groups.values()).some(v => !v.length)) throw Error('Sector incompleto');
  return groups;
}

function readTexture(buffer) {
  const v = new DataView(buffer), width = v.getUint16(12,true), height = v.getUint16(14,true);
  const start = 18 + v.getUint8(0);
  if (v.getUint8(1) || v.getUint8(2)!==2 || v.getUint8(16)!==24 ||
      (v.getUint8(17)&0x30)!==0x20 || !width || !height || width*height*3 !== buffer.byteLength-start) {
    throw Error('Textura TGA inválida');
  }
  const rgb = new Uint8Array(buffer,start);
  for (let i=0;i<rgb.length;i+=3) {const b=rgb[i]; rgb[i]=rgb[i+2]; rgb[i+2]=b;}
  return {width, height, rgb};
}

function program(gl) {
  const p = gl.createProgram();
  for (const [type,source] of [
    [gl.VERTEX_SHADER,`attribute vec3 pos; attribute vec2 uv; varying highp vec2 st;
    uniform vec3 eye, right, up, forward; uniform vec4 lens;
    void main() {vec3 d=pos-eye;float z=dot(forward,d);
    gl_Position=vec4(dot(right,d)*lens.x,dot(up,d)*lens.y,z*lens.z+lens.w,z);st=uv;}`],
    [gl.FRAGMENT_SHADER,`precision highp float; varying highp vec2 st; uniform sampler2D photo;
    void main(){ gl_FragColor=texture2D(photo,st); }`]
  ]) {
    const shader=gl.createShader(type);
    gl.shaderSource(shader,source); gl.compileShader(shader);
    if (!gl.getShaderParameter(shader,gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(shader));
    gl.attachShader(p,shader); gl.deleteShader(shader);
  }
  gl.linkProgram(p);
  if (!gl.getProgramParameter(p,gl.LINK_STATUS)) throw Error(gl.getProgramInfoLog(p));
  return p;
}

function start(canvas, gl) {
  const status = document.querySelector('#status'), followButton = document.querySelector('#follow');
  const sectors = new Map(), pointers = new Map();
  const p = program(gl), uniforms = {};
  for (const name of ['eye','right','forward','up','lens']) uniforms[name] = gl.getUniformLocation(p,name);
  const pos = gl.getAttribLocation(p,'pos'), uv = gl.getAttribLocation(p,'uv');
  gl.useProgram(p); gl.enableVertexAttribArray(pos); gl.enableVertexAttribArray(uv);
  gl.enable(gl.DEPTH_TEST); gl.pixelStorei(gl.UNPACK_ALIGNMENT,1);
  let target = [0,0,0], distance = 4, yaw = -1.1, pitch = .35;
  let following = true, session, pendingFrame = false, currentSector = 0;
  const field = 1/Math.tan(Math.PI/7);

  function draw() {
    pendingFrame = false;
    const scale = Math.min(window.devicePixelRatio || 1,2);
    const width = Math.max(1,Math.round(canvas.clientWidth*scale)), height=Math.max(1,Math.round(canvas.clientHeight*scale));
    if (canvas.width!==width || canvas.height!==height) {canvas.width=width; canvas.height=height;}
    gl.viewport(0,0,width,height); gl.clearColor(.078,.125,.12,1);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    const cs=Math.cos(yaw), sn=Math.sin(yaw), a=Math.cos(pitch), b=Math.sin(pitch);
    const outward=[cs*a,sn*a,b], near=Math.min(.04,distance*.05), far=Math.max(100,distance*4);
    gl.uniform3fv(uniforms.eye,target.map((x,i)=>x+outward[i]*distance));
    gl.uniform3f(uniforms.right,-sn,cs,0); gl.uniform3f(uniforms.up,-cs*b,-sn*b,a);
    gl.uniform3fv(uniforms.forward,outward.map(x=>-x));
    gl.uniform4f(uniforms.lens,field*height/width,field,(far+near)/(far-near),-2*near*far/(far-near));
    for(const sector of sectors.values()) for(const patch of sector.patches.values()) {
      gl.bindBuffer(gl.ARRAY_BUFFER,patch.buffer); gl.vertexAttribPointer(pos,3,gl.FLOAT,false,20,0);
      gl.vertexAttribPointer(uv,2,gl.FLOAT,false,20,12); gl.bindTexture(gl.TEXTURE_2D,patch.texture);
      gl.drawArrays(gl.TRIANGLES,0,patch.count);
    }
  }
  function redraw() {if (!pendingFrame) {pendingFrame=true; requestAnimationFrame(draw);}}
  function fit(items) {
    const lo = [Infinity,Infinity,Infinity], hi = [-Infinity,-Infinity,-Infinity];
    for(const sector of items) for(const patch of sector.patches.values()) for(let i=0;i<3;i++) {
      lo[i]=Math.min(lo[i],patch.lo[i]); hi[i]=Math.max(hi[i],patch.hi[i]);
    }
    if (!Number.isFinite(lo[0])) return;
    target=hi.map((x,i)=>(x+lo[i])/2);
    distance=Math.max(.35,Math.hypot(...hi.map((x,i)=>x-lo[i]))*.65*field*
                      Math.max(1,canvas.clientHeight/Math.max(1,canvas.clientWidth)));
    redraw();
  }
  function follow(value) {
    following=value; followButton.setAttribute('aria-pressed',String(value));
    if (value && sectors.has(currentSector)) fit([sectors.get(currentSector)]);
  }
  function zoom(factor) {distance=Math.max(.08,Math.min(200,distance*factor));}
  function orbit(x,y) {yaw-=x; pitch=Math.max(-1.52,Math.min(1.52,pitch+y));}
  function pan(x,y) {
    const scale=distance*2/(Math.max(canvas.clientHeight,1)*field);
    const cs=Math.cos(yaw),sn=Math.sin(yaw),b=Math.sin(pitch);
    target[0]+=scale*(sn*x-cs*b*y); target[1]+=scale*(-cs*x-sn*b*y); target[2]+=scale*Math.cos(pitch)*y;
  }
  canvas.onpointerdown = event => {
    canvas.setPointerCapture(event.pointerId);
    pointers.set(event.pointerId,[event.clientX,event.clientY]);
  };
  canvas.onpointermove = event => {
    if (!pointers.has(event.pointerId)) return;
    const old=Array.from(pointers.values()), now=[event.clientX,event.clientY];
    const prev=pointers.get(event.pointerId); pointers.set(event.pointerId,now);
    if (following) follow(false);
    if (pointers.size===1) orbit((now[0]-prev[0])*.008,(now[1]-prev[1])*.008);
    if (pointers.size===2) {
      const next=Array.from(pointers.values());
      const spacing = ([a,b])=>Math.max(1,Math.hypot(a[0]-b[0],a[1]-b[1]));
      zoom(spacing(old)/spacing(next)); pan((now[0]-prev[0])*.5,(now[1]-prev[1])*.5);
    }
    redraw();
  };
  canvas.onlostpointercapture = event => pointers.delete(event.pointerId);
  canvas.onpointercancel = canvas.onpointerup = canvas.onlostpointercapture;
  canvas.addEventListener('wheel',event=>{
    event.preventDefault(); follow(false); zoom(Math.exp(Math.sign(event.deltaY)*.13)); redraw();
  },{passive:false});
  canvas.onkeydown = event => {
    if (!['ArrowLeft','ArrowRight','ArrowUp','ArrowDown','+','=','-'].includes(event.key)) return;
    event.preventDefault(); follow(false);
    if (event.key.startsWith('Arrow')) orbit(({ArrowLeft:-.1,ArrowRight:.1})[event.key] || 0,
                                              ({ArrowUp:.1,ArrowDown:-.1})[event.key] || 0);
    else zoom(event.key==='-'?1.15:1/1.15);
    redraw();
  };
  followButton.onclick = ()=>follow(!following);
  document.querySelector('#fit').onclick=()=>{follow(false);fit(sectors.values());};
  new ResizeObserver(redraw).observe(canvas); redraw();

  async function fetchData(path, binary=false) {
    const cancel=new AbortController(), timer=setTimeout(()=>cancel.abort(),12000);
    try {
      const response=await fetch(path,{cache:binary?'default':'no-store',signal:cancel.signal});
      if (!response.ok) throw Error('HTTP '+response.status);
      return binary ? await response.arrayBuffer() : await response.text();
    } finally {clearTimeout(timer);}
  }
  function upload(vertices, image) {
    const texture=gl.createTexture(), buffer=gl.createBuffer();
    gl.bindTexture(gl.TEXTURE_2D,texture);
    for(const name of [gl.TEXTURE_MIN_FILTER,gl.TEXTURE_MAG_FILTER]) gl.texParameteri(gl.TEXTURE_2D,name,gl.LINEAR);
    for(const name of [gl.TEXTURE_WRAP_S,gl.TEXTURE_WRAP_T]) gl.texParameteri(gl.TEXTURE_2D,name,gl.CLAMP_TO_EDGE);
    gl.texImage2D(gl.TEXTURE_2D,0,gl.RGB,image.width,image.height,0,gl.RGB,gl.UNSIGNED_BYTE,image.rgb);
    gl.bindBuffer(gl.ARRAY_BUFFER,buffer); gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(vertices),gl.STATIC_DRAW);
    const lo=[Infinity,Infinity,Infinity], hi=[-Infinity,-Infinity,-Infinity];
    for(let j=0;j<vertices.length;j+=5) for(let i=0;i<3;i++) {
      lo[i]=Math.min(lo[i],vertices[j+i]); hi[i]=Math.max(hi[i],vertices[j+i]);
    }
    return {buffer,texture,lo,hi,count:vertices.length/5};
  }
  function remove(id) {
    for(const patch of sectors.get(id).patches.values()) {gl.deleteBuffer(patch.buffer);gl.deleteTexture(patch.texture);}
    sectors.delete(id); redraw();
  }
  async function update(id, revision) {
    let sector=sectors.get(id);
    if (sector && sector.revision===revision) return;
    const query='?s='+encodeURIComponent(session), prefix='/sector-'+id+'/';
    const groups=readSector(await fetchData(prefix+'sector.obj'+query+'&v='+revision));
    if (!sector) {sector={patches:new Map(),revision:0};sectors.set(id,sector);}
    for(const [key,vertices] of groups) {
      if (sector.patches.has(key)) continue;
      const image=readTexture(await fetchData(prefix+key+'.tga'+query,true));
      sector.patches.set(key,upload(vertices,image));
      if (id===currentSector && following) fit([sector]);
      redraw();
    }
    sector.revision=revision;
  }
  async function poll() {
    try {
      if (document.hidden || gl.isContextLost()) return;
      const data=JSON.parse(await fetchData('/status.json'));
      if (typeof data.session!=='string' || !Number.isSafeInteger(data.sector) || data.sector<0 ||
          !Number.isInteger(data.views) || data.views<0) throw Error('Estado no reconocido');
      if (session!==data.session || data.sector<currentSector) {
        for(const id of sectors.keys()) remove(id);
        session=data.session; follow(true);
      }
      currentSector=data.sector;
      for(const id of sectors.keys()) if (id<currentSector-3) remove(id);
      if (!currentSector) {status.textContent='Esperando la primera vista…';return;}
      await update(currentSector,data.views);
      status.textContent='Sector '+currentSector+' · '+data.views+(data.views===1?' vista':' vistas');
      for(let id=currentSector-1;id>=Math.max(1,currentSector-3);id--) await update(id,-1);
    } catch(error) {
      status.textContent='Esperando datos de ATLAS · Reintentando…';
      console.warn(error);
    } finally {setTimeout(poll,document.hidden?1800:500);}
  }
  canvas.addEventListener('webglcontextlost',event=>{event.preventDefault();status.textContent='Restableciendo la vista 3D…';});
  canvas.addEventListener('webglcontextrestored',()=>location.reload());
  poll();
}
const canvas=document.querySelector('#view');
try {
  const gl=canvas.getContext('webgl',{alpha:false,antialias:true});
  if (!gl) throw Error('WebGL no está disponible en este dispositivo.');
  start(canvas,gl);
} catch(error) {document.querySelector('#status').textContent='No se pudo abrir la vista 3D. '+error.message;}
