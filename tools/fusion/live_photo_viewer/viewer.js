'use strict';

// ATLAS writes each camera observation once and appends it to the active OBJ.
// A material ID is also the immutable texture filename for that observation.
function readSector(text, publishedViews = Infinity) {
  const positions = [], uvs = [], groups = new Map(), eyes = new Map(), segments = new Map();
  let group;
  for (const line of text.split(/\r?\n/)) {
    const [kind, ...v] = line.trim().split(/\s+/);
    if (kind === '#' && v[0] === 'atlas_view' && v.length === 6 && /^\d+$/.test(v[1])) {
      const eye = v.slice(3).map(Number);
      if (/^\d+$/.test(v[2])) segments.set(v[1],v[2]);
      if (eye.every(Number.isFinite)) eyes.set(v[1], eye);
    }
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
  const published = Array.from(groups).slice(0, publishedViews);
  if (!published.length || published.some(([, vertices]) => !vertices.length) ||
      (Number.isFinite(publishedViews) && published.length < publishedViews)) throw Error('Sector incompleto');
  return published.map(([key, vertices]) => ({key, vertices, eye:eyes.get(key), segment:segments.get(key)}));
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
    uniform vec3 eye, right, up, forward; uniform vec4 lens; uniform float pointSize; uniform vec2 screenShift;
    void main() {vec3 d=pos-eye;float z=dot(forward,d);
    gl_Position=vec4(dot(right,d)*lens.x,dot(up,d)*lens.y,z*lens.z+lens.w,z);gl_Position.xy+=screenShift*z;st=uv;gl_PointSize=pointSize;}`],
    [gl.FRAGMENT_SHADER,`precision highp float; varying highp vec2 st; uniform sampler2D photo; uniform vec4 tint;
    void main(){ gl_FragColor=tint.a>0.0 ? tint : texture2D(photo,st); }`]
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
  for (const name of ['eye','right','forward','up','lens','pointSize','tint','screenShift']) uniforms[name] = gl.getUniformLocation(p,name);
  const pos = gl.getAttribLocation(p,'pos'), uv = gl.getAttribLocation(p,'uv');
  gl.useProgram(p); gl.enableVertexAttribArray(pos); gl.enableVertexAttribArray(uv);
  gl.enable(gl.DEPTH_TEST); gl.pixelStorei(gl.UNPACK_ALIGNMENT,1);
  let target = [0,0,0], distance = 4, yaw = -1.1, pitch = .35;
  let following = true, session, pendingFrame = false, currentSector = 0;
  const field = 1/Math.tan(Math.PI/7);
  const panel = document.getElementById('surface-panel');
  let surface=null, surfaceKey=null, surfaceRequest=0, pinned=null;
  let single=false, context=true, wantFocus=false, inspecting=false;
  const params=new URLSearchParams(location.search);
  let initialFocus=params.get('vista')==='toma';

  function freeSurface() {
    if (surface) for (const shape of [surface.fused,surface.last]) {
      gl.deleteBuffer(shape.vertexBuffer);gl.deleteBuffer(shape.returnBuffer);gl.deleteBuffer(shape.indexBuffer);gl.deleteBuffer(shape.edgeBuffer);
    }
    surface=null;surfaceKey=null;panel.hidden=true;
  }
  function uploadSurface(mesh) {
    const points=mesh.vertices_m, tris=mesh.triangles;
    const returns=Array.isArray(mesh.returns_m) ? mesh.returns_m : points;
    if (!Array.isArray(points) || points.length>65535 || !Array.isArray(tris) ||
        ![...points,...returns].every(v=>Array.isArray(v) && v.length===3 && v.every(Number.isFinite)) ||
        !tris.every(t=>Array.isArray(t) && t.length===3 && t.every(i=>Number.isInteger(i) && i>=0 && i<points.length))) {
      throw Error('Malla local sin índices o coordenadas válidas');
    }
    function buffer(target, data) {
      const b=gl.createBuffer();gl.bindBuffer(target,b);gl.bufferData(target,data,gl.STATIC_DRAW);return b;
    }
    const edges = tris.flatMap(([a,b,c])=>[a,b,b,c,c,a]);
    const lo=[Infinity,Infinity,Infinity], hi=[-Infinity,-Infinity,-Infinity];
    for (const v of (points.length ? points : returns)) for(let k=0;k<3;k++) {lo[k]=Math.min(lo[k],v[k]);hi[k]=Math.max(hi[k],v[k]);}
    return {vertexBuffer:buffer(gl.ARRAY_BUFFER,new Float32Array(points.flat())),
            returnBuffer:buffer(gl.ARRAY_BUFFER,new Float32Array(returns.flat())),returns:returns.length,
            measured:Number.isInteger(mesh.unique_points)?mesh.unique_points:returns.length,
            indexBuffer:buffer(gl.ELEMENT_ARRAY_BUFFER,new Uint16Array(tris.flat())),
            edgeBuffer:buffer(gl.ELEMENT_ARRAY_BUFFER,new Uint16Array(edges)),
            count:points.length, triangles:tris.length, lo, hi};
  }
  function drawSurface() {
    if (!surface) return;
    const shape=single ? surface.last : surface.fused;
    if (!shape.count && !shape.returns) return;
    gl.bindBuffer(gl.ARRAY_BUFFER,shape.returnBuffer);gl.vertexAttribPointer(pos,3,gl.FLOAT,false,0,0);
    gl.disableVertexAttribArray(uv);gl.vertexAttrib2f(uv,0,0);
    gl.enable(gl.BLEND);gl.blendFunc(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA);
    gl.depthMask(false);gl.depthFunc(gl.LEQUAL);
    gl.uniform4f(uniforms.tint,1,.72,.26,1);
    gl.drawArrays(gl.POINTS,0,shape.returns);
    gl.bindBuffer(gl.ARRAY_BUFFER,shape.vertexBuffer);gl.vertexAttribPointer(pos,3,gl.FLOAT,false,0,0);
    gl.uniform4f(uniforms.tint,.05,.73,.67,.58);
    gl.enable(gl.POLYGON_OFFSET_FILL);gl.polygonOffset(-1,-1);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER,shape.indexBuffer);
    gl.drawElements(gl.TRIANGLES,3*shape.triangles,gl.UNSIGNED_SHORT,0);
    gl.disable(gl.POLYGON_OFFSET_FILL);
    gl.uniform4f(uniforms.tint,.52,.97,.89,.92);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER,shape.edgeBuffer);
    gl.drawElements(gl.LINES,6*shape.triangles,gl.UNSIGNED_SHORT,0);
    gl.uniform4f(uniforms.tint,.84,1,.89,1);gl.drawArrays(gl.POINTS,0,shape.count);
    gl.enableVertexAttribArray(uv);gl.depthMask(true);gl.depthFunc(gl.LESS);gl.disable(gl.BLEND);
  }
  function focusSurface() {
    if (!surface || !(surface.fused.count || surface.fused.returns)) return;
    follow(false);inspecting=true;
    const {lo,hi}=surface.fused;
    target=lo.map((v,i)=>(v+hi[i])/2);
    const eye=surface.data.last_camera_position_m;
    if (Array.isArray(eye) && eye.length===3 && eye.every(Number.isFinite)) {
      const [x,y,z]=eye.map((v,i)=>v-target[i]);
      if (Math.hypot(x,y,z)>.01) {
        yaw=Math.atan2(y,x);pitch=Math.max(-1.52,Math.min(1.52,Math.atan2(z,Math.hypot(x,y))));
      }
    }
    distance=Math.max(.18,Math.hypot(...hi.map((v,i)=>v-lo[i]))*field*
                            Math.max(1,canvas.clientHeight/Math.max(1,canvas.clientWidth)));
    redraw();
  }
  function renderSurfaceCard() {
    if (!surface) {panel.hidden=true;return;}
    panel.hidden=canvas.hidden;
    const shape=single?surface.last:surface.fused, s=surface.data;
    document.getElementById('surface-title').textContent='Toma · '+String(s.track_id || s.id);
    const hits=document.createElement('span');hits.className='point-count';
    hits.textContent=shape.measured+' retornos en contorno'+
      (shape.returns<shape.measured?' ('+shape.returns+' dibujados)':'');
    const tris=document.createElement('span');tris.className='mesh-count';tris.textContent=shape.triangles+' triángulos';
    const countText=single?'Última vista':s.views+(s.views===1?' posición':' posiciones');
    document.getElementById('surface-counts').replaceChildren(countText+' · ',hits,' · ',tris);
    document.getElementById('surface-guide').textContent=surfaceGuidance(s);
    renderAngleCoverage(document.getElementById('mesh-angles'),s.guidance);
    document.getElementById('surface-focus').disabled=!(surface.fused.count || surface.fused.returns);
    document.getElementById('surface-single').setAttribute('aria-pressed',String(single));
    document.getElementById('surface-fused').setAttribute('aria-pressed',String(!single));
    document.getElementById('surface-context').setAttribute('aria-pressed',String(context));
  }
  document.getElementById('surface-single').onclick=()=>{single=true;renderSurfaceCard();redraw();};
  document.getElementById('surface-fused').onclick=()=>{single=false;renderSurfaceCard();redraw();};
  document.getElementById('surface-focus').onclick=()=>{if(surface) pinned=surface.data;focusSurface();};
  document.getElementById('surface-context').onclick=()=>{context=!context;renderSurfaceCard();redraw();};

  async function syncSurface(status) {
    // Only one active object is drawn. The object picker can explicitly recall an earlier one.
    const here=sectors.get(currentSector);
    const recent=Array.isArray(status.surfaces)?status.surfaces:[];
    const compatible=s=>s.sector>=Math.max(1,currentSector-3) && s.sector<=currentSector &&
      (here?.segment!=null ? String(s.segment)===here.segment :
       status.segment!=null ? String(s.segment)===String(status.segment) : s.sector===currentSector);
    const requested=initialFocus && params.get('superficie');
    const active=pinned ? (recent.find(s=>s.id===pinned.id)||pinned) : requested ?
      recent.find(s=>s.id===requested) : recent.filter(compatible).sort((a,b)=>b.sector-a.sector ||
        Number(b.status==='mesh_supported')-Number(a.status==='mesh_supported') ||
        String(b.view).localeCompare(String(a.view)))[0];
    if (!active) {
      if (surface || surfaceKey) {surfaceRequest++;freeSurface();redraw();}
      return;
    }
    const key=[session,active.id,active.version ?? active.last_view ?? active.view].join('/');
    if (initialFocus) {pinned=active;wantFocus=true;initialFocus=false;context=false;}
    if (key===surfaceKey) {if(wantFocus && surface){wantFocus=false;focusSurface();}renderSurfaceCard();return;}
    const token=++surfaceRequest, activeSession=session;
    if (surface?.data.id!==active.id) {freeSurface();redraw();}
    surfaceKey=key;
    try {
      const data=JSON.parse(await fetchData('/superficies/'+encodeURIComponent(active.id)+'.json?s='+encodeURIComponent(session)));
      if (token!==surfaceRequest || session!==activeSession) return;
      if (data.id!==active.id) throw Error('Superficie de otra toma');
      freeSurface();
      surface={fused:uploadSurface(data),last:uploadSurface(data.single_view || data.single_view_mesh || {vertices_m:[],triangles:[]}),
               data:{...active,...data}};
      surfaceKey=key;
      if (wantFocus) {wantFocus=false;focusSurface();}
      renderSurfaceCard();redraw();
    } catch(error) {
      if (token===surfaceRequest) {freeSurface();redraw();}
      console.warn(error);
    }
  }
  document.addEventListener('inspect-atlas-surface',event=>{
    initialFocus=false;pinned=event.detail;wantFocus=true;single=false;context=true;
    syncSurface({surfaces:[pinned]});
  });
  document.addEventListener('atlas-mode-change',()=>{renderSurfaceCard();redraw();});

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
    // Keep the selected physical object in the unobstructed part of the viewport.
    let shiftX=0, shiftY=0;
    if (inspecting && surface && !panel.hidden) {
      const bounds=panel.getBoundingClientRect();
      if (canvas.clientWidth>=700) shiftX=-(bounds.width+20)/canvas.clientWidth;
      else shiftY=Math.max(0,(canvas.clientHeight-bounds.top-64)/canvas.clientHeight);
    }
    gl.uniform2f(uniforms.screenShift,shiftX,shiftY);
    gl.uniform4f(uniforms.tint,0,0,0,0);gl.uniform1f(uniforms.pointSize,Math.min(6,3*scale));
    if (!surface || context) for(const [id,sector] of sectors) {
      if (surface && pinned && (sector.segment!=null && surface.data.segment!=null ?
          sector.segment!==String(surface.data.segment) : id!==surface.data.sector)) continue;
      for(const patch of sector.patches.values()) {
        gl.bindBuffer(gl.ARRAY_BUFFER,patch.buffer);gl.vertexAttribPointer(pos,3,gl.FLOAT,false,20,0);
        gl.vertexAttribPointer(uv,2,gl.FLOAT,false,20,12);gl.bindTexture(gl.TEXTURE_2D,patch.texture);
        gl.drawArrays(gl.TRIANGLES,0,patch.count);
      }
    }
    drawSurface();
  }
  function redraw() {if (!pendingFrame) {pendingFrame=true; requestAnimationFrame(draw);}}
  function fit(items, capturedEye) {
    const lo = [Infinity,Infinity,Infinity], hi = [-Infinity,-Infinity,-Infinity];
    for(const sector of items) for(const patch of sector.patches.values()) for(let i=0;i<3;i++) {
      lo[i]=Math.min(lo[i],patch.lo[i]); hi[i]=Math.max(hi[i],patch.hi[i]);
    }
    if (!Number.isFinite(lo[0])) return;
    target=hi.map((x,i)=>(x+lo[i])/2);
    if (capturedEye) {
      const [x,y,z] = capturedEye.map((v,i)=>v-target[i]);
      const horizontal = Math.hypot(x,y);
      if (Math.hypot(horizontal,z) > .05) {
        if (horizontal > .001) yaw=Math.atan2(y,x);
        pitch=Math.max(-1.52,Math.min(1.52,Math.atan2(z,horizontal)));
      }
    }
    distance=Math.max(.35,Math.hypot(...hi.map((x,i)=>x-lo[i]))*.65*field*
                      Math.max(1,canvas.clientHeight/Math.max(1,canvas.clientWidth)));
    redraw();
  }
  function follow(value) {
    if (value) {inspecting=false;pinned=null;single=false;wantFocus=false;context=true;renderSurfaceCard();}
    following=value; followButton.setAttribute('aria-pressed',String(value));
    if (value && sectors.has(currentSector)) {
      const sector=sectors.get(currentSector);
      fit([sector],sector.eye);
    }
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
  document.querySelector('#fit').onclick=()=>{inspecting=false;follow(false);fit(sectors.values());};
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
    const groups=readSector(await fetchData(prefix+'sector.obj'+query+'&v='+revision), revision<0 ? Infinity : revision);
    if (sector && revision>=0 && sector.patches.size>revision) {remove(id); sector=null;}
    if (!sector) {sector={patches:new Map(),revision:0};sectors.set(id,sector);}
    for(const {key,vertices} of groups) {
      if (sector.patches.has(key)) continue;
      const image=readTexture(await fetchData(prefix+key+'.tga'+query,true));
      sector.patches.set(key,upload(vertices,image));
      redraw();
    }
    sector.eye=groups[groups.length-1].eye;sector.segment=groups[groups.length-1].segment;
    if (id===currentSector && following) fit([sector],sector.eye);
    sector.revision=revision;
  }
  async function poll() {
    try {
      if (document.hidden || document.querySelector('#view').hidden || gl.isContextLost()) return;
      const data=JSON.parse(await fetchData('/status.json'));
      if (typeof data.session!=='string' || !Number.isSafeInteger(data.sector) || data.sector<0 ||
          !Number.isInteger(data.views) || data.views<0) throw Error('Estado no reconocido');
      if (session!==data.session || data.sector<currentSector) {
        for(const id of sectors.keys()) remove(id);
        surfaceRequest++;freeSurface();session=data.session;follow(true);
      }
      currentSector=data.sector;
      for(const id of sectors.keys()) if (id<currentSector-3 && id!==pinned?.sector) remove(id);
      if (pinned?.sector && pinned.sector < currentSector-3 && !sectors.has(pinned.sector)) await update(pinned.sector,-1);
      if (!currentSector) {status.textContent='Esperando la primera vista…';return;}
      await update(currentSector,data.views);
      void syncSurface(data);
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

function renderAngleCoverage(box, guide) {
  const measured=guide?.supported_azimuths_deg, photographed=guide?.sampled_azimuths_deg;
  if (!Array.isArray(measured) || !Array.isArray(photographed)) {box.hidden=true;return;}
  box.hidden=false;
  const angles=Array.from(new Set([...measured,...photographed,...(guide.missing_azimuths_deg || [])])).sort((a,b)=>a-b);
  const key=JSON.stringify([angles,measured,photographed,guide.target_azimuth_deg]);
  if (box.dataset.revision===key) return;
  box.dataset.revision=key;
  const ul=document.createElement('ul');
  for (const a of angles) {
    const m=measured.includes(a), p=photographed.includes(a);
    const li=document.createElement('li');
    li.textContent=(a>0?'+':'')+a+'°';
    li.classList.toggle('measured',m);li.classList.toggle('photo-only',p && !m);
    li.classList.toggle('suggested',a===guide.target_azimuth_deg);
    const title=li.textContent+' · '+(m?'con malla':p?'sólo foto':'pendiente')+
      (a===guide.target_azimuth_deg?' · vista sugerida':'');
    li.setAttribute('aria-label',title);li.title=title;
    ul.append(li);
  }
  const legend=document.createElement('span');legend.className='coverage-legend';
  const hasMesh=document.createElement('b');hasMesh.textContent='Aporta malla';
  const onlyPhoto=document.createElement('i');onlyPhoto.textContent='Sólo foto';
  legend.append(hasMesh,' · ',onlyPhoto,' · Pendiente');
  box.replaceChildren('Cobertura acumulada · 0° frente a la pared',ul,legend);
}
function surfaceGuidance(surface) {
  const g=surface?.guidance;
  if (!g || !g.message) return '';
  const target=Number.isFinite(g.target_azimuth_deg) ?
    'Siguiente ángulo '+(g.target_azimuth_deg>0?'+':'')+g.target_azimuth_deg+'°. ' : '';
  return target+g.message.replace('Mirando la toma desde esta foto','Desde la última posición, mirando hacia la toma');
}

function startObjectInspection() {
  const byId = id => document.getElementById(id);
  const pane = byId('object-pane'), photo = byId('object-photo'), empty = byId('object-empty');
  const select = byId('object-select'), status = byId('object-status'), feedback = byId('mark-feedback');
  const begin = byId('mark-logo'), save = byId('mark-save'), undo = byId('mark-back'), cancel = byId('mark-cancel');
  const names = {'electrical outlet':'Toma','electrical panel':'Tablero','logo':'Rótulo'};
  const faces = {front:'frente',left:'izquierda',right:'derecha',top:'superior',bottom:'inferior',back:'trasera'};
  const missing = {
    mask_outside_or_too_small:'Un contorno visible de mayor tamaño',
    insufficient_direct_lidar:'Más retornos LiDAR dentro del contorno',
    insufficient_distinct_pixels:'Retornos en más píxeles distintos',
    ambiguous_depth_or_line_support:'Puntos repartidos sobre una misma cara',
    insufficient_mask_coverage:'Retornos cerca de los bordes de la cara',
    inconsistent_pixel_to_surface_fit:'Mejor correspondencia entre foto y superficie',
    singular_pixel_to_surface_fit:'Otra vista que permita ajustar la superficie',
    unreliable_visible_extents:'Una vista con los extremos de la cara bien medidos'
  };
  let session, snapshot, frame, selection, timer, running = false, epoch = 0, followNewLogo;
  let optionKey, paintKey, historyId, photoRevision=0, choiceRevision=0;
  let inventory=[], inventoryCount=0, archiveDetail=null;
  let marks = null, sending = false;

  async function request(path, {binary=false,accepted=false,...options} = {}) {
    const controller = new AbortController(), timeout = setTimeout(() => controller.abort(), 12000);
    try {
      const response = await fetch(path, {cache:'no-store', ...options, signal:controller.signal});
      if (!response.ok || (accepted && response.status!==202)) throw Error('HTTP '+response.status);
      if (accepted) return;
      return binary ? await response.arrayBuffer() : await response.json();
    } finally { clearTimeout(timeout); }
  }
  function note(message) {
    feedback.textContent = message;
    feedback.hidden = !message;
  }
  function chosenObservation() {
    return (frame?.observations || []).find(item => String(item.track_id) === select.value);
  }
  function label(className) {return names[className] || className || 'Objeto';}
  function renderPhoto() {
    if (!frame) {photo.hidden = true;empty.hidden = false;paintKey=null;return;}
    photo.hidden = false;empty.hidden = true;
    const key=JSON.stringify([session,frame.sector,frame.view,select.value,frame.observations?.map(o=>o.polygon),marks]);
    if (paintKey===key) return;
    paintKey=key;
    const ctx = photo.getContext('2d');
    // Display this sensor exposure upright. All outlines and submitted selections stay in TGA pixels.
    photo.width = frame.height;photo.height = frame.width;
    ctx.setTransform(0,1,-1,0,frame.height,0);
    ctx.drawImage(frame.surface,0,0);
    const line = Math.max(1.2, Math.min(frame.width,frame.height)/160);
    function outline(points, color, closed, vertices = false) {
      if (!points?.length) return;
      ctx.beginPath();ctx.moveTo(points[0][0]+.5,points[0][1]+.5);
      for (const [x,y] of points.slice(1)) ctx.lineTo(x+.5,y+.5);
      if (closed) ctx.closePath();
      ctx.strokeStyle = color;ctx.lineWidth = line;ctx.stroke();
      if (vertices) for (const [x,y] of points) {
        ctx.beginPath();ctx.arc(x+.5,y+.5,1.8*line,0,Math.PI*2);ctx.fillStyle=color;ctx.fill();
      }
    }
    for (const item of frame.observations || []) {
      outline(item.polygon, String(item.track_id) === select.value ? '#9bffab' : '#ffbf63', true);
    }
    if (marks) outline(marks,'#61e4ff',marks.length>=3,true);
  }
  function knownTracks() {
    const tracks=new Map((snapshot?.tracks || []).map(t=>[String(t.id),t]));
    if (archiveDetail && !tracks.has(String(archiveDetail.id))) tracks.set(String(archiveDetail.id),archiveDetail);
    for (const t of inventory) if (!tracks.has(String(t.id))) tracks.set(String(t.id),t);
    return Array.from(tracks.values());
  }
  function renderDetails() {
    const obs = chosenObservation();
    const track = knownTracks().find(t => String(t.id) === select.value);
    const details = byId('measure-details'), summary = byId('measure-status');
    details.replaceChildren();
    const mv=track?.multiview || obs?.multiview;
    byId('object-accumulation').hidden=!mv?.id;
    if (mv?.id) {
      const count=mv.unique_points;
      byId('object-surface-counts').textContent=mv.views+(mv.views===1?' posición independiente':' posiciones independientes')+
        (Number.isFinite(count)?' · '+count+' retornos distintos en contorno':'')+
        (Number.isFinite(mv.mesh_area_m2)?' · '+(mv.mesh_area_m2*10000).toLocaleString('es-CR',{maximumFractionDigits:1})+' cm² de malla':'');
      renderAngleCoverage(byId('object-angles'),mv.guidance);
      byId('object-surface-guide').textContent=surfaceGuidance(mv);
    }
    if (!obs && !track) {
      summary.textContent = frame ? 'Aún no hay objetos identificados.' : 'Esperando datos de clasificación.';return;
    }
    const geometry = obs?.geometry || track?.geometry;
    const measured = geometry?.status === 'lidar_supported';
    summary.textContent = measured ? (mv?'Medida provisional en una vista':'Medido con LiDAR · provisional') : mv?.status==='mesh_supported' ?
      'Malla parcial respaldada por varias vistas' : 'Identificado en la foto · falta soporte LiDAR';
    function row(name, value) {
      const dt = document.createElement('dt'), dd = document.createElement('dd');
      dt.textContent = name;dd.textContent = value;details.append(dt,dd);
    }
    const fmt = (n,digits) => n.toLocaleString('es-CR',{maximumFractionDigits:digits});
    const cm = n => Number.isFinite(n) ? fmt(n*100,1)+' cm' : 'Pendiente';
    row('Observación',obs ? (historyId ? 'Foto de referencia del objeto' : 'En la foto mostrada') : 'En una foto anterior');
    if (Number.isFinite(obs?.confidence) && obs.class_name !== 'logo') row('Confianza',fmt(obs.confidence*100,0)+' %');
    if (measured) {
      row('Ancho visible',cm(geometry.width_m));row('Alto visible',cm(geometry.height_m));
      const center = geometry.center_m;
      if (Array.isArray(center) && center.length===3 && center.every(Number.isFinite)) {
        row('Centro local',['X','Y','Z'].map((axis,i)=>axis+' '+fmt(center[i],2)+' m').join(' · '));
      }
    } else if (obs && track?.geometry?.status === 'lidar_supported') {
      row('Medida previa',cm(track.geometry.width_m)+' × '+cm(track.geometry.height_m));
    }
    if (!measured && missing[geometry?.reason]) row(mv?'Esta foto necesita':'Para medir',missing[geometry.reason]);
    if (Number.isFinite(geometry?.support?.coverage_fraction)) {
      row(mv?'Cobertura en esta foto':'Cobertura de cara',fmt(geometry.support.coverage_fraction*100,0)+' %');
    }
    if (Number.isInteger(track?.observations)) row(mv?'Fotos vinculadas':'Vistas',String(track.observations));
    const describe = values => values.map(f => faces[f] || f).join(', ');
    if (track?.observed_faces?.length) row('Caras vistas',describe(track.observed_faces));
    if (Array.isArray(track?.pending_faces)) row(mv?'Caras por completar':'Por observar',track.pending_faces.length ? describe(track.pending_faces) : 'Todas las caras registradas');
  }
  function renderSelector() {
    const visible = new Map((frame?.observations || []).map(o => [String(o.track_id),o]));
    const earlier = knownTracks().filter(t => !visible.has(String(t.id)));
    function group(title, entries) {
      if (!entries.length) return;
      const opts = document.createElement('optgroup');opts.label = title;
      for (const [id,className] of entries) opts.append(new Option(label(className)+' · '+id,id));
      select.append(opts);
    }
    const current=Array.from(visible,([id,item]) => [id,item.class_name]);
    const previous=earlier.map(t => [String(t.id),t.class_name]);
    const key=JSON.stringify([current,previous]);
    // Preserve the open native picker during status polls on iOS.
    if (key!==optionKey) {
      optionKey=key;
      select.replaceChildren();group('En la foto',current);group('En otras fotos',previous);
      select.disabled=!select.options.length;
      if (select.disabled) select.append(new Option('Sin objetos identificados',''));
    }
    if (Array.from(select.options).some(opt => opt.value === selection)) select.value=selection;
    renderDetails();
  }
  function controls() {
    begin.hidden = marks!==null;
    begin.disabled = snapshot?.state!=='ready' || !frame || (historyId && !chosenObservation());
    byId('return-live').hidden = !historyId || marks!==null;
    select.disabled = marks!==null || !select.value;
    byId('mark-controls').hidden = marks===null;
    photo.classList.toggle('marking',marks!==null);
    if (!marks) return;
    byId('mark-instruction').textContent = 'Foto congelada. Toca el borde del rótulo en orden. '+
      (marks.length<3 ? 'Faltan '+(3-marks.length)+' puntos como mínimo.' :
        marks.length+' puntos. Puedes afinar el contorno o medirlo.');
    undo.disabled = sending || !marks.length;save.disabled = sending || marks.length<3 || snapshot?.state!=='ready';cancel.disabled = sending;
  }
  function clearSession() {
    frame=null;selection=undefined;snapshot=null;marks=null;sending=false;followNewLogo=null;historyId=null;photoRevision++;
    inventory=[];inventoryCount=0;archiveDetail=null;choiceRevision++;
    byId('photo-source').textContent='Sin foto';empty.textContent='Esperando una foto analizada…';
    note('');renderSelector();renderPhoto();controls();
  }
  async function setFrame(latest, token) {
    if (marks || !latest) return;
    const revision=photoRevision;
    if (frame?.view === latest.view && frame.sector === latest.sector) {
      frame.observations=latest.observations;return;
    }
    if (!Number.isSafeInteger(latest.sector) || latest.sector<1 || !/^\d+$/.test(latest.view)) throw Error('Vista inválida');
    const buffer = await request('/sector-'+latest.sector+'/'+latest.view+'.tga?s='+encodeURIComponent(session),{binary:true,cache:'default'});
    if (token!==epoch || revision!==photoRevision || marks || pane.hidden) return;
    const decoded=readTexture(buffer);
    if (decoded.width!==latest.width || decoded.height!==latest.height) throw Error('Resolución de foto diferente');
    const surface=document.createElement('canvas');surface.width=latest.width;surface.height=latest.height;
    const ctx=surface.getContext('2d'), pixels=ctx.createImageData(latest.width,latest.height);
    for (let i=0,j=0;i<decoded.rgb.length;i+=3,j+=4) {
      pixels.data[j]=decoded.rgb[i];pixels.data[j+1]=decoded.rgb[i+1];pixels.data[j+2]=decoded.rgb[i+2];pixels.data[j+3]=255;
    }
    ctx.putImageData(pixels,0,0);frame={...latest,surface};
    byId('photo-source').textContent='Sector '+frame.sector+' · Foto '+frame.view;
  }
  function requestedFrame() {
    if (!historyId) return snapshot?.latest;
    const track=knownTracks().find(t=>String(t.id)===historyId);
    const e=track?.evidence;
    if (!e) return null;
    return {...e,observations:[{track_id:track.id,class_name:track.class_name,
      confidence:e.confidence,geometry:e.geometry,polygon:e.polygon}]};
  }
  async function inspectSelection() {
    const token=epoch, revision=++photoRevision;
    try {
      await setFrame(requestedFrame(),token);
      if (token!==epoch || revision!==photoRevision) return;
      renderSelector();renderPhoto();
    } catch(error) {
      if (token===epoch && revision===photoRevision) note('No se pudo cargar la foto de referencia.');
    } finally {controls();}
  }
  async function pollObjects() {
    if (running || pane.hidden) return;
    const token = epoch;running=true;
    try {
      if (document.hidden) return;
      const active=await request('/status.json');
      if (token!==epoch || pane.hidden) return;
      if (session!==active.session) {clearSession();session=active.session;}
      const data=await request('/objetos.json?s='+encodeURIComponent(session));
      if (token!==epoch || pane.hidden || data.session!==session) return;
      snapshot=data;
      const captions={disabled:'Clasificación desactivada',starting:'Iniciando clasificador…',ready:'Clasificador activo',error:'Clasificador detenido'};
      status.textContent=captions[data.state] || 'Esperando clasificación…';
      if (data.state==='error' && data.message) status.textContent+=' · '+data.message;
      if (!frame) empty.textContent=data.state==='disabled' ? 'Esta captura no tiene clasificación activa.' : 'Esperando una foto analizada…';
      if (data.total_tracks>data.tracks.length && data.total_tracks!==inventoryCount) {
        try {
          const index=await request('/inventario.json?s='+encodeURIComponent(session));
          if (token!==epoch || index.session!==session) return;
          inventory=index.tracks;inventoryCount=inventory.length;
        } catch { /* Continue displaying the recent tracks if the inventory is temporarily unavailable. */ }
      }
      await setFrame(requestedFrame(),token);
      if (token!==epoch || pane.hidden) return;
      if (followNewLogo) {
        const found=knownTracks().find(t=>t.class_name==='logo' && !followNewLogo.has(String(t.id)));
        if (found) {selection=String(found.id);followNewLogo=null;
          if (historyId && found.evidence) {historyId=selection;await inspectSelection();}
        }
      }
      renderSelector();renderPhoto();
    } catch (error) {
      if (token===epoch) {snapshot=null;status.textContent='Sin conexión al clasificador · Reintentando…';}
    } finally {
      running=false;controls();
      if (!pane.hidden) {clearTimeout(timer);timer=setTimeout(pollObjects,document.hidden?2000:800);}
    }
  }
  function changeMode(objects) {
    epoch++;clearTimeout(timer);
    pane.hidden=!objects;byId('view').hidden=objects;byId('status').hidden=objects;
    byId('mesh-controls').hidden=objects;status.hidden=!objects;
    byId('show-mesh').setAttribute('aria-pressed',String(!objects));byId('show-objects').setAttribute('aria-pressed',String(objects));
    byId('view-title').textContent=objects?'Inspección en vivo':'Malla en vivo';
    document.dispatchEvent(new Event('atlas-mode-change'));
    if (objects) {status.textContent='Conectando…';pollObjects();}
    else if (!sending) {marks=null;note('');controls();}
  }
  byId('inspect-surface').onclick=()=>{
    const mv=knownTracks().find(t=>String(t.id)===select.value)?.multiview || chosenObservation()?.multiview;
    if (!mv?.id) return;
    changeMode(false);
    document.dispatchEvent(new CustomEvent('inspect-atlas-surface',{detail:mv}));
  };
  byId('show-mesh').onclick=()=>changeMode(false);
  byId('show-objects').onclick=()=>changeMode(true);
  select.onchange=async()=>{
    if (marks) return;
    selection=select.value;
    const choice=++choiceRevision, active=session;
    let track=knownTracks().find(t=>String(t.id)===selection);
    if (track && !track.geometry && !track.evidence) {
      try {
        const details=await request('/objetos/'+encodeURIComponent(selection)+'.json?s='+encodeURIComponent(session));
        if (choice!==choiceRevision || session!==active || pane.hidden) return;
        archiveDetail=details;track=details;
      } catch {
        if (choice===choiceRevision) note('No se pudo recuperar la ficha de ese objeto.');
        return;
      }
    } else if (track) archiveDetail=track;
    const current=snapshot?.latest?.observations?.some(o=>String(o.track_id)===selection);
    historyId=(!current && track?.evidence) ? selection : null;
    if (!historyId && !current) {renderDetails();renderPhoto();}
    inspectSelection();
  };
  byId('return-live').onclick=()=>{choiceRevision++;historyId=null;selection=undefined;inspectSelection();};
  begin.onclick=()=>{if (!begin.disabled) {marks=[];note('');controls();}};
  undo.onclick=()=>{if (marks && !sending) {marks.pop();note('');controls();renderPhoto();}};
  cancel.onclick=()=>{if (!sending) {marks=null;note('');controls();renderPhoto();}};
  photo.addEventListener('click', e=>{
    if (!frame || !marks || sending) return;
    if (marks.length>=64) {note('Se alcanzaron los 64 puntos del contorno.');return;}
    const rect=photo.getBoundingClientRect(), scale=Math.min(rect.width/photo.width,rect.height/photo.height);
    const u=(e.clientX-rect.left-(rect.width-photo.width*scale)/2)/scale;
    const v=(e.clientY-rect.top-(rect.height-photo.height*scale)/2)/scale;
    if (u<0 || u>=photo.width || v<0 || v>=photo.height) return;
    // Rotating native (x,y) clockwise places it at (height - 1 - y, x).
    marks.push([Math.floor(v),frame.height-1-Math.floor(u)]);note('');controls();renderPhoto();
  });
  save.onclick=async()=>{
    if (!marks || marks.length<3 || sending || !frame || snapshot?.state!=='ready') return;
    const sides=marks.map((a,i)=>[a,marks[(i+1)%marks.length]]);
    const turn=(a,b,c)=>(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);
    const area2=sides.reduce((area,[a,b])=>area+a[0]*b[1]-a[1]*b[0],0);
    const crossing=sides.some(([a,b],i)=>sides.some(([c,d],j)=>
      j>i+1 && !(i===0 && j===sides.length-1) && turn(a,b,c)*turn(a,b,d)<0 && turn(c,d,a)*turn(c,d,b)<0));
    if (Math.abs(area2)<8 || crossing || new Set(marks.map(p=>p.join(','))).size!==marks.length) {
      note('Dibuja un contorno con área, siguiendo el borde sin cruzarlo.');return;
    }
    const capture=session, oldIds=new Set(knownTracks().filter(t=>t.class_name==='logo').map(t=>String(t.id)));
    sending=true;controls();
    try {
      await request('/rotulo',{accepted:true,method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({
        session:capture,sector:frame.sector,view:frame.view,polygon:marks
      })});
      if (capture===session) {marks=null;followNewLogo=oldIds;note('Rótulo enviado para medir.');}
    } catch(error) {if (capture===session) note('No se pudo registrar el rótulo. Puedes volver a enviarlo.');}
    finally {sending=false;controls();renderPhoto();}
  };
  if (new URLSearchParams(location.search).get('vista')==='objetos') changeMode(true);
}
startObjectInspection();
