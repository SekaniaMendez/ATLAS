"""Combine ATLAS live OBJ sectors into a metric GLB, retaining one selectable mesh per sector."""
import argparse
import json
import math
from pathlib import Path
import struct
import tempfile
import zipfile

import numpy as np


def read_mesh(path):
    positions, uvs, faces, sources = [], [], [], []
    image = -1
    for line in path.read_text().splitlines():
        row = line.split()
        if not row:
            continue
        if row[0] == "usemtl":
            if not row[1].startswith("foto") or not row[1][4:].isdigit():
                raise ValueError(f"Material inesperado en {path}")
            sources.append(path.parent/(row[1][4:]+".tga"))
            image = len(sources)-1
        elif row[0] == "v":
            x,y,z = map(float, row[1:])
            positions.append((x,z,-y))  # glTF, metres, +Y up
        elif row[0] == "vt":
            u,v = map(float, row[1:])
            uvs.append((u,1-v,image))
        elif row[0] == "f":
            indices = [tuple(map(int,x.split("/"))) for x in row[1:]]
            if len(indices) != 3 or any(v != t or v <= 0 or v > len(uvs) for v,t in indices):
                raise ValueError(f"Caras incompatibles con el exportador de sectores en {path}")
            faces.append([v-1 for v,_ in indices])
    if not faces or len(positions) != len(uvs) or not sources:
        raise ValueError(f"Malla incompleta: {path}")
    return np.asarray(positions,dtype="<f4"),np.asarray(uvs),np.asarray(faces,dtype="<u4"),sources


def texture_atlas(sources, uvs):
    import cv2
    # Make a compact overview; the individual sector folders retain the original transmitted resolution.
    cols = math.ceil(math.sqrt(len(sources)))
    rows = math.ceil(len(sources)/cols)
    tile_w,tile_h,pad = 320,240,3
    stride_w,stride_h = tile_w+2*pad,tile_h+2*pad
    atlas = np.zeros((rows*stride_h,cols*stride_w,3),np.uint8)
    coords = np.empty((len(uvs),2),dtype="<f4")
    for i,source in enumerate(sources):
        raw = source.read_bytes()
        w,h = struct.unpack_from("<HH",raw,12)
        if raw[:3]!=bytes((0,0,2)) or raw[16:18]!=bytes((24,32)) or len(raw)!=18+3*w*h:
            raise ValueError(f"Textura TGA incompatible: {source}")
        pic = np.frombuffer(raw,np.uint8,offset=18).reshape(h,w,3)
        tile = cv2.resize(pic,(tile_w,tile_h),interpolation=cv2.INTER_AREA)
        x,y = (i%cols)*stride_w,(i//cols)*stride_h
        atlas[y:y+stride_h,x:x+stride_w] = cv2.copyMakeBorder(tile,pad,pad,pad,pad,cv2.BORDER_REPLICATE)
        selected = uvs[:,2]==i
        coords[selected] = (uvs[selected,:2]*[tile_w,tile_h]+[x+pad,y+pad])/[atlas.shape[1],atlas.shape[0]]
    ok,encoded = cv2.imencode(".jpg",atlas,[cv2.IMWRITE_JPEG_QUALITY,86])
    if not ok:
        raise ValueError("No se pudo codificar el atlas de textura.")
    return coords,encoded.tobytes()


def live_meshes(directory):
    paths = sorted(directory.glob("sector-*/sector.obj"), key=lambda p: int(p.parent.name.split("-")[-1]))
    if not paths:
        raise ValueError("No se encontraron sectores.")
    for path in paths:
        xyz, uv, faces, sources = read_mesh(path)
        coords, jpeg = texture_atlas(sources, uv)
        yield path.parent.name, xyz, coords, faces, jpeg


def pack(directory, output):
    write_glb(live_meshes(directory), output)


def write_glb(meshes, output):
    """Stream (name, glTF XYZ, top-origin UV, triangle indices, JPEG) into one GLB."""
    g = dict(asset={"version":"2.0","generator":"ATLAS"},scene=0,scenes=[{"nodes":[]}],
             nodes=[],meshes=[],buffers=[],bufferViews=[],accessors=[],images=[],textures=[],materials=[])
    with tempfile.TemporaryFile() as binary:
        def buffer(data):
            binary.write(bytes((-binary.tell())%4))
            g["bufferViews"].append(dict(buffer=0,byteOffset=binary.tell(),byteLength=len(data)))
            binary.write(data)
            return len(g["bufferViews"])-1

        def accessor(array,component,kind,**properties):
            g["accessors"].append(dict(bufferView=buffer(array.tobytes()),componentType=component,
                                       count=len(array),type=kind,**properties))
            return len(g["accessors"])-1

        triangles = 0
        for index, (name, xyz, coords, faces, jpeg) in enumerate(meshes):
            p = accessor(xyz,5126,"VEC3",min=xyz.min(0).tolist(),max=xyz.max(0).tolist())
            t = accessor(coords,5126,"VEC2")
            f = accessor(faces.ravel(),5125,"SCALAR")
            g["images"].append(dict(bufferView=buffer(jpeg),mimeType="image/jpeg"))
            g["textures"].append(dict(source=index))
            g["materials"].append(dict(doubleSided=True,pbrMetallicRoughness=dict(
                baseColorTexture=dict(index=index),metallicFactor=0,roughnessFactor=1)))
            g["meshes"].append(dict(primitives=[dict(attributes=dict(POSITION=p,TEXCOORD_0=t),indices=f,material=index)]))
            g["nodes"].append(dict(mesh=index,name=name))
            g["scenes"][0]["nodes"].append(index)
            triangles += len(faces)
        if triangles == 0:
            raise ValueError("No se encontraron triángulos.")
        binary.write(bytes((-binary.tell())%4))
        size=binary.tell()
        g["buffers"].append(dict(byteLength=size))
        header=json.dumps(g,separators=(",",":")).encode()
        header+=b" "*((-len(header))%4)
        binary.seek(0)
        with output.open("xb") as dest:
            dest.write(struct.pack("<4sIIII",b"glTF",2,28+len(header)+size,len(header),0x4e4f534a))
            dest.write(header)
            dest.write(struct.pack("<II",size,0x004e4942))
            while chunk:=binary.read(1024*1024):
                dest.write(chunk)
    print(f"{output}: {len(g['nodes'])} mallas, {triangles} triángulos")


def pack_obj(directory, output):
    """One Z-up OBJ with relative materials and compact sector textures for CAD interchange."""
    write_obj_zip(live_meshes(directory), output)


def write_obj_zip(meshes, output):
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        tmp = Path(tmp)
        offset = 1
        with (tmp/"recorrido.obj").open("w") as obj, (tmp/"recorrido.mtl").open("w") as mtl:
            obj.write("# ATLAS, metres, local odometry, Z up\nmtllib recorrido.mtl\n")
            for name, xyz, tex, faces, jpeg in meshes:
                (tmp/(name+".jpg")).write_bytes(jpeg)
                mtl.write(f"newmtl {name}\nKd 1 1 1\nmap_Kd {name}.jpg\n")
                obj.write(f"o {name}\nusemtl {name}\n")
                positions = np.column_stack([xyz[:,0],-xyz[:,2],xyz[:,1]])
                np.savetxt(obj,positions,fmt="v %.6f %.6f %.6f")
                obj_uv = np.column_stack([tex[:,0], 1-tex[:,1]])
                np.savetxt(obj,obj_uv,fmt="vt %.7f %.7f")
                np.savetxt(obj,np.repeat(faces+offset,2,axis=1),fmt="f %d/%d %d/%d %d/%d")
                offset += len(xyz)
        with zipfile.ZipFile(output,"x",compression=zipfile.ZIP_DEFLATED) as package:
            for path in tmp.iterdir():
                package.write(path,path.name)


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory",type=Path)
    parser.add_argument("new_glb",type=Path)
    parser.add_argument("--obj-zip",type=Path,help="Paquete OBJ/MTL en metros con texturas relativas.")
    args=parser.parse_args()
    pack(args.directory,args.new_glb)
    if args.obj_zip:
        pack_obj(args.directory,args.obj_zip)
