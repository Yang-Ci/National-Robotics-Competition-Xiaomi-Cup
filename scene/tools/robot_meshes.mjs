// Convert the same assembled visual used in the web inspector to MuJoCo's
// binary MSH format. Positions and normals are relative to the joint frame.
import { build } from "esbuild";
import { chromium } from "playwright";
import { resolve } from "node:path";
import { writeFileSync } from "node:fs";
import { zipSync } from "three/addons/libs/fflate.module.js";
const main = String.raw`
import { robot } from "./robot.js";
import { T } from "./kit.js";
import { mergeVertices } from "three/addons/utils/BufferGeometryUtils.js";
import { MeshoptSimplifier as M } from "meshoptimizer";
async function assemble(){
  await M.ready;
  const {body,bin,balls}=robot();
  body.updateWorldMatrix(true,true);
  const items=new Map();
  function visit(node,link,part){
    if(node===bin){link=bin;part="cargo";}
    if(node===balls){link=bin;part="payload";}
    if(node.name.endsWith("_joint")){
      if(/^(FR|RL|RR)/.test(node.name)&&node.name.endsWith("knee_joint"))return;
      if(/^(RL|RR)/.test(node.name)&&node.name.endsWith("hip_joint"))return;
      link=node;part=node.name.slice(0,-6);
    }
    if(node.isMesh){
      const Mtx=link.matrixWorld.clone().invert().multiply(node.matrixWorld);
      const mat=node.material;
      const g=node.geometry.clone();
      g.deleteAttribute("uv");
      g.applyMatrix4(Mtx);
      const groups=Array.isArray(mat)?g.groups:[{start:0,count:g.index?g.index.count:g.attributes.position.count}];
      for(const group of groups){
        const surface=mat[group.materialIndex]||mat;
        if(surface.transparent)continue;
        let color=surface.color.getHexString();
        // Different paint codes with the same finish share a native mesh.
        if(part.startsWith("body")){
          if(node.name==="Smoked wraparound visor")color="0b0d13";
          if(node.name==="Satin ear")color="50525b";
          if(node.name==="back-cover-1")color="454951";
        }
        if(node.name.includes("lamp")||node.name==="Diffuser")color="159dff";
        const name=part+"_"+color;
        if(!items.has(name))items.set(name,{part,color,pos:[],dir:[]});
        const item=items.get(name);
        const a=g.attributes.position,b=g.attributes.normal;
        for(let k=group.start;k<group.start+group.count;k++){
          const i=g.index?g.index.getX(k):k;
          item.pos.push(a.getX(i),-a.getZ(i),a.getY(i));
          item.dir.push(b.getX(i),-b.getZ(i),b.getY(i));
        }
      }
    }
    node.children.forEach(child=>visit(child,link,part));
  }
  visit(body,body,"body");
  const list={};
  for (const [name,{part,color,pos,dir}] of items){
    if(pos.length<27)continue;
    const base=new T.BufferGeometry();
    base.setAttribute("position",new T.Float32BufferAttribute(pos,3));
    base.setAttribute("normal",new T.Float32BufferAttribute(dir,3));
    const g=mergeVertices(base,.000001);
    const p=g.attributes.position.array, n=g.attributes.normal.array;
    const tri=Uint32Array.from(g.index.array);
    const factor=part==="payload"?.22:part==="cargo"?.29:part==="body"?.48:.56;
    const [faces]=tri.length>900?M.simplifyWithAttributes(tri,p,3,n,3,[.001,.001,.001],null,3*Math.floor(tri.length/3*factor),.00028,["ErrorAbsolute","Prune"]):[tri];
    if(faces.length<12)continue;
    const [remap,count]=M.compactMesh(faces);
    const data=new ArrayBuffer(16+24*count+faces.byteLength);
    new Int32Array(data,0,4).set([count,count,0,faces.length/3]);
    const verts=new Float32Array(data,16,3*count),ns=new Float32Array(data,16+12*count,3*count);
    for(let i=0;i<remap.length;i++){
      const j=remap[i];
      if(j>=count)continue;
      for(let k=0;k<3;k++){
        verts[j*3+k]=p[i*3+k];
        ns[j*3+k]=n[i*3+k];
      }
    }
    new Int32Array(data,16+24*count).set(faces);
    let binary="";
    const bytes=new Uint8Array(data);
    for(let k=0;k<bytes.length;k+=16384)binary+=String.fromCharCode(...bytes.subarray(k,k+16384));
    list[name]={part,color,faces:faces.length/3,asset:btoa(binary)};
  }
  return list;
}
window.assemble=assemble;
`;
const code = (
  await build({
    stdin: { contents: main, resolveDir: resolve("src") },
    bundle: true,
    loader: { ".bin": "binary" },
    write: false,
    format: "iife",
  })
).outputFiles[0].text;
const browser = await chromium.launch({
  executablePath: process.env.CHROME_PATH || undefined,
});
try {
  const page = await browser.newPage();
  await page.addScriptTag({ content: code });
  const data = await page.evaluate(() => window.assemble());
  const files = {};
  let faces = 0;
  for (const [name, info] of Object.entries(data)) {
    files[name + ".msh"] = new Uint8Array(Buffer.from(info.asset, "base64"));
    faces += info.faces;
    delete info.asset;
  }
  files["manifest.json"] = new TextEncoder().encode(JSON.stringify(data));
  const blob = zipSync(files, { level: 7 });
  writeFileSync("assets/cyberdog2/mujoco.zip", blob);
  console.log(
    Object.keys(data).length,
    "parts",
    faces,
    "faces",
    blob.length,
    "bytes",
  );
} finally {
  await browser.close();
}
