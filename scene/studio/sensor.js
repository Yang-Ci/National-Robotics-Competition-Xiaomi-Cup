import * as T from "three";
import { createField, poseCamera } from "./field.js";

// One exposure, two WebGL attachments. The second stores optical depth in
// millimetres, never Euclidean distance or a value taken from the task recipe.
function material(name, texture) {
  return new T.ShaderMaterial({
    glslVersion: T.GLSL3,
    uniforms: { atlas: { value: texture } },
    defines: name && name !== "amber" ? { USE_PANEL: 1 } : {},
    vertexColors: true,
    side: T.DoubleSide,
    vertexShader: `
      out vec3 paint;
      out vec2 st;
      void main(){
        paint=color; st=uv;
        gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);
        gl_Position.y=-gl_Position.y;
      }`,
    fragmentShader: `
      uniform sampler2D atlas;
      in vec3 paint;
      in vec2 st;
      layout(location=0) out vec4 rgba;
      layout(location=1) out vec4 depth;
      void main(){
        #ifdef USE_PANEL
        rgba=texture(atlas,st);
        #else
        rgba=vec4(paint,1.);
        #endif
        float mm=clamp(floor(1000./gl_FragCoord.w+0.5),0.,65535.);
        depth=vec4(mod(mm,256.),floor(mm/256.),0.,255.)/255.;
      }`,
  });
}
export async function camera(files, api) {
  const arena = await createField(files, material, true);
  const { optics } = arena.info;
  const [width, height] = optics.size;
  const canvas = new OffscreenCanvas(width, height);
  const renderer = new T.WebGLRenderer({
    canvas,
    alpha: false,
    preserveDrawingBuffer: false,
  });
  const world = new T.Scene();
  world.add(arena.root);
  const lens = new T.PerspectiveCamera();
  const target = new T.WebGLRenderTarget(width, height, {
    count: 2,
    depthBuffer: true,
  });
  renderer.setRenderTarget(target);
  renderer.setClearColor(0x9fb3c5);
  const color = new Uint8Array(width * height * 4),
    range = new Uint8Array(color.length);
  api.expose = (state, cam, bgr, meters) => {
    const p = state.d.cam_xpos.subarray(cam * 3, cam * 3 + 3),
      q = state.d.cam_xmat.subarray(cam * 9, cam * 9 + 9);
    poseCamera(lens, p, q, optics);
    renderer.render(world, lens);
    renderer.readRenderTargetPixels(target, 0, 0, width, height, color, 0, 0);
    renderer.readRenderTargetPixels(target, 0, 0, width, height, range, 0, 1);
    const image = bgr.getBuffer("u8"),
      depth = meters.getBuffer("f32");
    try {
      for (let i = 0, d = 0, k = 0; i < color.length; i += 4) {
        image.data[d++] = color[i + 2];
        image.data[d++] = color[i + 1];
        image.data[d++] = color[i];
        depth.data[k++] = (range[i] + range[i + 1] * 256) * 0.001;
      }
    } finally {
      image.release();
      depth.release();
    }
  };
  let preview = null;
  api.preview = (source) => {
    const raw = source.getBuffer("u8");
    const rgba = (preview = new Uint8ClampedArray(width * height * 4));
    try {
      const img = raw.data;
      for (let i = 0, p = 0; i < rgba.length; i += 4, p += 3) {
        rgba[i] = img[p + 2];
        rgba[i + 1] = img[p + 1];
        rgba[i + 2] = img[p];
        rgba[i + 3] = 255;
      }
    } finally {
      raw.release();
    }
  };
  return {
    setup: arena.setup,
    take: () => {
      const value = preview;
      preview = null;
      return value;
    },
  };
}
