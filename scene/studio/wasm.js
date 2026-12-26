// MuJoCo and CPython have separate WASM memories. A bounded numeric snapshot
// crosses the bridge once per servo update, never a live pointer to either heap.
export function bindings(mj) {
  const { mjtObj: obj } = mj;
  function names(m, type, count) {
    return Array.from(
      { length: count },
      (_, i) => mj.mj_id2name(m, type.value, i) || "",
    );
  }
  class Model {
    constructor(xml) {
      const m = (this.m = mj.MjModel.from_xml_string(xml));
      this.states = new Set();
      this.force = new mj.DoubleBuffer(6);
      this.normal = new mj.DoubleBuffer(3);
      this.hit = new mj.IntBuffer(1);
      this.bias = new mj.DoubleBuffer(m.nv);
      const opt = m.opt;
      this.info = JSON.stringify({
        timestep: opt.timestep,
        geom: names(m, obj.mjOBJ_GEOM, m.ngeom),
        site: names(m, obj.mjOBJ_SITE, m.nsite),
        camera: names(m, obj.mjOBJ_CAMERA, m.ncam),
        body: names(m, obj.mjOBJ_BODY, m.nbody),
        sizes: Array.from(m.geom_size),
      });
      opt.delete();
    }
    data() {
      const d = new Data(this);
      this.states.add(d);
      return d;
    }
    mass() {
      return mj.mj_getTotalmass(this.m);
    }
    payload(id, kg, height, ix, iy, iz) {
      const m = this.m;
      m.body_mass[id] = kg;
      m.body_ipos[3 * id + 2] = height;
      m.body_inertia.set([ix, iy, iz], id * 3);
      const scratch = new mj.MjData(m);
      try {
        mj.mj_setConst(m, scratch);
      } finally {
        scratch.delete();
      }
    }
    close() {
      for (const state of this.states) state.close();
      for (const h of [this.force, this.normal, this.hit, this.bias, this.m])
        h.delete();
    }
  }
  class Data {
    constructor(owner) {
      this.owner = owner;
      this.d = new mj.MjData(owner.m);
      this.fields = null;
    }
    close() {
      if (this.owner.states.delete(this)) this.d.delete();
    }
    // The Python caller has the authoritative array layout, in Float64 slots.
    layout(nameList) {
      this.fields = JSON.parse(nameList);
      for (const [key, offset, size] of this.fields)
        if (this.d[key].length !== size)
          throw Error("Unexpected MuJoCo field size: " + key);
    }
    solve(op, buffer, steps) {
      const block = buffer.getBuffer("f64");
      try {
        const a = block.data;
        const m = this.owner.m,
          d = this.d;
        if (op === 1) {
          // Motors are the only applied forces. Never replay or prescribe body poses.
          d.ctrl.set(a.subarray(37, 49));
          for (let k = 0; k < steps; k++) mj.mj_step(m, d);
        } else if (op === 2) {
          // Encoder / IMU kinematics run on a *separate* MjData.
          d.qpos.set(a.subarray(0, 19));
          d.qvel.set(a.subarray(19, 37));
          mj.mj_kinematics(m, d);
          mj.mj_comPos(m, d);
          mj.mj_comVel(m, d);
          mj.mj_rne(m, d, 0, this.owner.bias);
          d.qfrc_bias.set(this.owner.bias.GetView());
        } else {
          if (!this.initialized) {
            d.qpos.set(a.subarray(0, 19));
            this.initialized = true;
          }
          mj.mj_forward(m, d);
        }
        for (const [name, offset] of this.fields) a.set(d[name], offset);
        return d.time;
      } finally {
        block.release();
      }
    }
    contacts() {
      const rows = [],
        { m, force } = this.owner,
        d = this.d;
      const contacts = d.contact;
      try {
        for (let i = 0; i < d.ncon; i++) {
          const ct = contacts.get(i);
          try {
            mj.mj_contactForce(m, d, i, force);
            rows.push([ct.geom1, ct.geom2, ...force.GetView(), ...ct.pos]);
          } finally {
            ct.delete();
          }
        }
      } finally {
        contacts.delete();
      }
      return JSON.stringify(rows);
    }
    range(x, y, z, dx, dy, dz) {
      const { m, hit, normal } = this.owner;
      const dist = mj.mj_ray(
        m,
        this.d,
        [x, y, z],
        [dx, dy, dz],
        [1, 0, 0, 0, 0, 0],
        1,
        -1,
        hit,
        normal,
      );
      return dist;
    }
  }
  return { version: mj.mj_versionString(), compile: (xml) => new Model(xml) };
}
