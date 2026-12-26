"""Thin typed bridge to @mujoco/mujoco in the worker, with independent MjData objects."""

import json
from types import SimpleNamespace
from xml.etree import ElementTree as ET

import numpy as np
from js import cupEngine
from physics.robot import cargo_inertia, value

__version__ = str(cupEngine.version)
with open("plant.xml", encoding="utf8") as stream:
    XML = stream.read()
with open("field.json", encoding="utf8") as stream:
    MOVERS = json.load(stream)["movers"]


class BrowserModel:
    def __init__(self, problem, loaded):
        scene = ET.fromstring(XML)
        for g in scene.find("worldbody").findall("geom"):
            key = MOVERS.get(g.get("name"))
            if key:
                _, y, z = g.get("pos").split()
                g.set("pos", f"{-3 - getattr(problem, key)} {y} {z}")
        mass, height, tensor = cargo_inertia(loaded)
        payload = scene.find(".//body[@name='cargo']/inertial")
        payload.set("pos", value((0, 0, height)))
        payload.set("mass", value(mass))
        payload.set("diaginertia", value(tensor))
        self.native = cupEngine.compile(ET.tostring(scene, encoding="unicode"))
        info = json.loads(self.native.info)
        self.opt = SimpleNamespace(timestep=info["timestep"])
        self.entries = {}
        for key in ("camera", "body", "site", "geom"):
            objects = [SimpleNamespace(id=i, name=n) for i, n in enumerate(info[key])]
            self.entries[key] = objects
        for obj, size in zip(self.entries["geom"], np.array(info["sizes"]).reshape(-1, 3)):
            obj.size = size

    def _object(self, kind, name):
        seq = self.entries[kind]
        if isinstance(name, str):
            return next(x for x in seq if x.name == name)
        return seq[name]

    def body(self, name):
        return self._object("body", name)

    def camera(self, name):
        return self._object("camera", name)

    def geom(self, name):
        return self._object("geom", name)

    def site(self, name):
        return self._object("site", name)


class Contacts(list):
    @property
    def geom(self):
        return [c.geom for c in self]


class MjData:
    def __init__(self, model):
        self.native = model.native.data()
        nbody, ncam, ngeom, nsite = (
            len(model.entries[k]) for k in ("body", "camera", "geom", "site")
        )
        # Input slices qpos, qvel and ctrl occupy the first 49 scalar slots.
        fields = {
            "qpos": (19,),
            "qvel": (18,),
            "ctrl": (12,),
            "qfrc_bias": (18,),
            "site_xpos": (nsite, 3),
            "xanchor": (13, 3),
            "xaxis": (13, 3),
            "sensordata": (30,),
            "xmat": (nbody, 9),
            "cam_xpos": (ncam, 3),
            "cam_xmat": (ncam, 9),
            "geom_xpos": (ngeom, 3),
            "xpos": (nbody, 3),
            "xquat": (nbody, 4),
        }
        self.storage = np.zeros(sum(int(np.prod(s)) for s in fields.values()))
        layout, offset = [], 0
        for key, shape in fields.items():
            size = int(np.prod(shape))
            setattr(self, key, self.storage[offset : offset + size].reshape(shape))
            layout.append([key, offset, size])
            offset += size
        self.native.layout(json.dumps(layout))
        self.time = 0.0
        self._contacts = None

    @property
    def contact(self):
        if self._contacts is None:
            self._contacts = Contacts(
                SimpleNamespace(geom=row[:2], force=row[2:8], pos=row[8:])
                for row in json.loads(self.native.contacts())
            )
        return self._contacts

    def solve(self, op, n=0):
        self._contacts = None
        self.time = self.native.solve(op, self.storage, n)

    def kinematics(self):
        self.solve(2)


def mj_getTotalmass(model):
    return model.native.mass()


def mj_forward(model, data):
    data.solve(0)


def mj_step(model, data, nstep=1):
    data.solve(1, nstep)


def mj_contactForce(model, data, index, out):
    out[:] = data.contact[index].force


def mj_ray(model, data, point, direction, group, static, ignored, hit):
    return data.native.range(*point, *direction)
