# -*- coding: utf-8 -*-
"""Имитация API CoppeliaSim (только геометрия). Проверяет логику build_scene.py и run_sim.py БЕЗ симулятора.
Результаты этой имитации - не результаты моделирования, в отчёт они не идут.
Запуск: python tests/fake_sim.py [папка]"""
import os, sys, tempfile
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))


def mat(p):
    T = np.eye(4); T[:3, :3] = Rotation.from_quat(p[3:]).as_matrix(); T[:3, 3] = p[:3]
    return T


class FakeSim:
    simulation_stopped = 0
    handle_world = -1

    def __init__(self):
        self.o, self.t, self.dt = [], 0., .05

    def __getattr__(self, name):                                   # константы и «пустые» команды
        if name.isidentifier() and '_' in name:
            return name
        if name in ('setShapeColor', 'setObjectInt32Param', 'setStepping', 'startSimulation', 'stopSimulation',
                    'addDrawingObject', 'addDrawingObjectItem', 'handleVisionSensor', 'saveScene'):
            return lambda *a, **k: 0
        raise AttributeError(name)

    def _new(self, **k):
        self.o.append(dict(L=np.eye(4), parent=-1, q=0., alias='', kind='', lim=None, **k)); return len(self.o) - 1

    def _out(self, h):                                             # поза, от которой отсчитываются дети
        if h < 0: return np.eye(4)
        T = self.world(h); o = self.o[h]
        if o['kind'] == 'joint':
            c, s = np.cos(o['q']), np.sin(o['q']); R = np.eye(4); R[:2, :2] = [[c, -s], [s, c]]; T = T @ R
        return T

    def world(self, h): return self._out(self.o[h]['parent']) @ self.o[h]['L']
    def getSimulationState(self): return 0
    def createDummy(self, size): return self._new()
    def createVisionSensor(self, o, i, f): return self._new()
    def createPrimitiveShape(self, kind, size, o): return self._new(prim=(kind, size))

    def createShape(self, o, ang, v, idx):
        assert len(v) % 3 == 0 and max(idx) < len(v)//3
        return self._new(mesh=(np.reshape(v, (-1, 3)), np.reshape(idx, (-1, 3))))

    def createJoint(self, *a):
        h = self._new(); self.o[h]['kind'] = 'joint'; return h

    def setObjectAlias(self, h, a): self.o[h]['alias'] = a
    def setJointInterval(self, h, cyc, i): self.o[h]['lim'] = i
    def setObjectPose(self, h, p): self.o[h]['L'] = np.linalg.inv(self._out(self.o[h]['parent'])) @ mat(p)

    def setObjectParent(self, h, p, keep):
        W = self.world(h); self.o[h]['parent'] = p; self.o[h]['L'] = np.linalg.inv(self._out(p)) @ W

    def setJointPosition(self, h, v):
        lo, r = self.o[h]['lim']; assert lo - 1e-6 <= v <= lo + r + 1e-6, 'предел %s: %.2f' % (self.o[h]['alias'], v)
        self.o[h]['q'] = v

    def getJointPosition(self, h): return self.o[h]['q']
    def getObjectPosition(self, h): return self.world(h)[:3, 3].tolist()

    def getObject(self, path, opt=None):
        p = -1
        for a in path.strip('/').split('/'):
            m = [i for i, o in enumerate(self.o) if o['alias'] == a and o['parent'] == p]
            if not m:
                if opt: return -1
                raise KeyError(path)
            p = m[0]
        return p

    def setFloatParam(self, p, v): self.dt = v
    def getSimulationTime(self): return self.t
    def step(self): self.t += self.dt


if __name__ == '__main__':
    import build_scene, run_sim, analyze
    out = sys.argv[1] if len(sys.argv) > 1 else tempfile.mkdtemp()
    s = FakeSim(); build_scene.build(s)
    run_sim.run(s, out, video=False)
    print('--- ИМИТАЦИЯ, не CoppeliaSim ---'); analyze.main(out)
