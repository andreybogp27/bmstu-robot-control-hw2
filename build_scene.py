# -*- coding: utf-8 -*-
"""Сборка сцены в открытом CoppeliaSim: python build_scene.py  ->  scene_kuka_iisy8.ttt

Звенья (meshes/*.stl) сохранены в общей системе координат, в «сборочной» позе робота:
плечо вертикально, предплечье вдоль +X. В таблице ДХ это Q_REF = (0, 90°, 0, 0, 0, 0).
Сочленение i ставится на ось z системы i-1, поэтому нули и знаки углов в сцене совпадают с таблицей ДХ."""
import os
import numpy as np
import robot_kuka as rb
from circle import Circle
from trajectory import POINTS

HERE = os.path.dirname(os.path.abspath(__file__))
SCENE = os.path.join(HERE, 'scene_kuka_iisy8.ttt')
ROOT = 'KUKA_LBR_iisy8'
Q_REF = np.radians([0, 90, 0, 0, 0, 0])
STEP = 0.01                                       # шаг симуляции, с
ORANGE, GREY, DARK, WHITE = [1.0, .42, .05], [.82, .83, .85], [.2, .2, .22], [.95, .95, .93]


def read_stl(name):
    """Двоичный STL -> (вершины, индексы) с объединением одинаковых вершин."""
    raw = open(os.path.join(HERE, 'meshes', name + '.stl'), 'rb').read()
    n = int.from_bytes(raw[80:84], 'little')
    rec = np.frombuffer(raw, dtype=np.dtype([('f', '<f4', (12,)), ('a', '<u2')]), count=n, offset=84)
    v, idx = np.unique(rec['f'][:, 3:].reshape(-1, 3), axis=0, return_inverse=True)
    return v.astype(float), idx.reshape(-1)


def ring_mesh(c, tube=0.0015, n=120, m=8):
    """Тонкое кольцо по заданной окружности."""
    f, g = np.meshgrid(np.arange(n)*2*np.pi/n, np.arange(m)*2*np.pi/m, indexing='ij')
    rad = (c.point(f.ravel()) - c.C) / c.rho
    v = c.C + (c.rho + tube*np.cos(g.ravel()))[:, None]*rad + (tube*np.sin(g.ravel()))[:, None]*c.n
    idx = []
    for i in range(n):
        for j in range(m):
            a, b, d, e = i*m+j, ((i+1) % n)*m+j, ((i+1) % n)*m+(j+1) % m, i*m+(j+1) % m
            idx += [a, b, d, a, d, e]
    return v, np.array(idx)


def pose(T):
    """Матрица 4x4 -> [x, y, z, qx, qy, qz, qw]."""
    from scipy.spatial.transform import Rotation
    return [float(x) for x in np.r_[T[:3, 3], Rotation.from_matrix(T[:3, :3]).as_quat()]]


def shift(p):
    T = np.eye(4); T[:3, 3] = p
    return T


def look_at(eye, target):
    """Поза камеры: z - вперёд, y - вверх."""
    z = np.subtract(target, eye); z = z / np.linalg.norm(z)
    x = np.cross([0, 0, 1], z); x /= np.linalg.norm(x)
    T = np.eye(4); T[:3, :3] = np.column_stack([x, np.cross(z, x), z]); T[:3, 3] = eye
    return T


def connect():
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient
    return RemoteAPIClient().require('sim')


def build(sim):
    if sim.getSimulationState() != sim.simulation_stopped:
        raise SystemExit('Остановите симуляцию и запустите скрипт ещё раз.')
    for alias in (ROOT, 'Work', 'Camera'):                         # убрать результат прошлого запуска
        h = sim.getObject('/' + alias, {'noError': True})
        if h >= 0:
            sim.removeObjects(sim.getObjectsInTree(h))

    def finish(h, name, color, parent=-1):
        sim.setObjectAlias(h, name)
        sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, color)
        sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
        sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 0)
        if parent >= 0:
            sim.setObjectParent(h, parent, True)
        return h

    def mesh(v, idx, name, color, parent=-1):
        h = sim.createShape(0, 0.5, [float(x) for x in np.ravel(v)], [int(i) for i in idx])
        return finish(h, name, color, parent)

    def primitive(kind, size, T, name, color, parent=-1):
        h = sim.createPrimitiveShape(kind, [float(s) for s in size], 0)
        sim.setObjectPose(h, pose(T))
        return finish(h, name, color, parent)

    # --- робот
    root = sim.createDummy(0.02)
    sim.setObjectAlias(root, ROOT)
    parent = root
    mesh(*read_stl('base_link'), 'base', DARK, root)
    T = rb.frames(Q_REF)
    for i in range(6):
        j = sim.createJoint(sim.joint_revolute, sim.jointmode_kinematic, 0, [0.12, 0.02])
        sim.setObjectAlias(j, 'joint%d' % (i + 1))
        lo, hi = rb.Q_LIM[i]
        sim.setJointInterval(j, False, [float(lo), float(hi - lo)])
        sim.setObjectPose(j, pose(T[i]))                           # ось z сочленения = ось z_{i-1}
        sim.setObjectParent(j, parent, True)
        sim.setJointPosition(j, float(Q_REF[i]))
        parent = j
        mesh(*read_stl('link_%d' % (i + 1)), 'link%d' % (i + 1), ORANGE if i in (1, 3) else GREY, j)

    # --- инструмент (маркер) и характерная точка
    primitive(sim.primitiveshape_cylinder, [.018, .018, rb.TOOL - .02], T[6] @ shift([0, 0, (rb.TOOL - .02)/2]), 'marker', DARK, parent)
    primitive(sim.primitiveshape_cone, [.018, .018, .02], T[6] @ shift([0, 0, rb.TOOL - .01]), 'marker_tip', ORANGE, parent)
    tip = sim.createDummy(0.01)
    sim.setObjectAlias(tip, 'tip')
    sim.setObjectPose(tip, pose(T[7]))
    sim.setObjectParent(tip, parent, True)

    # --- стол с заданной окружностью и точками P1, P2, P3
    c = Circle(*POINTS)
    work = sim.createDummy(0.01)
    sim.setObjectAlias(work, 'Work')
    z = c.C[2] - 0.002
    primitive(sim.primitiveshape_cylinder, [.41, .41, .02], shift([c.C[0], 0, z - .01]), 'plate', WHITE, work)   # круглый: угол прямоугольного задевало плечо
    primitive(sim.primitiveshape_cylinder, [.16, .16, z - .02], shift([c.C[0] + .05, 0, (z - .02)/2]), 'stand', GREY, work)
    mesh(*ring_mesh(c), 'circle', [.15, .49, .88], work)
    for k, P in enumerate(POINTS):
        primitive(sim.primitiveshape_spheroid, [.012]*3, shift(P), 'P%d' % (k + 1), [.93, .27, .28], work)

    # --- камера для записи видео
    cam = sim.createVisionSensor(1 + 2 + 4, [1280, 720, 0, 0],
                                 [.05, 12., float(np.radians(50)), .05, 0., 0., .9, .92, .95, 0., 0.])
    sim.setObjectAlias(cam, 'Camera')
    sim.setObjectPose(cam, pose(look_at([1.35, -1.25, 1.05], [.22, 0, .40])))

    sim.setFloatParam(sim.floatparam_simulation_time_step, STEP)
    return root


def save_scene(sim, path):
    """Сохранить сцену. Если симулятор не понял путь (русские буквы), получить её содержимое и записать из Python."""
    if os.path.exists(path):
        os.remove(path)
    try:
        sim.saveScene(path)
    except Exception as e:
        print('Сохранение по пути не удалось (%s), пишу файл из Python' % e)
    if not os.path.exists(path):
        data = sim.saveScene()
        with open(path, 'wb') as f:
            f.write(bytes(data))


if __name__ == '__main__':
    sim = connect()
    build(sim)
    save_scene(sim, SCENE)
    print('Сцена собрана и сохранена:', SCENE)
