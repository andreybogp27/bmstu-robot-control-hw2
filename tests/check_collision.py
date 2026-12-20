# -*- coding: utf-8 -*-
"""Проверка столкновений по сеткам звеньев (нужны trimesh и python-fcl): python tests/check_collision.py"""
import os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import trimesh
import robot_kuka as rb
from build_scene import Q_REF, read_stl
from trajectory import HERE, POINTS
from circle import Circle

c = Circle(*POINTS)
inv = [np.linalg.inv(T) for T in rb.frames(Q_REF)]
names = ['base_link'] + ['link_%d' % i for i in range(1, 7)]
M = []
for n in names:
    v, f = read_stl(n); M.append(trimesh.Trimesh(v, f.reshape(-1, 3), process=False))
pen = trimesh.creation.cylinder(radius=.009, height=rb.TOOL - .02)
pen.apply_translation([0, 0, (rb.TOOL - .02)/2]); pen.apply_transform(rb.frames(Q_REF)[6]); M.append(pen); names.append('marker')
z = c.C[2] - .002
plate = trimesh.creation.cylinder(radius=.205, height=.02, sections=64); plate.apply_translation([c.C[0], 0, z - .01])
stand = trimesh.creation.cylinder(radius=.08, height=z - .02); stand.apply_translation([c.C[0] + .05, 0, (z - .02)/2])
man = trimesh.collision.CollisionManager()
for n, m in zip(names, M): man.add_object(n, m)
for n, m in (('plate', plate), ('stand', stand)): man.add_object(n, m)
allowed = {frozenset(p) for p in zip(names, names[1:])} | {frozenset(('plate', 'stand'))}
Q = np.loadtxt(os.path.join(HERE, 'trajectory.csv'), delimiter=',', skiprows=1)[::20, 1:7]
lam = np.linspace(0, 1, 40)[:, None]
Q = np.vstack([Q_REF + lam*(Q[0] - Q_REF), Q])                     # подвод + обход
hits = set()
for q in Q:
    T = rb.frames(q)
    for i, n in enumerate(names):
        k = min(i, 6); man.set_transform(n, T[k] @ inv[k])
    _, pairs = man.in_collision_internal(return_names=True)
    hits |= {frozenset(p) for p in pairs} - allowed
# зазор между телами, которые не соседствуют
print('Поз проверено: %d. Столкновения: %s' % (len(Q), [tuple(h) for h in hits] or 'нет'))
