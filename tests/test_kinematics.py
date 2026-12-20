# -*- coding: utf-8 -*-
"""Проверки кинематики: python tests/test_kinematics.py"""
import os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import robot_kuka as rb

rng = np.random.default_rng(0)
Q = rng.uniform(rb.Q_LIM[:, 0], rb.Q_LIM[:, 1], (500, 6))


def rot(rpy):
    (a, b, c) = rpy
    Rx = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    Ry = np.array([[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]])
    Rz = np.array([[np.cos(c), -np.sin(c), 0], [np.sin(c), np.cos(c), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


# независимая модель: сочленения из URDF (github.com/kroshu/kuka_robot_descriptions), углы как в паспорте KUKA
h = np.pi/2
URDF = [((0, 0, .1845), (np.pi, 0, 0)), ((0, .1011, -.1155), (h, 0, 0)), ((.385, 0, .0237), (0, 0, 0)),
        ((.1139, 0, .0774), (h, 0, -h)), ((0, .0507, -.2531), (0, h, h)), ((.0837, 0, -.0507), (h, 0, -h))]


def urdf_flange(A):
    T = np.eye(4)
    for (xyz, rpy), ang in zip(URDF, A):
        S = np.eye(4); S[:3, :3] = rot(rpy) @ rot((0, 0, ang)); S[:3, 3] = xyz
        T = T @ S
    F = np.eye(4); F[:3, :3] = rot((np.pi, 0, np.pi)); F[:3, 3] = (0, 0, -.0943)
    return T @ F


err = {'ПЗК против URDF: положение фланца, м': 0, 'ПЗК против URDF: ось инструмента': 0,
       'ОЗК -> ПЗК: все решения': 0, 'ОЗК находит исходную конфигурацию, рад': 0, 'Якобиан против численного': 0}
for q in Q:
    T6 = rb.frames(q)[6]
    U = urdf_flange(rb.SIGN * (q - rb.OFFSET))
    err['ПЗК против URDF: положение фланца, м'] = max(err['ПЗК против URDF: положение фланца, м'], np.abs(T6[:3, 3] - U[:3, 3]).max())
    err['ПЗК против URDF: ось инструмента'] = max(err['ПЗК против URDF: ось инструмента'], np.abs(T6[:3, 2] - U[:3, 2]).max())
    T = rb.forward(q); sols = rb.inverse(T)
    err['ОЗК -> ПЗК: все решения'] = max([err['ОЗК -> ПЗК: все решения']] + [np.abs(rb.forward(s) - T).max() for s in sols.values()])
    err['ОЗК находит исходную конфигурацию, рад'] = max(err['ОЗК находит исходную конфигурацию, рад'],
        min(np.abs(rb.nearest(s, q) - q).max() for s in sols.values()))
    J, Jn, e = rb.jacobian(q), np.zeros((6, 6)), 1e-6
    for i in range(6):
        dq = np.eye(6)[i] * e
        Tp, Tm = rb.forward(q + dq), rb.forward(q - dq)
        W = (Tp[:3, :3] - Tm[:3, :3]) / (2*e) @ T[:3, :3].T
        Jn[:, i] = np.r_[(Tp[:3, 3] - Tm[:3, 3]) / (2*e), W[2, 1], W[0, 2], W[1, 0]]
    err['Якобиан против численного'] = max(err['Якобиан против численного'], np.abs(J - Jn).max())
if __name__ == '__main__':
    ok = True
    for k, v in err.items():
        good = v < 1e-5; ok &= good
        print('[%s] %-42s %.1e' % ('OK' if good else 'ОШИБКА', k, v))
    print('500 случайных конфигураций:', 'все проверки пройдены' if ok else 'ЕСТЬ ОШИБКИ')
    sys.exit(not ok)
