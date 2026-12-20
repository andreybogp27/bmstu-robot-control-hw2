# -*- coding: utf-8 -*-
"""Окружность через три точки, проверка её достижимости и выбор ветви обратной задачи."""
import numpy as np
import robot_kuka as rb


class Circle:
    def __init__(self, P1, P2, P3):
        P1, P2, P3 = (np.asarray(P, float) for P in (P1, P2, P3))
        a, b = P2 - P1, P3 - P1
        n = np.cross(a, b)
        # sin угла между a и b: у точек на одной прямой (и у совпавших) он равен нулю
        if np.linalg.norm(n) <= 1e-6 * np.linalg.norm(a) * np.linalg.norm(b) or not a.any() or not b.any():
            raise ValueError('точки лежат на одной прямой: окружность не определена')
        # центр: равные расстояния до трёх точек + принадлежность плоскости -> система 3x3
        M = np.array([2*a, 2*b, n])
        self.C = np.linalg.solve(M, [P2@P2 - P1@P1, P3@P3 - P1@P1, n@P1])
        self.rho = np.linalg.norm(P1 - self.C)
        self.n = n / np.linalg.norm(n)
        self.u = (P1 - self.C) / self.rho
        self.w = np.cross(self.n, self.u)
        self.P = np.array([P1, P2, P3])

    def point(self, phi):
        phi = np.asarray(phi)[..., None]
        return self.C + self.rho * (np.cos(phi)*self.u + np.sin(phi)*self.w)

    def tangent(self, phi):
        phi = np.asarray(phi)[..., None]
        return self.rho * (-np.sin(phi)*self.u + np.cos(phi)*self.w)

    def deviation(self, p):
        """Расстояние от точек p до окружности."""
        d = np.asarray(p) - self.C
        h = d @ self.n
        return np.hypot(np.linalg.norm(d - np.outer(h, self.n), axis=1) - self.rho, h)

    def tool_rotation(self):
        """Постоянная ориентация: ось z инструмента перпендикулярна плоскости и смотрит вниз
        (для вертикальной плоскости - от робота)."""
        z = -self.n if (self.n[2] > 1e-9 or (abs(self.n[2]) <= 1e-9 and self.n @ self.C < 0)) else self.n
        x = np.array([1., 0, 0]) if abs(z[0]) < 0.9 else np.array([0., 1, 0])
        x = x - (x @ z) * z
        x /= np.linalg.norm(x)
        return np.column_stack([x, np.cross(z, x), z])


def follow(circle, phi, branch, q0=None):
    """Решить обратную задачу в точках phi, оставаясь на одной ветви.
    Возвращает Q [k,6] и причину неудачи (None, если всё достижимо)."""
    T = np.eye(4); T[:3, :3] = circle.tool_rotation()
    Q = []
    for k, f in enumerate(phi):
        T[:3, 3] = circle.point(f)
        s = rb.inverse(T).get(branch)
        if s is None:
            return None, 'точка φ = %.0f° вне досягаемости' % np.degrees(f)
        q = rb.wrap_into_limits(s) if k == 0 else rb.nearest(s, Q[-1])
        if k and np.abs(q - Q[-1]).max() > 0.5:
            return None, 'скачок углов у φ = %.0f° (особая конфигурация)' % np.degrees(f)
        bad = np.where(~rb.in_limits(q))[0]
        if len(bad):
            return None, 'предел сочленения %d у φ = %.0f°' % (bad[0] + 1, np.degrees(f))
        Q.append(q)
    return np.array(Q), None


BRANCHES = [(a, e, w) for a in (1, -1) for e in (1, -1) for w in (1, -1)]


def check_circle(circle, num=181):
    """Проверка достижимости окружности решением обратной задачи во всех точках для всех 8 ветвей.
    Возвращает {ветвь: (Q или None, причина)}."""
    phi = np.linspace(0, 2*np.pi, num)
    return {b: follow(circle, phi, b) for b in BRANCHES}


def branch_name(b):
    # при повороте основания назад (b[0] = -1) верхнему положению локтя соответствует b[1] = -1
    return '%s, локоть %s, кисть %s' % ('рука вперёд' if b[0] > 0 else 'рука назад',
                                        'вверх' if b[0]*b[1] > 0 else 'вниз', '+' if b[2] > 0 else '−')
