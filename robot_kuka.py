# -*- coding: utf-8 -*-
"""Кинематика KUKA LBR iisy 8 R930: таблица ДХ, прямая задача, матрица Якоби, обратная задача.

Отсчёт углов (таблица ДХ):
  q1 = 0  - рука смотрит вдоль +X0;      q2 - угол плеча над горизонтом (90° = плечо вертикально вверх);
  q3 = 90° - рука выпрямлена (предплечье продолжает плечо);   q5 = 0 - кисть вытянута вдоль предплечья.
"""
import numpy as np

# размеры, м
D1 = 0.300      # высота плечевого сочленения
A2 = 0.385      # плечо
D4 = 0.367      # предплечье (до центра кисти)
D6 = 0.178      # от центра кисти до фланца
TOOL = 0.100    # инструмент (маркер) на фланце
R_MAX = 0.930   # паспортная досягаемость: A2 + D4 + D6

#               d    a    alpha      (theta_i = q_i)
DH = np.array([[D1, 0.0,  np.pi/2],
               [0., A2,   0.0],
               [0., 0.0,  np.pi/2],
               [D4, 0.0, -np.pi/2],
               [0., 0.0,  np.pi/2],
               [D6, 0.0,  0.0]])

# связь с углами из паспорта KUKA: q = SIGN*A + OFFSET
SIGN = np.array([-1, -1, -1, -1, -1, -1])
OFFSET = np.radians([0, 0, 90, 0, 0, 0])

# паспортные пределы осей A1..A6 (градусы) и скоростей (градусы/с)
A_LIM = np.array([[-185, 185], [-230, 50], [-150, 150], [-180, 180], [-110, 110], [-220, 220]])
QD_MAX = np.radians([200, 200, 200, 230, 260, 380])
Q_LIM = np.sort(SIGN[:, None] * np.radians(A_LIM) + OFFSET[:, None], axis=1)


def dh_matrix(theta, d, a, alpha):
    """Матрица перехода A_i = Rot(z,theta) Trans(z,d) Trans(x,a) Rot(x,alpha)."""
    c, s, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    return np.array([[c, -s*ca,  s*sa, a*c],
                     [s,  c*ca, -c*sa, a*s],
                     [0,    sa,    ca,   d],
                     [0,     0,     0,   1]])


def frames(q):
    """Системы координат T_0, T_1, ..., T_6 и T_tool относительно основания."""
    T = [np.eye(4)]
    for qi, (d, a, alpha) in zip(q, DH):
        T.append(T[-1] @ dh_matrix(qi, d, a, alpha))
    T.append(T[-1] @ dh_matrix(0, TOOL, 0, 0))
    return T


def forward(q):
    """Прямая задача: матрица 4x4 конца инструмента."""
    return frames(q)[-1]


def jacobian(q):
    """Матрица Якоби 6x6. Столбец i: [z x (p - o); z], где z, o - ось и начало системы i-1."""
    T = frames(q)
    p = T[-1][:3, 3]
    J = np.zeros((6, 6))
    for i in range(6):
        z, o = T[i][:3, 2], T[i][:3, 3]
        J[:3, i] = np.cross(z, p - o)
        J[3:, i] = z
    return J


def inverse(T_goal):
    """Обратная задача, аналитически (оси 4, 5, 6 пересекаются в центре кисти).
    Возвращает словарь {(рука, локоть, кисть): q}, до 8 решений, без проверки пределов."""
    R, p = T_goal[:3, :3], T_goal[:3, 3]
    w = p - (D6 + TOOL) * R[:, 2]                       # 1. центр кисти
    out = {}
    for arm in (1, -1):                                 # 2. поворот основания
        q1 = np.arctan2(arm * w[1], arm * w[0])
        r, h = arm * np.hypot(w[0], w[1]), w[2] - D1
        cb = (r*r + h*h - A2*A2 - D4*D4) / (2*A2*D4)     # 3. теорема косинусов
        if abs(cb) > 1:
            continue                                    #    кисть вне досягаемости
        for elbow in (1, -1):
            b = -elbow * np.arccos(cb)                  #    elbow=+1: локоть сверху (при arm=+1)
            q2 = np.arctan2(h, r) - np.arctan2(D4*np.sin(b), A2 + D4*np.cos(b))
            q3 = b + np.pi/2
            T = np.eye(4)
            for qi, (d, a, al) in zip((q1, q2, q3), DH[:3]):
                T = T @ dh_matrix(qi, d, a, al)
            M = T[:3, :3].T @ R                         # 4. ориентация кисти: M = Rz(q4) Ry(q5) Rz(q6)
            for wrist in (1, -1):
                q5 = wrist * np.arccos(np.clip(M[2, 2], -1, 1))
                q4 = np.arctan2(wrist * M[1, 2], wrist * M[0, 2])
                q6 = np.arctan2(wrist * M[2, 1], -wrist * M[2, 0])
                out[(arm, elbow, wrist)] = np.array([q1, q2, q3, q4, q5, q6])
    return out


def nearest(q, q_prev):
    """Тот же угол с точностью до 360°, ближайший к q_prev: убирает скачки на 360°."""
    return q_prev + (q - q_prev + np.pi) % (2*np.pi) - np.pi


def in_limits(q):
    return (q >= Q_LIM[:, 0] - 1e-9) & (q <= Q_LIM[:, 1] + 1e-9)


def wrap_into_limits(q):
    """Подобрать для каждого угла оборот, попадающий в пределы (если такой есть)."""
    q = np.array(q, float)
    for i in range(6):
        for k in (0, -1, 1):
            if Q_LIM[i, 0] <= q[i] + 2*np.pi*k <= Q_LIM[i, 1]:
                q[i] += 2*np.pi*k
                break
    return q


def sigma_min(q):
    """Наименьшие сингулярные числа: J_v (м/рад), J_w и безразмерной J (строки v делятся на R_MAX)."""
    J = jacobian(q)
    sv = lambda M: np.linalg.svd(M, compute_uv=False)[-1]
    return sv(J[:3]), sv(J[3:]), sv(np.vstack([J[:3] / R_MAX, J[3:]]))
