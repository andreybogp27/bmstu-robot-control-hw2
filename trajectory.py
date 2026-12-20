# -*- coding: utf-8 -*-
"""Расчёт траектории ДЗ2 без симулятора: python trajectory.py
Результат: trajectory.csv (t, q1..q6, qd1..qd6), results.json и рисунки в папке figures."""
import json, os
import numpy as np
from scipy.interpolate import CubicSpline
import robot_kuka as rb
from circle import Circle, check_circle, follow, branch_name

HERE = os.path.dirname(os.path.abspath(__file__))
# ---------------------------------------------------------------- исходные данные (вариант 3, n = 2)
POINTS = rb.R_MAX * np.array([[0.40, -0.20, 0.30], [0.60, 0.00, 0.30], [0.40, 0.20, 0.30]])
T_LAP = 8.0           # время обхода, с
EPS = 1e-4            # допустимая ошибка хорды, м
DT = 0.005            # шаг таблицы trajectory.csv, с


def lam(tau):
    """Закон движения: 10τ³ − 15τ⁴ + 6τ⁵ (нулевые скорость и ускорение на концах)."""
    return 10*tau**3 - 15*tau**4 + 6*tau**5


def dlam(tau):
    return 30*tau**2 * (1 - tau)**2


def plan(circle, branch, T):
    """Узлы -> обратная задача -> кубический сплайн q(t) с нулевыми скоростями на концах."""
    dphi = 2*np.arccos(1 - EPS/circle.rho)                   # шаг по углу при ошибке хорды EPS
    n = int(np.ceil(2*np.pi * 15/8 / dphi))                  # 15/8 - наибольшее значение dλ/dτ
    tau = np.linspace(0, 1, n + 1)
    Q, why = follow(circle, 2*np.pi*lam(tau), branch)
    if Q is None:
        raise ValueError(why)
    return CubicSpline(tau*T, Q, bc_type='clamped'), n, dphi


def peak_speed(spline, T):
    t = np.linspace(0, T, 4001)
    return np.abs(spline(t, 1)).max(0)


def elbow_height(Q):
    return min(rb.frames(q)[2][2, 3] for q in Q)


def main():
    c = Circle(*POINTS)
    res = dict(points=POINTS.tolist(), C=c.C.tolist(), rho=c.rho, n=c.n.tolist(), T=T_LAP)
    print('Окружность: центр', c.C.round(4), 'м, радиус %.4f м, нормаль' % c.rho, c.n.round(3))
    print('  отклонение P1, P2, P3 от окружности: %.1e м' % c.deviation(c.P).max())

    # --- рабочая зона: все 8 ветвей
    print('Достижимость (181 точка, с учётом пределов сочленений):')
    table = []
    for b, (Q, why) in check_circle(c).items():
        if Q is None:
            print('  %-38s нет: %s' % (branch_name(b), why)); table.append([branch_name(b), None, why]); continue
        s, _, _ = plan(c, b, T_LAP)
        load = peak_speed(s, T_LAP) / rb.QD_MAX
        sig = min(rb.sigma_min(q)[2] for q in Q)
        table.append([branch_name(b), dict(load=load.max(), axis=int(load.argmax()) + 1, sigma=sig, elbow=elbow_height(Q),
                                           Tmin=T_LAP*load.max(), b=b, q0=np.degrees(Q[0]).round(2).tolist()), None])
        print('  %-38s да: нагрузка %4.1f %% (ось %d), σ_min = %.3f, локоть не ниже %.3f м'
              % (branch_name(b), 100*load.max(), load.argmax() + 1, sig, elbow_height(Q)))
    res['branches'] = table

    # --- основная ветвь: рука вперёд, локоть вверх; из двух положений кисти берём q4 = 0,
    #     потому что у второго q4 = -180° - ровно на пределе сочленения
    main_b = (1, 1, -1)
    s, n, dphi = plan(c, main_b, T_LAP)
    vmax = peak_speed(s, T_LAP)
    kappa = (vmax / rb.QD_MAX).max()
    T = T_LAP
    if kappa > 1:                                             # предел нарушен -> растянуть время
        T = kappa * T_LAP
        s, n, dphi = plan(c, main_b, T); vmax = peak_speed(s, T)
        print('Время обхода растянуто до %.2f с' % T)
    amax = np.abs(s(np.linspace(0, T, 4001), 2)).max(0)
    print('Основная ветвь: %s; узлов %d (шаг ≤ %.2f°)' % (branch_name(main_b), n, np.degrees(dphi)))
    for i in range(6):
        print('  q%d: |q̇|max = %5.1f °/с (%4.1f %% предела), |q̈|max = %6.1f °/с²'
              % (i+1, np.degrees(vmax[i]), 100*vmax[i]/rb.QD_MAX[i], np.degrees(amax[i])))
    print('  наименьшее время обхода по скоростям: T_min = %.2f с' % (kappa*T_LAP))

    t = np.append(np.arange(0, T - 1e-9, DT), T)
    Q, Qd = s(t), s(t, 1)
    Tq = np.array([rb.forward(q) for q in Q])
    dev = c.deviation(Tq[:, :3, 3])
    R0 = c.tool_rotation()
    tilt = np.degrees(np.arccos(np.clip(Tq[:, :3, 2] @ R0[:, 2], -1, 1)))
    phi = 2*np.pi*lam(t/T)
    V = c.tangent(phi) * (2*np.pi*dlam(t/T)/T)[:, None]
    err = max(np.abs(np.linalg.solve(rb.jacobian(q), np.r_[v, 0, 0, 0]) - qd).max() for q, v, qd in zip(Q, V, Qd))
    sig = np.array([rb.sigma_min(q) for q in Q])
    print('  путь сплайна: отклонение от окружности ≤ %.2e мм, наклон инструмента ≤ %.1e°' % (dev.max()*1e3, tilt.max()))
    print('  q̇ сплайна против J⁻¹·v: ≤ %.1e рад/с' % err)
    print('  σ_min(J_v) = %.3f м/рад, σ_min(J_ω) = %.3f, σ_min безразмерной J = %.3f' % tuple(sig.min(0)))

    np.savetxt(os.path.join(HERE, 'trajectory.csv'), np.c_[t, Q, Qd], delimiter=',', fmt='%.9f', comments='',
               header='t,' + ','.join('q%d' % i for i in range(1, 7)) + ',' + ','.join('qd%d' % i for i in range(1, 7)))
    res.update(T=T, nodes=n, dphi=np.degrees(dphi), vmax=np.degrees(vmax).tolist(), load=(vmax/rb.QD_MAX).tolist(),
               amax=np.degrees(amax).tolist(), Tmin=kappa*T_LAP, dev_mm=dev.max()*1e3, tilt=tilt.max(), qd_err=err,
               sigma=sig.min(0).tolist(), q0=np.degrees(Q[0]).tolist(),
               qmin=np.degrees(Q.min(0)).tolist(), qmax=np.degrees(Q.max(0)).tolist())
    json.dump(res, open(os.path.join(HERE, 'results.json'), 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    import plots
    plots.trajectory_figures(c, t, Q, Qd, dev, sig, main_b, T)
    print('Сохранено: trajectory.csv (%d строк), results.json, figures/' % len(t))


if __name__ == '__main__':
    main()
