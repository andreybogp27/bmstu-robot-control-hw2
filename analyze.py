# -*- coding: utf-8 -*-
"""Оценка точности по tip_trace.csv: отклонение от окружности, ошибка по времени, повторяемость."""
import json, os, sys
import numpy as np
from circle import Circle
from trajectory import POINTS, T_LAP, lam

HERE = os.path.dirname(os.path.abspath(__file__))


def main(folder=HERE):
    tr = np.loadtxt(os.path.join(folder, 'tip_trace.csv'), delimiter=',', skiprows=1)
    fk = np.loadtxt(os.path.join(folder, 'fk_check.csv'), delimiter=',', skiprows=1)
    T = json.load(open(os.path.join(HERE, 'results.json'), encoding='utf-8'))['T']
    c = Circle(*POINTS)
    lap, t, P = tr[:, 0].astype(int), tr[:, 1], tr[:, 2:5]
    dev = c.deviation(P)
    err = np.linalg.norm(P - c.point(2*np.pi*lam(np.clip(t/T, 0, 1))), axis=1)
    grid = np.linspace(0.02*T, 0.98*T, 400)                        # повторяемость: обходы на общей сетке времени
    laps = np.array([[np.interp(grid, t[lap == k], P[lap == k, i]) for i in range(3)] for k in np.unique(lap)])
    rep = np.linalg.norm(laps - laps.mean(0), axis=1).max()
    res = dict(laps=int(lap.max()), n=len(tr), dev_max=dev.max()*1e3, dev_rms=np.sqrt((dev**2).mean())*1e3,
               err_max=err.max()*1e3, rep=rep*1e3, fk_max=fk[:, -1].max()*1e3, fk=fk.tolist())
    json.dump(res, open(os.path.join(folder, 'sim_results.json'), 'w'), indent=1)
    print('Отклонение от окружности: наибольшее %.4f мм, среднеквадратичное %.4f мм' % (res['dev_max'], res['dev_rms']))
    print('Отставание от расчётной точки в тот же момент: ≤ %.4f мм; разброс между обходами: ≤ %.4f мм' % (res['err_max'], res['rep']))
    import plots
    plots.sim_figure(c, lap, t, P, dev, folder)
    return res


if __name__ == '__main__':
    main(*sys.argv[1:])
