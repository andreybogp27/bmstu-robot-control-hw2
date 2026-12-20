# -*- coding: utf-8 -*-
"""Генерация произвольных окружностей: три случайные точки -> можно ли построить окружность -> достижима ли она.
Запуск: python random_circles.py [число попыток] [seed]"""
import sys
from collections import Counter
import numpy as np
import robot_kuka as rb
import plots
from circle import Circle, check_circle


def test_points(P, num=73):
    """Вердикт для трёх точек: ('годна' | причина отказа, окружность или None, ветви)."""
    if max(np.linalg.norm(p - [0, 0, rb.D1]) for p in P) > rb.R_MAX + rb.TOOL:
        return 'точка дальше досягаемости робота', None, []
    try:
        c = Circle(*P)
    except ValueError:
        return 'точки на одной прямой', None, []
    if c.point(np.linspace(0, 2*np.pi, 73))[:, 2].min() < 0.02:
        return 'окружность ниже стола', c, []
    res = check_circle(c, num)
    good = [b for b, (Q, why) in res.items() if Q is not None]
    if good:
        return 'годна', c, good
    why = Counter(w.split(' у φ')[0].split(' φ =')[0] if 'точка' not in w else 'часть окружности вне досягаемости'
                  for _, w in res.values()).most_common(1)[0][0]
    return why, c, []


def main(n=300, seed=1):
    rng = np.random.default_rng(seed)
    stat, good = Counter(), []
    for _ in range(n):
        P0 = rng.uniform([-.8, -.8, .05], [.8, .8, .9])                # первая точка - где угодно вокруг робота
        P = P0 + np.vstack([np.zeros(3), rng.uniform(-.3, .3, (2, 3))])  # две другие - в пределах 0,3 м от неё
        verdict, c, br = test_points(P)
        stat[verdict] += 1
        if br:
            good.append((c, br))
    print('Случайных троек точек: %d' % n)
    for k, v in stat.most_common():
        print('  %4d  %s' % (v, k))
    for c, br in good[:5]:
        print('Годная: P1 =', c.P[0].round(3), 'P2 =', c.P[1].round(3), 'P3 =', c.P[2].round(3), ' ρ = %.3f м, ветвей: %d' % (c.rho, len(br)))
    import matplotlib.pyplot as plt
    fig = plt.figure(figsize=(6, 5)); ax = fig.add_subplot(projection='3d')
    ph = np.linspace(0, 2*np.pi, 120)
    for c, _ in good[:25]:
        ax.plot(*c.point(ph).T, color='#257de0', lw=1, alpha=.75)
    plots.arm(ax, np.radians([0, 90, 0, 0, 0, 0]), '#666666')
    plots.equal3d(ax, (-.9, .9), (-.9, .9), (0, 1.1)); ax.view_init(24, -55)
    plots.save(fig, 'random_circles.png')
    return stat, good


if __name__ == '__main__':
    main(*(int(a) for a in sys.argv[1:]))
