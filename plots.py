# -*- coding: utf-8 -*-
"""Рисунки для отчёта."""
import os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import robot_kuka as rb

FIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'figures')
COL = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17']
INK, MUTED = '#191919', '#666666'
plt.rcParams.update({'font.size': 10, 'axes.edgecolor': '#bbbbbb', 'axes.labelcolor': INK, 'text.color': INK,
                     'xtick.color': MUTED, 'ytick.color': MUTED, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.grid': True, 'grid.color': '#e8e8e8', 'lines.linewidth': 1.8, 'axes.titlesize': 10.5})


def save(fig, name, folder=FIG):
    fig.savefig(os.path.join(folder, name), dpi=170, bbox_inches='tight'); plt.close(fig)


def arm(ax, q, color, label=None, lw=4, axes=False):
    T = rb.frames(q)
    p = np.array([T[i][:3, 3] for i in (0, 1, 2, 4, 6, 7)])
    ax.plot(*p.T, '-o', color=color, lw=lw, ms=5, label=label, solid_capstyle='round')
    return T


def equal3d(ax, x, y, z):
    ax.set_xlim(x); ax.set_ylim(y); ax.set_zlim(z)
    ax.set_box_aspect((x[1]-x[0], y[1]-y[0], z[1]-z[0]))
    for a, r in ((ax.xaxis, x), (ax.yaxis, y), (ax.zaxis, z)):
        a.set_major_locator(plt.MaxNLocator(4))
    ax.tick_params(labelsize=8); ax.set_xlabel('X, м'); ax.set_ylabel('Y, м'); ax.set_zlabel('Z, м')


def lines(name, t, Y, ylabel, names, limits=None):
    fig, ax = plt.subplots(figsize=(7.2, 3.4))
    for i in range(Y.shape[1]):
        ax.plot(t, Y[:, i], color=COL[i], label=names[i], ls='--' if i == 5 else '-')
    ax.set_xlabel('t, с'); ax.set_ylabel(ylabel); ax.set_xlim(t[0], t[-1])
    if limits:
        ax.set_ylim(limits)
    ax.legend(loc='center left', bbox_to_anchor=(1.01, .5), frameon=False)
    save(fig, name)


def trajectory_figures(c, t, Q, Qd, dev, sig, branch, T):
    # 1. робот и окружность
    fig = plt.figure(figsize=(6.2, 5.2)); ax = fig.add_subplot(projection='3d')
    for f, col in zip((0, .5, .75), ('#257de0', '#8fbbee', '#c9def7')):
        k = int(np.argmin(np.abs(10*(t/T)**3 - 15*(t/T)**4 + 6*(t/T)**5 - f)))
        arm(ax, Q[k], col, 'φ = %d°' % round(360*f))
    ph = np.linspace(0, 2*np.pi, 200)
    ax.plot(*c.point(ph).T, color='#f47230', label='окружность')
    ax.scatter(*c.P.T, color='#ec4647', s=28, zorder=9)
    for i, (p, d) in enumerate(zip(c.P, ([0, -.05, -.07], [.03, 0, -.07], [0, .04, -.07]))):
        ax.text(*(p + d), '$P_%d$' % (i+1))
    equal3d(ax, (-.25, .65), (-.4, .4), (0, .8)); ax.view_init(22, -62); ax.legend(frameon=False, loc='upper left', fontsize=9)
    save(fig, 'robot_circle.png')
    # 2-3. координаты и скорости
    lines('q.png', t, np.degrees(Q), 'q, °', ['$q_%d$' % i for i in range(1, 7)])
    lines('qd.png', t, np.degrees(Qd), 'скорость, °/с', ['$\\dot q_%d$' % i for i in range(1, 7)])
    # 4-5. особые конфигурации и точность сплайна
    fig, ax = plt.subplots(figsize=(7.2, 3.0))
    for i, n in enumerate(('$J_v$, м/рад', '$J_\\omega$', 'безразмерная $J$')):
        ax.plot(t, sig[:, i], color=COL[i], label=n)
    ax.set_ylim(0, None); ax.set_xlim(0, T); ax.set_xlabel('t, с'); ax.set_ylabel('$\\sigma_{min}$')
    ax.legend(loc='center left', bbox_to_anchor=(1.01, .5), frameon=False); save(fig, 'sigma.png')
    dh_figure()


def dh_figure():
    """Схема робота с системами координат ДХ в сборочной позе."""
    q = np.radians([0, 90, 0, 0, 0, 0])
    T = rb.frames(q)
    P = lambda M: np.array([M[0, 3], M[2, 3]])
    fig, ax = plt.subplots(figsize=(7.4, 6.2)); ax.axis('off'); ax.set_aspect('equal')
    pts = np.array([P(T[i]) for i in (0, 1, 2, 4, 6)])
    ax.plot(*pts.T, color='#c9cdd3', lw=13, solid_capstyle='round', solid_joinstyle='round', zorder=1)
    ax.plot([-.09, .09], [0, 0], color=INK, lw=2)
    L = .085
    def axes_at(o, M, i, lx=(0, 0), lz=(0, 0), zi=None):
        for col, k, n, l in (('#ec4647', 0, 'x', lx), ('#257de0', 2, 'z', lz)):
            d = np.array([M[0, k], M[2, k]])
            j = zi if (n == 'z' and zi is not None) else i
            if np.linalg.norm(d) < 1e-6:                           # ось направлена к зрителю (-Y) или от него
                ax.add_patch(plt.Circle(o, .012, fc='white', ec=col, lw=1.6, zorder=5)); ax.plot(*o, '.', color=col, ms=5, zorder=6)
                ax.text(o[0] + l[0], o[1] + l[1], '$%s_{%s}$' % (n, j), fontsize=11, zorder=7)
            else:
                ax.annotate('', o + d*L, o, arrowprops=dict(arrowstyle='-|>', color=col, lw=1.8), zorder=4)
                ax.text(*(o + d*L*1.12 + l), '$%s_{%s}$' % (n, j), fontsize=11, zorder=7)
    axes_at(P(T[0]), T[0], 0, (0, -.03), (.012, -.01))
    axes_at(P(T[1]), T[1], 1, (0, -.03), (-.055, .01))
    axes_at(P(T[2]), T[2], '2}, x_{3', (-.075, 0), (-.055, .01), zi=2)
    # начала O2 и O3 совпадают: система 3 показана рядом
    o3 = P(T[3]) + [.0, .0]
    d = np.array([T[3][0, 2], T[3][2, 2]])
    ax.annotate('', o3 + d*L, o3, arrowprops=dict(arrowstyle='-|>', color='#257de0', lw=1.8), zorder=4)
    ax.text(*(o3 + d*L + [-.005, .025]), '$z_3$', fontsize=11)
    axes_at(P(T[4]), T[4], '4}, x_{5', (-.075, 0), (-.02, -.045), zi=4)
    d = np.array([T[5][0, 2], T[5][2, 2]]); o5 = P(T[5])
    ax.annotate('', o5 + d*L, o5, arrowprops=dict(arrowstyle='-|>', color='#257de0', lw=1.8), zorder=4)
    ax.text(*(o5 + d*L + [-.01, .025]), '$z_5$', fontsize=11)
    axes_at(P(T[6]), T[6], 6, (0, .005), (0, -.005))
    def dim(a, b, text, shift, ha='center', va='center', to=(0, 0)):
        a, b = np.array(a) + shift, np.array(b) + shift
        ax.annotate('', a, b, arrowprops=dict(arrowstyle='<->', color=MUTED, lw=1)); m = (a + b)/2 + to
        ax.text(*m, text, ha=ha, va=va, fontsize=10)
    dim(pts[0], pts[1], '$d_1=300$', (-.13, 0), 'right', to=(-.01, 0))
    dim(pts[1], pts[2], '$a_2=385$', (-.13, 0), 'right', to=(-.01, 0))
    dim(pts[2], pts[3], '$d_4=367$', (0, .16), to=(0, .02))
    dim(pts[3], pts[4], '$d_6=178$', (0, .16), to=(0, .02))
    ax.text(.17, .16, 'Точка в кружке: ось направлена к зрителю.\n$O_2=O_3$,  $O_4=O_5$ (центр кисти).\nПоза: $q=(0;\\,90°;\\,0;\\,0;\\,0;\\,0)$. Размеры в мм.', fontsize=9.5, color=MUTED)
    ax.set_xlim(-.32, .72); ax.set_ylim(-.06, .93)
    save(fig, 'dh_scheme.png')


def sim_figure(c, lap, t, P, dev, folder):
    fig, (a, b) = plt.subplots(1, 2, figsize=(9.4, 3.9), gridspec_kw=dict(width_ratios=(1, 1.35), wspace=.3))
    ph = np.linspace(0, 2*np.pi, 300); C = c.point(ph)
    a.plot(*C[:, :2].T, color='#c9def7', lw=6, label='заданная')
    a.plot(*P[:, :2].T, color='#f47230', lw=1.2, label='фактическая')
    for i, p in enumerate(c.P):
        a.plot(*p[:2], 'o', color='#ec4647', ms=6); a.annotate('$P_%d$' % (i+1), p[:2], xytext=(7, 4), textcoords='offset points')
    a.set_aspect('equal'); a.set_xlabel('X, м'); a.set_ylabel('Y, м'); a.legend(frameon=False, loc='center', fontsize=9)
    for k in np.unique(lap):
        b.plot(t[lap == k], dev[lap == k]*1e3, color=COL[k-1], lw=1.4, label='обход %d' % k)
    b.set_xlabel('t от начала обхода, с'); b.set_ylabel('отклонение от окружности, мм'); b.set_ylim(0, None)
    b.legend(frameon=False, fontsize=9)
    save(fig, 'sim_path.png', folder)
