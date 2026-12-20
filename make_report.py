# -*- coding: utf-8 -*-
"""Собрать отчёт: python make_report.py (нужен xelatex). Раздел 6 берётся из sim_results.json."""
import json, os, subprocess
import numpy as np

H = os.path.dirname(os.path.abspath(__file__))
r = json.load(open(os.path.join(H, 'results.json'), encoding='utf-8'))
SIM = os.path.join(H, 'sim_results.json')
s = json.load(open(SIM)) if os.path.exists(SIM) else None
n = lambda x, d=1: (('%.' + str(d) + 'f') % x).replace('-', '−').replace('.', ',')

z = lambda v: n(round(v, 2) + 0.0, 2)                     # без «минус нуля»

speeds = '\n'.join(r'$q_%d$ & %s\dots%s & %s & %s & %s \\' % (i+1, n(r['qmin'][i] + 0., 1).replace('−0,0', '0,0'), n(r['qmax'][i], 1), n(r['vmax'][i]), n(100*r['load'][i]), n(r['amax'][i])) for i in range(6))
br = []
for name, d, why in r['branches']:
    br.append(r'%s & %s \\' % (name, ('да; $q_4=%s^\\circ$, нагрузка %s\\,\\%%, $\\sigma_{min}=%s$' % (n(d['q0'][3], 0).replace('−0', '0') if abs(d['q0'][3]) < 1 else n(d['q0'][3], 0), n(100*d['load']), n(d['sigma'], 3))) if d else 'нет: ' + why))
if s:
    fk = '\n'.join(r'$(%s)$ & $(%s)$ & $(%s)$ & %s \\' % ('; '.join(n(v, 0) for v in f[:6]), '; '.join(z(1e3*v) for v in f[6:9]), '; '.join(z(1e3*v) for v in f[9:12]), n(1e3*f[12], 4)) for f in s['fk'])
    fk = r'''\begin{center}\small\begin{tabular}{cccc}\toprule $\mathbf q$, ° & расчёт, мм & сцена, мм & расхождение, мм \\ \midrule
%s
\bottomrule\end{tabular}\end{center}''' % fk
    sim = r'''Сделано %d обхода, записано %d точек. Путь показан на рис.~\ref{f:sim}.
\begin{center}\begin{tabular}{lr}\toprule Показатель & мм \\ \midrule
Наибольшее отклонение от окружности & %s \\ Среднеквадратичное отклонение & %s \\
Наибольшее расстояние до расчётной точки в тот же момент & %s \\ Разброс между обходами & %s \\ \bottomrule\end{tabular}\end{center}
\begin{figure}[H]\centering\includegraphics[width=\linewidth]{../sim_path.png}\caption{Заданная окружность и фактический путь (слева), отклонение по времени (справа)}\label{f:sim}\end{figure}
Отклонение мало, потому что сочленения работают в кинематическом режиме и точно принимают заданные углы. Остаток возникает из-за линейной интерполяции таблицы траектории между строками. Инерция и регуляторы не моделировались: по указанию преподавателя кинематического управления достаточно.

Видео: файл \texttt{video.mp4}.''' % (s['laps'], s['n'], n(s['dev_max'], 4), n(s['dev_rms'], 4), n(s['err_max'], 4), n(s['rep'], 4))
    concl = 'В CoppeliaSim наибольшее отклонение от окружности составило %s мм, среднеквадратичное %s мм.' % (n(s['dev_max'], 4), n(s['dev_rms'], 4))
else:
    todo = r'\colorbox{yellow!40}{\parbox{.96\linewidth}{\textbf{НЕ ЗАПОЛНЕНО.} %s}}'
    fk = todo % 'Таблица сверки со сценой появится после запуска \\texttt{run\\_sim.py} в CoppeliaSim.'
    sim = todo % 'Результаты исполнения, график и видео появятся после запуска в CoppeliaSim.'
    concl = todo % 'Вывод о точности исполнения появится после запуска в CoppeliaSim.'
scene = os.path.join(H, 'figures', 'scene.png')
scenefig = r'\begin{figure}[H]\centering\includegraphics[width=.85\linewidth]{../figures/scene.png}\caption{Сцена в CoppeliaSim, кадр видео: красным показан след маркера}\end{figure}' if os.path.exists(scene) else ''

tex = open(os.path.join(H, 'report', 'template.tex'), encoding='utf-8').read()
for k, v in dict(SPEEDS=speeds, BRANCHES='\n'.join(br), FK=fk, SIM=sim, CONCL=concl, SCENE=scenefig, TMIN=n(r['Tmin'], 2), NODES=str(r['nodes']),
                 DPHI=n(r['dphi'], 2), SV=n(r['sigma'][0], 3), SW=n(r['sigma'][1], 3), SN=n(r['sigma'][2], 3)).items():
    tex = tex.replace('@@%s@@' % k, v)
open(os.path.join(H, 'report', 'report.tex'), 'w', encoding='utf-8').write(tex)
for _ in range(2):
    o = subprocess.run(['xelatex', '-interaction=nonstopmode', 'report.tex'], cwd=os.path.join(H, 'report'), capture_output=True, text=True, errors='replace').stdout
print('\n'.join(l for l in o.splitlines() if l.startswith('!') or 'Overfull' in l or 'Missing char' in l or 'Output' in l))
