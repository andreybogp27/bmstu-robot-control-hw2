# -*- coding: utf-8 -*-
"""Исполнение trajectory.csv в CoppeliaSim: python run_sim.py
Нужна открытая сцена scene_kuka_iisy8.ttt. Результат: fk_check.csv, tip_trace.csv, video.mp4."""
import os, sys
import numpy as np
import robot_kuka as rb
from build_scene import HERE, ROOT, connect
from trajectory import lam

LAPS = 3                         # число обходов
PAUSE = 1.2                      # выдержка перед каждым обходом, с
Q_HOME = np.radians([0, 90, 0, 0, 0, 0])
FPS = 25
# конфигурации для сверки прямой задачи со сценой, градусы
Q_CHECK = np.radians([[0, 90, 0, 0, 0, 0], [40, 60, 20, 30, -50, 70], [-60, 110, -30, -80, 60, -120], [120, 30, 60, 100, 80, 10]])


def open_video(path, size):
    try:
        import cv2
        os.chdir(os.path.dirname(path))                            # OpenCV в Windows не понимает русские буквы в пути
        return cv2.VideoWriter(os.path.basename(path), cv2.VideoWriter_fourcc(*'mp4v'), FPS, size)
    except ImportError:
        print('OpenCV не установлен: видео не записывается (pip install opencv-python)')


def run(sim, out=HERE, video=True):
    path, joints = '/' + ROOT, []
    for i in range(6):
        path += '/joint%d' % (i + 1)
        joints.append(sim.getObject(path))
    tip = sim.getObject(path + '/tip')
    cam = sim.getObject('/Camera')

    def command(q):
        for j, v in zip(joints, q):
            sim.setJointPosition(j, float(v))

    # 1. сверка прямой задачи со сценой
    rows = []
    for q in Q_CHECK:
        command(q)
        p = np.array(sim.getObjectPosition(tip))
        rows.append(np.r_[np.degrees(q), rb.forward(q)[:3, 3], p, np.linalg.norm(p - rb.forward(q)[:3, 3])])
    rows = np.array(rows)
    np.savetxt(os.path.join(out, 'fk_check.csv'), rows, delimiter=',', comments='', fmt='%.9f',
               header='q1,q2,q3,q4,q5,q6,x_calc,y_calc,z_calc,x_sim,y_sim,z_sim,diff')
    print('Прямая задача против сцены: расхождение ≤ %.2e мм' % (rows[:, -1].max()*1e3))

    # 2. траектория: подвод -> LAPS обходов с выдержкой
    tab = np.loadtxt(os.path.join(HERE, 'trajectory.csv'), delimiter=',', skiprows=1)
    t_tab, Q_tab, T = tab[:, 0], tab[:, 1:7], tab[-1, 0]
    T_in = 15/8 * np.abs(Q_tab[0] - Q_HOME).max() / 0.8              # подвод: скорость не выше 0,8 рад/с

    def q_ref(t):
        """Уставка q*(t) и номер обхода (0 - подвод, выдержка)."""
        if t < T_in:
            return Q_HOME + lam(t/T_in) * (Q_tab[0] - Q_HOME), 0
        k, s = divmod(t - T_in, PAUSE + T)
        if k >= LAPS:
            return Q_tab[-1], 0
        s -= PAUSE
        if s < 0:
            return Q_tab[0], 0
        return np.array([np.interp(s, t_tab, Q_tab[:, i]) for i in range(6)]), int(k) + 1

    t_end = T_in + LAPS*(PAUSE + T) + 3.0
    command(Q_HOME)
    vw = open_video(os.path.join(out, 'video.mp4'), (1280, 720)) if video else None
    sim.setStepping(True)
    sim.startSimulation()
    trace, line, p_old, frame, t0 = [], None, None, 0, None
    try:
        # след маркера; painttag - чтобы линию видела камера
        line = sim.addDrawingObject(sim.drawing_lines + sim.drawing_painttag, 5, 0, -1, 100000, [.93, .27, .28])
        while True:
            now = sim.getSimulationTime()
            t0 = now if t0 is None else t0
            t = now - t0
            if t > t_end:
                break
            q, lap = q_ref(t)
            command(q)                                             # уставка на каждом шаге по модельному времени
            p = sim.getObjectPosition(tip)
            if lap:
                q_act = [sim.getJointPosition(j) for j in joints]
                s = t - T_in - (lap - 1)*(PAUSE + T) - PAUSE
                trace.append([lap, s, *p, *q_act])
                if p_old is not None and np.linalg.norm(np.subtract(p, p_old)) > 1e-3:
                    up = [0, 0, 0.003]                              # рисуем на 3 мм выше кольца, чтобы след был виден
                    sim.addDrawingObjectItem(line, [float(v) for v in (*np.add(p_old, up), *np.add(p, up))]); p_old = p
                p_old = p if p_old is None else p_old
            if vw is not None and t >= frame/FPS:
                import cv2
                sim.handleVisionSensor(cam)
                img, (w, h) = sim.getVisionSensorImg(cam)
                img = np.frombuffer(img, np.uint8).reshape(h, w, 3)[::-1]
                vw.write(cv2.cvtColor(img, cv2.COLOR_RGB2BGR)); frame += 1
            sim.step()
    finally:
        sim.stopSimulation()
        if vw is not None:
            vw.release()
    np.savetxt(os.path.join(out, 'tip_trace.csv'), np.array(trace), delimiter=',', comments='', fmt='%.9f',
               header='lap,t,x,y,z,' + ','.join('q%d' % i for i in range(1, 7)))
    print('Записано %d точек, %d обхода: tip_trace.csv' % (len(trace), LAPS) + (', video.mp4 (%.0f с)' % (frame/FPS) if vw is not None else ''))


if __name__ == '__main__':
    run(connect())
    import analyze
    analyze.main()
