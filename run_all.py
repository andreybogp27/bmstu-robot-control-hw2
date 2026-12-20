# -*- coding: utf-8 -*-
"""Весь расчёт и прогон по порядку: python run_all.py (CoppeliaSim должен быть открыт). Журнал: run_log.txt"""
import os, subprocess, sys

os.chdir(os.path.dirname(os.path.abspath(__file__)))
env = dict(os.environ, PYTHONUTF8='1', PYTHONUNBUFFERED='1')
STEPS = [['-m', 'pip', 'install', '-r', 'requirements.txt'], ['tests/test_kinematics.py'], ['trajectory.py'],
         ['random_circles.py'], ['build_scene.py'], ['run_sim.py']]
code = 0
with open('run_log.txt', 'w', encoding='utf-8') as log:
    for step in STEPS:
        head = '\n=== ' + ' '.join(step)
        print(head, flush=True); log.write(head + '\n'); log.flush()
        p = subprocess.Popen([sys.executable] + step, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding='utf-8', errors='replace')
        for line in p.stdout:
            print(line, end='', flush=True); log.write(line); log.flush()
        code = p.wait()
        if code:
            break
    end = '\n=== ' + ('ГОТОВО' if not code else 'ОШИБКА на шаге: ' + ' '.join(step))
    print(end); log.write(end + '\n')
sys.exit(code)
