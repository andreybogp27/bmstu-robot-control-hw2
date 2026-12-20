# ДЗ 2. Управление манипулятором KUKA LBR iisy 8 R930 в CoppeliaSim

Курс «Управление роботами», МГТУ им. Н. Э. Баумана, кафедра СМ7. Богданов А. П., группа СМ7-73Б, вариант 3 (n = 2).

Робот обходит маркером окружность, заданную тремя точками. Маркер всё время перпендикулярен её плоскости.

![Робот в CoppeliaSim](figures/scene.png)

Видео: [video.mp4](video.mp4) · Отчёт: [report/report.pdf](report/report.pdf)

| Показатель | Значение |
|---|---|
| Окружность | центр (0,372; 0; 0,279) м, радиус 0,186 м |
| Время обхода | 8 с, наименьшее возможное по скоростям 2,88 с |
| Наибольшая скорость | 71,9 °/с, сочленение 1, 36 % предела |
| Запас до особых конфигураций | σ_min безразмерной матрицы Якоби 0,134 |
| Отклонение от окружности в CoppeliaSim | не больше 0,0005 мм (кинематический режим) |

## Запуск

1. Установить [CoppeliaSim Edu](https://www.coppeliarobotics.com/) и Python 3.10+.
2. Открыть CoppeliaSim с пустой сценой.
3. Windows: запустить `run_all.bat`. Или по шагам:

```
pip install -r requirements.txt
python trajectory.py       # расчёт: trajectory.csv, results.json, figures/
python build_scene.py      # сборка сцены: scene_kuka_iisy8.ttt
python run_sim.py          # исполнение: tip_trace.csv, sim_results.json, video.mp4
```

Без симулятора работают `trajectory.py`, `random_circles.py` и `tests/test_kinematics.py`.

## Файлы

| Файл | Что делает |
|---|---|
| `robot_kuka.py` | таблица ДХ, прямая задача, матрица Якоби, аналитическая обратная задача (до 8 решений) |
| `circle.py` | окружность через три точки, проверка достижимости по всем ветвям |
| `trajectory.py` | закон движения, узлы, сплайн, проверка скоростей |
| `random_circles.py` | генерация произвольных окружностей с проверкой, годятся ли они роботу |
| `build_scene.py` | сборка сцены CoppeliaSim из звеньев `meshes/` |
| `run_all.py`, `run_all.bat` | весь расчёт и прогон по порядку |
| `run_sim.py` | исполнение траектории, запись пути и видео |
| `analyze.py`, `plots.py` | оценка точности и рисунки |
| `tests/` | проверки кинематики, столкновений и имитация API симулятора |
| `docs/РАЗБОР.md` | как работает программа, вопросы к защите |

## Источники

- Задание и методика: [madinsher/bmstu-UR-kinematics](https://github.com/madinsher/bmstu-UR-kinematics). Код написан отдельно, библиотеки курса не используются.
- 3D-модель: [kroshu/kuka_robot_descriptions](https://github.com/kroshu/kuka_robot_descriptions), Apache-2.0, подробности в `meshes/NOTICE.md`.
- Пределы углов и скоростей: паспорт KUKA LBR iisy 8 R930.
