# Примеры STL и STEP

Входные модели в [inputs](inputs) созданы для проекта. [results](results) содержит готовый экспорт. Размеры STEP ниже приведены в байтах, все файлы записаны в миллиметрах.

| Пример | STL | STEP | Грани после импорта | Размер STEP |
|---|---|---|---:|---:|
| Куб 10 × 10 × 10 мм, режим «Сетка» | [STL](inputs/subdivided-cube.stl) | [STEP](results/subdivided-cube-mesh.step) | 192 | 46 492 |
| Тот же куб, CAD с упрощением | [STL](inputs/subdivided-cube.stl) | [STEP](results/subdivided-cube-cad.step) | 6 | 6 006 |
| Брусок со скруглениями R3 мм | [STL](inputs/rounded-block.stl) | [STEP](results/rounded-block.step) | 6 плоских и 4 цилиндрические | 12 377 |
| Круговая коническая фаска | [STL](inputs/conical-chamfer.stl) | [STEP](results/conical-chamfer.step) | 2 плоские, 2 цилиндрические и 1 коническая | 9 027 |
| Скругление по эллиптическому профилю | [STL](inputs/elliptical-fillet.stl) | [STEP](results/elliptical-fillet.step) | 2 плоские и 1 поверхность вращения | 5 488 |

### Повторить конвертацию

Из корня репозитория запустите команды.

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\build.ps1
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\examples\convert.ps1
```

Новые результаты появятся в `examples/output/`. Перегенерировать входы можно через `python .\examples\generate.py`. Для этого достаточно стандартной библиотеки Python.

### Проверить геометрию

STEP можно открыть в CAD. Если в Python доступен модуль `OCP`, скрипт ниже проверит импорт, замкнутость, валидность и типы граней. Без аргумента проверяются файлы из `results/`. Передайте `examples/output` для проверки только что преобразованных файлов.

```powershell
python .\examples\validate.py .\examples\output
```
