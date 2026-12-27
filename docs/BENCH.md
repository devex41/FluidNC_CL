# BENCH: стенд, его проект, записи и их разбор

Прикладывать, когда речь о стенде, и на этапах 4 и 7. Что проверено - в `STATE.md`.

## Стенд

- Шпилька M6 (шаг 1 мм), мотор 200 шагов, с 2026-12-27 микрошаг **1/8**: 1600 микрошагов/мм по 0,625 мкм. У шпильки большое
  биение (сообщил пользователь). Все замеры и записи до этого сняты при 1/64 (12800 микрошагов/мм по 0,078 мкм), в том
  числе график с `max_um` -233 мкм.
- Плата DLC32 V2.1, ось X, `I2S_STATIC`, `configs/my_config_dlc32.yaml`: `max_rate` 200 мм/мин, ускорение 20 мм/с².
- Линейка Hymsean 1 мкм.
- `platformio.ini`: `monitor_speed` должен быть 115200, как консоль в `sdkconfig.esp32dev` (пользователь заменяет у себя).

## Файлы и тесты

```
platformio.ini, CMakeLists.txt, sdkconfig.defaults
src/CMakeLists.txt, main.cpp (A=GPIO32, B=GPIO33 - примерные)
src/linear_encoder_tracker.h, linear_encoder_capture.h, linear_encoder_accuracy.h, linear_encoder_graph.h,
    linear_encoder.h, linear_encoder.cpp   (копии из форка)
```
Основная копия модуля, тесты и документы - в форке FluidNC: `FluidNC/esp32/linear_encoder*`, `tools/`, `docs/`.
Для сборки стенда шесть файлов выше копируются из `FluidNC/esp32/` в `src/` (`linear_encoder_module.*` не нужен).

Тесты на ПК (из корня форка):
```
g++ -std=c++11 -O2 -I FluidNC/esp32 tools/host_tracker_test.cpp -o /tmp/t && /tmp/t
g++ -std=c++17 -O2 -I FluidNC/esp32 tools/host_graph_test.cpp -o /tmp/g && /tmp/g
g++ -std=c++11 -O2 -I tools/fake_idf -I FluidNC/esp32 tools/host_module_test.cpp FluidNC/esp32/linear_encoder.cpp -o /tmp/m && /tmp/m
g++ -std=c++17 -O2 -I tools/fake_fluidnc -I tools/fake_idf -I FluidNC/esp32 tools/host_encoder_config_test.cpp FluidNC/esp32/linear_encoder_module.cpp FluidNC/esp32/linear_encoder.cpp -o /tmp/c && /tmp/c
g++ -std=c++17 -O2 -I tools/fake_fluidnc -I tools/fake_idf -I FluidNC/esp32 tools/host_accuracy_test.cpp FluidNC/esp32/linear_encoder_module.cpp FluidNC/esp32/linear_encoder.cpp -o /tmp/a && /tmp/a
python tools/test_analyze_capture.py
python tools/test_plot_accuracy.py
python tools/test_check_correction.py
```

Тест коррекции собирается из двух частей: настоящие `Stepping.cpp` и `Stepper.cpp` с моделью движка I2S и каретки
(`tools/core_model`) и модуль энкодера с подменёнными заголовками. `/tmp/k sweep` печатает ошибки при разных люфтах, усилениях,
резонансах и подачах.
```
R='-std=c++20 -O2 -DHOST -DPOSIX -DMCU="x" -DVARIANT="x" -I tools/core_model -I FluidNC/capture/arduino -I FluidNC/capture -I FluidNC/include -I FluidNC/src'
for f in tools/core_model/core_model FluidNC/src/Stepping FluidNC/src/Stepper; do g++ $R -c $f.cpp -o /tmp/$(basename $f).o; done
g++ -std=c++17 -O2 -DFAKE_WITH_STEPPER -I tools/fake_fluidnc -I tools/fake_idf -I tools/core_model -I FluidNC/esp32 tools/host_correction_test.cpp FluidNC/esp32/linear_encoder_module.cpp FluidNC/esp32/linear_encoder.cpp /tmp/core_model.o /tmp/Stepping.o /tmp/Stepper.o -o /tmp/k && /tmp/k
```
Ошибка винта в модели взята из графика 2026-12-27, потеря хода при реверсе - 55 мкм (по нему же: в среднем 55, местами 18-106).

## Замер точности во FluidNC

Команды и поля сводки - в `PROJECT.md`, раздел 9. На время замера в конфиге `stepping: idle_ms: 255`: при `25` драйверы
отключаются в остановке, и ротор может сместиться (гипотеза), что попадёт в ошибку.

Перед замером - тот же ход туда-обратно без `$EB` / `$EE`: он включает драйверы и выбирает люфт.

```
$EB
G91
G1 X10 F100
G1 X-10 F100
G90
$EE
```

### Тесты 3-5 первого среза

Статусы и результаты - в `STATE.md`. Команды отправлять в консоли веб-интерфейса по одной строке.

**3. `idle_ms` 255 и 25.** `$stepping/idle_ms=255`, затем блок ниже без `$EE`; после остановки подождать 5 с и отправить `$EE`.
Затем `$stepping/idle_ms=25`, тот же блок и снова `$EE` через 5 с. `$HX` между ними не делать.
```
$EB
G91
G1 X10 F100
G1 X-10 F100
G90
```
При 255 `enc_mm` ожидается около 0. Отличие при 25 покажет, сдвигается ли ротор при отключении драйвера.

**4. Запись во flash.** `$stepping/idle_ms=255`, `$EB`, `$J=G91 G21 X10 F50`; пока каретка едет, загрузить через веб-интерфейс
во flash файл около 30 КБ (файловая система в разметке `min_littlefs.csv` - 192 КБ, большую часть занимает веб-интерфейс).
После остановки `$J=G91 G21 X-10 F50`, затем `$EE`.
Пройдено: `cmd_mm=0.000`, `enc_mm` в пределах 0,05. `max_gap_us` записать как есть.

**5. Без секции энкодера.** Сохранить копию рабочего конфига (имя - `$Config/Filename`), закомментировать блок
`linear_encoders:`, загрузить, `$Bye`. Затем `$ER`, `$EB`, `$EE` и короткое движение.
Пройдено: нет ни одной строки `[ENC:`, движение обычное; ошибка или список `$Grbl/...` в ответ - нормально.
Потом вернуть конфиг и `$Bye`.

### График ошибки

Нужен USB-монитор с записью в лог (команды Windows - ниже). Открывать его до замера: при открытии плата может
перезагрузиться (гипотеза), а график живёт в ОЗУ. Все команды отправлять из монитора.

1. Файл `tools/bench_graph.nc` (три хода туда-обратно по 10 мм, ~36 с) загрузить через веб-интерфейс во flash.
2. `$HX`, `$stepping/idle_ms=255`, затем прогон без замера: `G91`, `G1 X10 F100`, `G1 X-10`, `G90`.
3. `$LocalFS/Run=bench_graph.nc`, дождаться сводки `[ENC:X max_um=...]`.
4. `$EG`, дождаться `[ENC:X graph end]`, закрыть монитор (Ctrl+C).
5. `python tools/plot_accuracy.py logs/<файл>.log`.

## Проверка коррекции (этап 6)

Настройки, команды и защита - в `PROJECT.md`, раздел 6. Все команды - из USB-монитора с записью в лог (команды Windows ниже):
веб-консоль графики не принимает. В конфиге должно быть `idle_ms: 255`. Файл `tools/bench_correction.nc` загрузить во flash через
веб-интерфейс.

**1. Без силовой части** (питание моторов отключено, USB и линейка подключены). `$SS` - нет строк `ERR`; `$EC` отвечает
`corr=off`. Затем проверка защиты: каретка стоит, а мотор «едет».
```
$/linear_encoders/x/slow_correction=true
$/linear_encoders/x/fast_correction=true
$/axes/x/homing/cycle=-1
$HX
$EC
G91
G1 X1 F100
```
`cycle=-1` - homing без движения, до перезапуска. `$EC` должен показать `corr=active`. Пройдено: меньше чем через секунду после
`G1` - `correction stopped, reason: silence` и `ALARM:19`. Потом перезапуск: `$Bye` (или кнопка сброса платы).

**2. С питанием.** Рука на выключателе питания моторов.
```
$HX
$LocalFS/Run=bench_correction.nc
```
Около 6 минут до строки `BENCH end`: прогрев и шесть прогонов по три хода туда-обратно на 10 мм с паузами 2 с, после каждого -
график. Прогоны: `off`, `slow`, `both` (по нему критерий), `gain60` (`fast_gain` 60), `reversal` (`reversal_um` 30), `f200`.
Дрожь или гул на ходу в прогонах с быстрой коррекцией - остановить: `!`, затем Ctrl-X или питание.

**3. Оценка:** закрыть монитор, `python tools/check_correction.py logs/<файл>.log`. Печатает `ПРОЙДЕН` или `НЕ ПРОЙДЕН` и сохраняет
графики. Критерий: `max_um` не больше 20 мкм за весь ход с реверсами; через 1,5 и 2 с после остановки ошибка не больше 2 мкм,
меняется не больше чем на 2 мкм и поправочные шаги не идут; `avg_um` не больше 5 мкм (рысканье на ходу его поднимает).

Если `both` не прошёл, а `gain60` или `reversal` прошёл, - взять его числа. Чтобы включить коррекцию насовсем: `slow_correction: true` и
`fast_correction: true` в конфиге, `$Bye`; работать она начинает после `$HX`.

## Как снять запись

Демо (`src/main.cpp`) при старте несколько секунд замеряет нагрузку, затем выводит CSV; раз в ~5 с - строки `# stat`.
После сдвига на 50 мкм оно пишет каждый опрос в буфер: 16384 отсчёта = 4,1 с при 250 мкс (демо задаёт этот период само; из них до 0,5 с предыстории), 64 КБ.
Потом молча выгружает блок `# capture` и снова ждёт сдвига.

## Как разобрать запись

`tools/analyze_capture.py` (нужны `numpy`, для графиков `matplotlib`) строит три спектра: 1-20 Гц (отклонение от равномерного
хода, оборот винта), 20-100 Гц, 100-500 Гц. У пика печатается период по пути. Без `--from/--to` берётся участок равномерного хода.

- Частоты резонансов брать по участку после остановки (`--from/--to`): разгон и торможение сами искажают спектр.
- Пик, который смещается вместе со скоростью движения, - периодика мотора или винта, а не резонанс.
- Диапазоны 20-500 Гц: амплитуда - оценка по окнам 0,5 с, для сравнения записей, не пиковое отклонение.
- Диапазон 1-20 Гц: по всему участку равномерного хода подгоняется прямая и синусоида (амплитуда синусоиды).
  Нижняя частота - 2,5 периода на участок, для записи 4 с это около 0,8 Гц.

Записи пользователя не пересекаются, всего восемь: три в одном логе `device-monitor-261223-202832.log` и по одной в пяти логах
`device-monitor-<30|60|120|180|240>mm_min.log`.

## Команды на Windows

Из папки проекта в PowerShell (`pio` и `python` не в PATH):
```
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -t upload
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" device monitor --filter log2file
& "$env:USERPROFILE\.platformio\penv\Scripts\python.exe" -m pip install numpy matplotlib
& "$env:USERPROFILE\.platformio\penv\Scripts\python.exe" tools\analyze_capture.py logs\<файл>.log
& "$env:USERPROFILE\.platformio\penv\Scripts\python.exe" tools\plot_accuracy.py logs\<файл>.log
& "$env:USERPROFILE\.platformio\penv\Scripts\python.exe" tools\check_correction.py logs\<файл>.log
```
Логи монитора и графики лежат в `logs\`.

## Что видно на записях 30-240 мм/мин (причины не доказаны)

1. **Периодика по пути 20, 10 и 5 мкм** (пики 20-500 Гц). Частота растёт со скоростью: мм/мин x 5/6 Гц и гармоники;
   на записи 2 (1,77 мм/с) это ~87 и ~175 Гц. Амплитуда 0,2-0,4 мкм почти не зависит от частоты (25-300 Гц). Это меньше
   отсчёта, работе не мешает. Широкие горбы - та же периодика, размазанная неравномерностью скорости.
   Вероятнее всего, это погрешность интерполяции линейки (штрих типично 20 мкм; даташит Hymsean не найден). Электрический
   период мотора (4 полных шага = 20 мкм) полностью не исключён.
2. **Оборот шпильки** (около 1 мм, по спектру 1,02). Амплитуда ~4 / 4,7 / 15 / 18 мкм на 60 / 120 / 180 / 240 мм/мин;
   на 30 мм/мин оборот - это 0,5 Гц, ниже диапазона скрипта. Зависит амплитуда от скорости или от места на шпильке,
   **неизвестно**; от этого зависит, годится ли таблица компенсации.
3. **Скачок** на 240 мм/мин, 1,07 с: каретка разом отстала на ~35 мкм (меньший случай на 2,2 с). Причина неизвестна.
4. **Резонансов не видно.** Предположение ассистента о собственной частоте мотора около 200 Гц не подтвердилось.
