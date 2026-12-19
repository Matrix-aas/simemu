# A SIMOS18.1 engine start in SimEmu

[English video](sc8s50-en.mp4?raw=true) · [Видео на русском](sc8s50-ru.mp4?raw=true) · [Studio CSV](sc8s50.csv?raw=true) · [Русский](#русский)

SimEmu v0.1.2 ran the SC8S50 ECU firmware with the `golf7_gti` build (EA888 Gen3 CHHB, IS20). This is a warm start with the selector in P and no TCU firmware. The engine is simulated. The video is a custom visualization of the Studio recording with synthesized engine-bay audio from the same run. Audio peaks were limited for playback.

- **Top chart** compares the crankshaft speed in the physical model (`plant.rpm`) with the engine speed reported by the ECU (`ram.N_SAE`). Their respective peaks were 4,048.8 rpm at 10.35 s and 4,026.75 rpm at 10.37 s. These are two readings in one simulation. Their agreement does not establish accuracy against a vehicle.
- **Bottom chart** shows three pedal inputs of 35%, 60% and 85%. Check 8.73 and 9.26 s. The pedal is at 60% in both samples, yet the throttle position changes from 89.7% to 9.5%.

Open `sc8s50.csv` in a spreadsheet or import it in Studio's recorder. It contains 1,601 samples at 10 ms intervals, trimmed to 16 seconds and rebased to zero. Values are rounded to at most three decimals. The last three channels show manifold pressure (kPa), turbo speed (rpm) and mass airflow (kg/h).

To capture a similar run, use your own supported SC8S50 image, select the Golf 7 GTI build and load the SC8S50 RAM Watch preset. Record `plant.rpm`, `ram.N_SAE`, `driver.pedal_pct` and `plant.throttle_pct` while starting the engine and applying three short pedal inputs. The timing depends on your inputs.

[synthetic.csv](synthetic.csv?raw=true) is a separate, artificial SimosTools-style example for `log-report`. It has 241 samples at 20 Hz. It contains no vehicle measurements or output from the video run.

## Русский

В SimEmu v0.1.2 запущена прошивка ЭБУ SC8S50 с профилем `golf7_gti` (EA888 Gen3 CHHB, IS20). Двигатель модели прогрет, селектор в P, прошивка коробки отсутствует. Для ролика графики построены по записи Studio. Звук моторного отсека синтезирован в том же сеансе. Пики громкости ограничены.

- **Верхний график** сопоставляет обороты коленвала модели (`plant.rpm`) и показания ЭБУ (`ram.N_SAE`). Пики составили 4 048,8 об/мин на 10,35 с и 4 026,75 об/мин на 10,37 с соответственно. Оба канала относятся к одной симуляции. Для оценки точности относительно автомобиля нужны отдельные измерения.
- **Нижний график** показывает три нажатия на газ до 35%, 60% и 85%. Сравните отсчёты на 8,73 и 9,26 с. В обоих случаях педаль на 60%, при этом положение дросселя меняется с 89,7% до 9,5%.

Откройте `sc8s50.csv` в табличном редакторе или импортируйте в регистратор Studio. В файле 1 601 отсчёт с шагом 10 мс. Время отсчитывается от начала выбранного 16-секундного фрагмента. Значения округлены до трёх знаков после запятой. Последние три канала показывают давление во впускном коллекторе в кПа, обороты турбины в об/мин и массовый расход воздуха в кг/ч.

Чтобы повторить опыт со своим совместимым образом SC8S50, выберите профиль Golf 7 GTI и загрузите набор переменных SC8S50 в RAM Watch. Запишите `plant.rpm`, `ram.N_SAE`, `driver.pedal_pct` и `plant.throttle_pct` во время запуска двигателя и трёх коротких нажатий на газ. Временные отметки зависят от ваших действий.

[synthetic.csv](synthetic.csv?raw=true) — отдельный учебный пример для `log-report` в формате SimosTools. В нём 241 искусственно сформированный отсчёт с частотой 20 Гц. Данные автомобиля и записи из ролика в этом файле отсутствуют.
