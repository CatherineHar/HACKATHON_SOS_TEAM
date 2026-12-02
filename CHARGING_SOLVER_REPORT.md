# Отчёт: C++ солвер для слоя зарядки (вводная для коллеги)

**Дата:** 2026-12-02
**Цель:** описать, что нужно реализовать в C++ солвере для кейсов с зарядкой
(аналог [`solver_v2.cpp`](solver_v2.cpp:1)), какие идеи использовать (A*, hill
climbing), как устроена модель, какой формат вывода и как это стыкуется с
визуализатором.

---

## 0. TL;DR

- Есть **отдельный слой зарядки** `benchmarks_charging/` (Python): генератор,
  оценщик, солверы, тесты. Общий `benchmarks_v2/` не тронут.
- Нужен **C++ солвер** `solver_charging.cpp` по образцу [`solver_v2.cpp`](solver_v2.cpp:1):
  тот же стиль (свой JSON-парсер, time-dependent A*, симуляция с онлайн-перепланированием),
  но с моделью зарядки.
- Ключевое отличие модели: **фургон не ждёт зарядку**. Он сдаёт разряженные в депо,
  едет по другим делам и **возвращается за заряженными позже**.
- Выход: `<solution>.json` (решение для оценщика) + `<solution>.reroutes.json`
  (лог перестроек для визуализатора) — как в base mode.
- Визуализатор уже поддерживает режим **Advanced · charging**; auto-solve убран,
  решение загружается файлом.

---

## 1. Контекст задачи

### 1.1. Что уже есть

| Артефакт | Назначение |
|---|---|
| [`benchmarks_charging/generate_charging.py`](benchmarks_charging/generate_charging.py:1) | генератор кейсов с зарядкой (расширяет v2) |
| [`benchmarks_charging/charging_benchmark.py`](benchmarks_charging/charging_benchmark.py:1) | **эталонный оценщик** (Python) — истина в последней инстанции |
| [`benchmarks_charging/charging_solver.py`](benchmarks_charging/charging_solver.py:1) | Python-солверы: `greedy_charging`, `smart_charging` |
| [`benchmarks_charging/run_charging.py`](benchmarks_charging/run_charging.py:1) | прогон набора → CSV |
| [`benchmarks_charging/test_charging.py`](benchmarks_charging/test_charging.py:1) | тесты |
| [`vizualizator.html`](vizualizator.html:1) | визуализатор, режим **Advanced · charging** |
| [`CHARGING_REPORT.md`](CHARGING_REPORT.md:1) | отчёт по дизайну слоя зарядки |

### 1.2. Что нужно сделать

Написать `solver_charging.cpp` — C++ солвер, который:

1. читает кейс зарядки (JSON);
2. строит план: какие станции посещать, сколько разряженных забрать, куда
   сдать на зарядку, куда доставить заряженные;
3. маршрутизирует фургоны по графу (time-dependent A* с учётом перекрытий);
4. **не ждёт** зарядку: сдал в депо → уехал → вернулся позже;
5. пишет `<solution>.json` и `<solution>.reroutes.json`.

---

## 2. Модель зарядки (что именно моделируем)

### 2.1. Станции и депо

**Станция** (парковка) хранит:

| Поле | Значение |
|---|---|
| `available` | всего самокатов |
| `low` | из них разряженных (нужна зарядка) |
| `target` | сколько самокатов должно быть к дедлайну |

`charged = available - low`.

**Депо** (зарядная станция) — **отдельный узел карты** (не станция):

| Поле | Значение |
|---|---|
| `slots` | сколько самокатов заряжается одновременно |
| `charge_minutes` | время полной зарядки |

### 2.2. Действия фургона

| Действие | Где | Смысл |
|---|---|---|
| `pickup_low` | станция | забрать разряженные |
| `pickup_charged` | станция или депо | забрать заряженные |
| `drop_low` | депо | поставить на зарядку |
| `drop_charged` | станция | доставить заряженные |

### 2.3. Цель

К дедлайну каждая станция имеет `target` самокатов, **все заряжены**
(`low_left = 0`). Метрики: `unmet_target`, `low_left`, `makespan_minutes`,
`distance_km`, `complete`.

### 2.4. Модель зарядки в оценщике (важно!)

Зарядная станция моделируется как **параллельная машина**:

- у депо `slots` «слотов»; каждый слот освобождается в своё время;
- когда фургон сдаёт `n` разряженных в момент `t`, каждый самокат занимает
  самый ранний свободный слот: `start = max(t, slot_free)`,
  `finish = start + charge_minutes`, `slot_free = finish`;
- когда фургон забирает `n` заряженных в момент `t`, он берёт из готовых
  (с `finish <= t`); **если готовых меньше — фургон ждёт** до готовности.

**Следствие:** если фургон вернётся в депо позже `finish`, ожидания нет.
Именно это и нужно использовать (см. §4.3).

Эталонная реализация: [`_start_charging()`](benchmarks_charging/charging_benchmark.py:143),
[`_take_charged()`](benchmarks_charging/charging_benchmark.py:155),
[`evaluate_charging()`](benchmarks_charging/charging_benchmark.py:196).

---

## 3. Формат данных

### 3.1. Входной кейс (расширение v2)

```json
{
  "version": 2,
  "id": "easy_night_s11",
  "period": "night",
  "deadline_minutes": 540,
  "nodes": [{"id": "n000", "x_km": 0.0, "y_km": 0.0}],
  "edges": [{"id": "n000_n001", "from": "n000", "to": "n001",
             "distance_km": 0.93,
             "travel_minutes": {"morning": 2.89, "daytime": 2.05, "evening": 2.3, "night": 1.72}}],
  "stations": [{"id": "s000", "node_id": "n000", "available": 22, "target": 14, "low": 7}],
  "charging_stations": [{"id": "c000", "node_id": "n002", "slots": 30, "charge_minutes": 45}],
  "trucks": [{"id": "v0", "start_node_id": "n005", "capacity": 10, "initial_load": 0}],
  "events": [{"at_minute": 2, "edge_ids": ["n004_n005", "n005_n004"]}],
  "charging": {"battery_full_km": 50, "battery_low_km": 10, "rental_minutes": 11, "charge_minutes_full": 45}
}
```

Отличия от v2: у станций есть `low`; добавлены `charging_stations` и блок `charging`.

### 3.2. Выходное решение

```json
{
  "routes": [
    {"truck_id": "v0", "stops": [
      {"station_id": "s000", "pickup_low": 5},
      {"station_id": "c000", "drop_low": 5},
      {"station_id": "s003", "drop_charged": 5},
      {"station_id": "c000", "pickup_charged": 5}
    ]}
  ]
}
```

- В остановке допустимы только `station_id`, `pickup_low`, `drop_low`,
  `pickup_charged`, `drop_charged` и опциональный `edge_ids`.
- `station_id` — id станции **или** депо.
- `edge_ids` — фактический путь до остановки (как в v2).

### 3.3. Лог перестроек (для визуализатора)

```json
{
  "reroutes": [
    {"at_minute": 2.0, "truck_id": "v0", "node_id": "X", "station_id": "c000",
     "closed_edge_ids": ["X_D", "D_X"], "old_edge_ids": ["X_D"], "new_edge_ids": ["X_C", "C_D"]}
  ]
}
```

Формат идентичен base mode (см. [`VIZUALIZATOR_GUIDE.md`](VIZUALIZATOR_GUIDE.md:167)).

---

## 4. Алгоритм

### 4.1. Маршрутизация: time-dependent A*

Переиспользуйте [`time_dependent_astar()`](solver_v2.cpp:391) из
[`solver_v2.cpp`](solver_v2.cpp:1) **как есть** — он уже:

- ищет самый быстрый путь с учётом `travel_minutes[period]`;
- учитывает перекрытия (`close_at` или `closed_now`);
- возвращает `edge_ids`, `arrival_min`, `added_km`.

Для зарядки он не меняется: и станции, и депо — это узлы графа.

### 4.2. Планирование: hill climbing по «заданиям»

**Задание (job)** — самодостаточный блок остановок, после которого фургон снова
пуст. Примеры:

- низкое задание: `pickup_low(s) → drop_low(c) → pickup_charged(c) → drop_charged(r)`;
- излишек: `pickup_charged(s) → drop_charged(r)`.

Так как задание самодостаточно, его можно **переносить между фургонами** и
**переставлять** без нарушения валидности (проверяется оценщиком).

**Схема:**

1. **Жадный старт** (как [`greedy_charging()`](benchmarks_charging/charging_solver.py:33)):
   фургон с наименьшим временем собирает разряженные с ближайших станций,
   везёт в ближайшее депо, забирает заряженные, развозит по ближайшим станциям
   с дефицитом; излишки — так же.
2. **Локальный поиск** (hill climbing):
   - перенос задания в другой фургон;
   - 2-opt по порядку заданий внутри фургона;
   - принимать только валидные улучшения (оценщик + целевая функция).

**Целевая функция** (по заданию, слайд 23 — минимизировать пробег):

- `pareto` (рекомендуется): улучшать, **не ухудшая** другую метрику;
- `distance`: `(distance_km, makespan_minutes)`;
- `makespan`: `(makespan_minutes, distance_km)`;
- `balanced`: `distance_km + makespan_minutes`.

Референс: [`smart_charging()`](benchmarks_charging/charging_solver.py:158).

### 4.3. Ключевое: не ждать зарядку (no-wait depot)

Сейчас Python-солвер сдаёт разряженные и **сразу** забирает заряженные (ждёт
`charge_minutes`). Нужно иначе:

1. фургон сдаёт разряженные в депо (`drop_low`) в момент `t`;
2. **уезжает** выполнять другие задания (сбор/доставка в других местах);
3. **возвращается** в депо позже, когда `finish = t + charge_minutes` уже прошёл;
4. забирает заряженные (`pickup_charged`) **без ожидания**;
5. развозит их по станциям.

**Как это планировать:**

- при сдаче в депо запоминайте `ready_time = t + charge_minutes` (с учётом
  слотов — см. §2.4);
- в расписании фургона ставьте `pickup_charged` **после** `ready_time`;
- между `drop_low` и `pickup_charged` вставляйте другие задания, чтобы фургон
  не простаивал.

**Проверка:** оценщик сам заставит фургон ждать, если он придёт раньше
`ready_time`. Поэтому в решении достаточно, чтобы `pickup_charged` шёл позже —
и ожидания не будет.

**Псевдокод планировщика с no-wait:**

```
для каждого депо c: ready[c] = []   // список (finish_time, count)

пока есть работа:
    выбрать фургон t и следующее действие:
      - если у t есть разряженные в кузове и рядом депо:
            drop_low(c, n); ready[c].push(t + charge_minutes, n)
      - иначе если у t есть заряженные в кузове и есть станция с дефицитом:
            drop_charged(r, n)
      - иначе если в депо c есть готовые (finish <= now) и есть дефицит:
            pickup_charged(c, n)
      - иначе если есть станция с разряженными:
            pickup_low(s, n)
    обновить позицию/время фургона через A*
```

### 4.4. Онлайн-перепланирование (как в v2)

Переиспользуйте [`simulate_dynamic()`](solver_v2.cpp:701): во время движения
приходит событие перекрытия → если остаток пути задет, вызвать A* заново и
записать в лог `reroutes`. Для зарядки логика та же, только остановки имеют
действия зарядки.

---

## 5. Формат вывода и интеграция

### 5.1. Файлы

```
solver_charging.exe <case.json> <solution.json>
```

Пишет **два** файла:

- `<solution>.json` — решение (формат §3.2), подаётся в оценщик;
- `<solution>.reroutes.json` — лог перестроек (§3.3), подаётся в визуализатор.

### 5.2. Проверка оценщиком

```bash
python benchmarks_charging/charging_benchmark.py evaluate \
    benchmarks_charging/cases/easy_night_s11.json my_solution.json
```

Ожидается `"complete": true`, `low_left: 0`, `unmet_target: 0`.

### 5.3. Визуализатор

1. Открыть [`vizualizator.html`](vizualizator.html:1).
2. Режим **Advanced · charging** (переключается автоматически при загрузке кейса
   с `charging_stations`).
3. Загрузить **📂 Case JSON** = `benchmarks_charging/cases/<case>.json`.
4. Загрузить **🚚 Solution JSON** = `my_solution.json`.
5. (Опционально) **⟳ Reroute log** = `my_solution.reroutes.json`.
6. **▶ Start**.

На карте: депо (фиолетовый круг с ⚡), фиолетовые кольца и бейдж `⚡N` у станций
с разряженными, метрика **Low left (charging)**, действия `+N low / −N low /
+N chg / −N chg` в маршрутных листах.

---

## 6. Скелет C++ (отправная точка)

Структуры и функции, которые нужно добавить к [`solver_v2.cpp`](solver_v2.cpp:1):

```cpp
struct Charger {
    int idx = 0;
    std::string id;
    int node_idx = -1;
    int slots = 1;
    double charge_minutes = 60.0;
};

// станция: добавьте поле low
struct Station {
    // ... как в v2 ...
    int low = 0;   // разряженные
};

// действие остановки
enum class Act { PickupLow, DropLow, PickupCharged, DropCharged };

struct CStop {
    std::string station_id;   // станция или депо
    Act act = Act::PickupLow;
    int count = 0;
    std::vector<std::string> edge_ids;
};

struct CRoute {
    std::string truck_id;
    std::vector<CStop> stops;
};

// состояние депо (параллельная машина)
struct ChargerState {
    std::vector<double> slot_free;      // размер = slots
    std::vector<std::pair<double,int>> batches; // (finish_time, count)
};

// планировщик: жадный старт + hill climbing по заданиям
std::vector<CRoute> plan_charging(const CaseV2& c);

// симуляция с A* и онлайн-перепланированием (аналог simulate_dynamic)
std::vector<CRoute> simulate_charging(const CaseV2& c,
                                      const std::vector<CRoute>& plan,
                                      std::vector<RerouteLog>& log);

// запись решения и лога
bool write_charging_solution(const std::string& path, const std::vector<CRoute>& routes);
bool write_reroutes(const std::string& path, const std::vector<RerouteLog>& log); // уже есть
```

**Парсер JSON** — переиспользуйте [`JReader`](solver_v2.cpp:183) / [`JStore`](solver_v2.cpp:148).
Добавьте чтение `charging_stations` и `low` у станций.

**A*** — переиспользуйте [`time_dependent_astar()`](solver_v2.cpp:391) без изменений.

---

## 7. Пошаговый план реализации

1. **Расширить парсер**: читать `charging_stations` и `low` у станций.
2. **Добавить структуры** `Charger`, `CStop`, `CRoute`, `ChargerState`.
3. **Реализовать жадный старт** `plan_charging()` (порт
   [`greedy_charging()`](benchmarks_charging/charging_solver.py:33)).
4. **Добавить no-wait**: при `drop_low` запоминать `ready_time`; ставить
   `pickup_charged` позже; между ними — другие задания.
5. **Добавить hill climbing**: перенос/перестановка заданий, приём только
   валидных улучшений (порт [`smart_charging()`](benchmarks_charging/charging_solver.py:158)).
6. **Реализовать симуляцию** `simulate_charging()` с A* и логом `reroutes`
   (порт [`simulate_dynamic()`](solver_v2.cpp:701)).
7. **Реализовать запись** решения (формат §3.2) и лога (§3.3).
8. **Проверить** на контрольных кейсах `benchmarks_charging/reference/` и на
   сгенерированных; сверить с Python-оценщиком.

---

## 8. Критерии приёмки

- [ ] `solver_charging.exe <case> <sol>` пишет `<sol>.json` и `<sol>.reroutes.json`.
- [ ] `python benchmarks_charging/charging_benchmark.py evaluate <case> <sol>` →
      `"complete": true`, `low_left: 0`, `unmet_target: 0`.
- [ ] Фургоны **не ждут** зарядку: между `drop_low` и `pickup_charged` есть
      другие остановки (проверяется по маршрутному листу).
- [ ] Метрики не хуже Python-`greedy` (по `distance_km` и `makespan_minutes`).
- [ ] Визуализатор в режиме Advanced показывает маршруты и действия зарядки.
- [ ] Лог `reroutes` заполняется при перекрытиях (как в base mode).

---

## 9. Риски и подводные камни

- **Слоты депо**: при переполнении самокаты ждут очереди — учитывайте при
  расчёте `ready_time` (см. §2.4).
- **Валидность при перестановке**: переносите только **целые задания**
  (самодостаточные блоки), иначе оценщик отклонит решение.
- **Дедлайн**: `arrival > deadline_minutes` → ошибка. Следите за временем.
- **Формат решения строгий**: только разрешённые поля в остановке.
- **Не смешивайте** решения с `edge_ids` и без них в одной таблице
  (см. [`uniform_rules_for_everyone.txt`](uniform_rules_for_everyone.txt:26)).

---

## 10. Референсы

- Модель и оценщик: [`charging_benchmark.py`](benchmarks_charging/charging_benchmark.py:1)
- Python-солверы: [`charging_solver.py`](benchmarks_charging/charging_solver.py:1)
- Генератор: [`generate_charging.py`](benchmarks_charging/generate_charging.py:1)
- Дизайн слоя: [`CHARGING_REPORT.md`](CHARGING_REPORT.md:1)
- Формат и запуск: [`benchmarks_charging/README.md`](benchmarks_charging/README.md:1)
- Визуализатор: [`VIZUALIZATOR_GUIDE.md`](VIZUALIZATOR_GUIDE.md:1)
- База (v2): [`solver_v2.cpp`](solver_v2.cpp:1), [`benchmarks_v2/benchmark.py`](benchmarks_v2/benchmark.py:1)
