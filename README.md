# Robot autonom pentru maparea și explorarea unei încăperi utilizând LIDAR

Proiect de diplomă — Facultatea de Electronică, Telecomunicații și Tehnologia Informației,
Universitatea Națională de Știință și Tehnologie POLITEHNICA București (programul RST), 2026.

Autor: **Potîng I.O. Ștefan-Daniel** (441D)
Conducător științific: Ș.L. dr. ing. Georgian Nicolae

## Descriere

Robot mobil autonom care percepe mediul cu un senzor LiDAR 2D, detectează obstacolele și ia
decizii locale de evitare, rulând complet pe un microcontroler STM32. Datele procesate sunt
transmise către un calculator, unde o aplicație Python le vizualizează în timp real (radar +
hartă de ocupare).

Fluxul datelor senzoriale este unidirecțional: **LiDAR → STM32 → PC**.

### Componente hardware
- Placă de dezvoltare **STM32 Nucleo-L476RG** (ARM Cortex-M4F)
- Senzor LiDAR **M1C1 Mini V2** (CSPC), 360°, 5 Hz, protocol binar `0xAA 0x55`, 153600 baud
- Platformă mobilă **BOE Shield-Bot** (Parallax) cu 2 servomotoare cu rotație continuă #900-00008
- Alimentare: suport de 5 baterii AA

## Structura repository-ului

```
licenta-robot-lidar/
├── firmware-stm32/     Firmware-ul embedded (proiect STM32CubeIDE, C / HAL)
└── lidar-python/       Aplicația de vizualizare și analiză (Python)
```

---

## firmware-stm32/

Proiect STM32CubeIDE pentru STM32L476RG. Codul propriu se află în `Core/Src` și `Core/Inc`,
organizat modular:

| Modul              | Rol                                                                 |
|--------------------|---------------------------------------------------------------------|
| `lidar_parser`     | Decodifică cadrele binare `0xAA 0x55`, populează ring buffer-ul lock-free |
| `robot_navigation` | Evaluează zonele de obstacol (față/stânga/dreapta) și decide comanda |
| `motor_control`    | Inițializează TIM2/TIM3, generează PWM 50 Hz pentru servomotoare     |
| `mission_logger`   | Înregistrare binară în RAM (32 KB) pentru analiză post-run           |
| `mission_stream`   | Transmisie selectivă a datelor către PC prin USART2 (dezactivat implicit) |
| `main.c`           | Inițializare sistem + bucla principală de control la 20 Hz           |

Detalii de implementare:
- Recepție LiDAR pe **USART1** (153600 baud, 8N1) prin **DMA1 Channel 5**, buffer circular 256 B
- Telemetrie spre PC pe **USART2** (115200 baud) în format text (`printf` redirecționat)
- PWM servomotoare pe **PA5** (TIM2_CH1, stânga) și **PA6** (TIM3_CH1, dreapta), ARR=19999

### Build
1. Deschide `firmware-stm32` în **STM32CubeIDE** (File → Open Projects from File System…).
2. Configurația perifericelor este în `licenta.ioc` (editabilă cu STM32CubeMX).
3. Build (Project → Build) și flash pe placa Nucleo prin ST-Link (un singur cablu USB).

> Folderul de build (`Debug/`) nu este inclus — se regenerează automat la compilare.

---

## lidar-python/

Aplicație modulară de recepție, procesare și vizualizare a datelor LiDAR de pe PC.

### Pachetul `lidar/`
| Fișier              | Rol                                                          |
|---------------------|--------------------------------------------------------------|
| `serial_reader.py`  | Citirea datelor de pe portul serial                          |
| `frame_parser.py`   | Decodificarea cadrelor binare M1C1 (`0xAA 0x55`)             |
| `scan_buffer.py`    | Organizarea punctelor în celule unghiulare                   |
| `occupancy_grid.py` | Construirea hărții de ocupare 2D                             |
| `avoidance.py`      | Validarea pe PC a logicii reactive de evitare                |

### Scripturi (rădăcina `lidar-python/`)
- `main.py` — dump hex brut de pe portul serial (verificarea conexiunii)
- `visualize_live.py` — vizualizare radar în timp real
- `visualize_occupancy.py` — hartă de ocupare în timp real
- `visualize_avoidance.py` — vizualizare a deciziei de evitare
- `visualize_trajectory.py` — traiectoria estimată prin dead reckoning
- `validate_data.py`, `avoidance_timeline.py`, `detection_rate_chart.py` — analiză și grafice pentru teză
- `diagnose_frames.py`, `dump_frames.py`, `extract_distances.py`, `debug_angles.py` — utilitare de depanare

### Cerințe
- Python 3.x
- `pyserial`, `numpy`, `matplotlib`

```bash
pip install pyserial numpy matplotlib
```

### Rulare
```bash
cd lidar-python
python main.py --port COM14 --baud 153600        # verificare conexiune (dump hex)
python visualize_live.py                          # vizualizare radar în timp real
```
> Portul implicit este `COM14`; ajustează `--port` în funcție de sistemul tău.

### Date de test
- `lidar_validation_data.csv`, `run_log.csv` — date înregistrate în timpul testelor
- `detection_rate.png`, `trajectory.png` — figuri generate, folosite în lucrare

---

## Licență / note

Proiect realizat în scop educațional, ca lucrare de diplomă. Documentația tehnică a senzorului
M1C1 Mini V2 aparține producătorului CSPC și nu este inclusă în acest repository.
