# mpc_tuning — ottimizzazione dei parametri del costo MPC

Cerca i parametri della funzione costo dell'MPC (più il grip del profilo di velocità) che **minimizzano il tempo sul giro** senza testacoda, usando come simulatore offline il testbed con la **pianta laterale identificata** sul simulatore reale (`Iz ≈ 780 kg·m²`, rilassamento gomma anteriore `σf ≈ 0.58 m`). È l'unico modello offline che riproduce i testacoda reali.

**Calibrazione:** con `mpc_w_ey=5, mpc_w_course=8, mpc_w_du=90, grip_scale=0.795` il testbed fa **108.8 s** al 3° giro su `traj_filo3`, contro **107 s** in pista (scarto ~1.7%).

## File

| File | Cosa fa |
|---|---|
| `testbed_tune.cpp` | Testbed 500 Hz (veicolo, attuatori, freni, cambio) con pianta identificata, override `chiave=valore` dei parametri e riga finale `RESULT {json}` |
| `build.sh` | Compila il testbed contro i sorgenti **attuali** di `sim_challenge_base_software/control` |
| `tune_mpc.py` | Ottimizzatore CMA-ES con valutazione robusta su 4 varianti di pianta in parallelo |

## Uso (dentro il container)

```bash
docker exec -it sim_challenge_container bash
```

```bash
cd /home/mbb/sim_challenge/mpc_tuning && ./build.sh
```

```bash
nohup python3 tune_mpc.py --gens 30 > tuning.log 2>&1 &
```

```bash
tail -f tuning.log
```

- ~40–45 s per generazione con 18 processi: **30 generazioni ≈ 20–25 min**
- `--resume --gens 20` riprende dallo stato salvato (`cma_state.json`)
- `--traj /percorso/traj.csv` cambia traiettoria (default `traj_filo3.csv`)
- `--validate best.json` rivaluta un set di parametri (6 giri su `traj_filo3` + 3 giri su `optimal.csv`)

## Cosa ottimizza

| Parametro | Intervallo | Partenza (1'47") |
|---|---|---|
| `mpc_w_ey` | 1 – 40 (log) | 5 |
| `mpc_w_course` | 2 – 64 (log) | 8 |
| `mpc_w_yaw` | 0.5 – 20 (log) | 3 |
| `mpc_w_du` | 20 – 300 (log) | 90 |
| `grip_scale` | 0.70 – 0.95 | 0.795 |
| `brake_grip_scale` | 0.80 – 1.00 | 0.95 |
| `mpc_alpha_r_limit` | 0.060 – 0.100 rad | 0.088 |

Fisso: `use_csv_speed = true` (come in pista). Per aggiungere/togliere parametri modificare la lista `PARAMS` in `tune_mpc.py` (i nomi ammessi sono in `dmap` dentro `testbed_tune.cpp`).

## Funzione obiettivo

Per ogni candidato si simulano **5 giri** (l'ILC alza la velocità a ogni giro: con 3 giri l'ottimizzatore trovava set che si giravano al 4°) su **4 scenari di pianta**:

| Scenario | Iz | σf | σr | grip post. |
|---|---|---|---|---|
| nominale | 780 | 0.58 | 0.10 | 1.00 |
| Iz_basso | 700 | 0.50 | 0.05 | 1.00 |
| Iz_alto | 900 | 0.70 | 0.20 | 1.00 |
| grip_-3% | 780 | 0.58 | 0.10 | 0.97 |

Costo di una prova = media dei giri 2…5 + penalità (0.05 s per campione con ruota sulla linea bianca, 5 s/° di `|α_r|` oltre 5.5°, 0.5 s/mrad di oscillazione a 4 Hz oltre 6 mrad). Un testacoda costa sempre 200–300 s. Costo aggregato = ½·media + ½·caso peggiore sui 4 scenari (robustezza).

## Output

- `best.json` — miglior set con costi per scenario
- `best_ros2_param_set.sh` — comandi `ros2 param set` da lanciare con il controllore in esecuzione
- `best_parameters.yaml.txt` — righe da copiare in `param/parameters.param.yaml`
- `history.jsonl` — tutti i candidati valutati

## Avvertenze

- Il testbed è un modello: **verificare sempre il miglior set in pista** con `sim_logger.py` prima di adottarlo.
- Il controllore usa ancora `Iz = 1326.3` (lo scenario lo riproduce con `CTRL_IZ`); se si cambia il modello del controllore, ricompilare con `./build.sh` e rilanciare.
- Prova di 2 generazioni (07/12/2026): costo da 195.6 (il set da 1'47" si gira nello scenario `Iz_basso` al 5° giro) a **110.2**, con 6 giri puliti in tutti e 4 gli scenari e oscillazione a 4 Hz scesa a 1.3–1.8 mrad.
