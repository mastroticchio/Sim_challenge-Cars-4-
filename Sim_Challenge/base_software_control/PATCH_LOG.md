# Controller Patch & Release Log (`base_software_control`)

Registro cronologico e incrementale di tutte le patch, correzioni e migliorie applicate al controllore autonomo per **SimChallenge 2026 (Yas Marina)**. Da aggiornare ad ogni modifica del pacchetto `control/`.

---

## v4.6 — 2026-12-14 (Integrazione bug-fix/pulizie v4.6 con salvaguardie di sicurezza)

- **Adottate tutte le migliorie di codice da `fe26d27`**: warm-start frazionario primal/dual (`std::lerp`, `shift = dt_ctrl / dt_mpc`), riuso di `warm_states` a `rti == 0`, reset duale ADMM se `!qp_converged`, ricalcolo `pred_alpha_r_peak` dopo `u_cmd`, proiezione sequenziale dei bound QP su `u_bar`, `TyreCapacity(...)` condivisa tra FF e rollout, derivata metrica Frenet `Ac(1,0)` saturata, rimozione `Threads::Threads` e variabili morte, esposizione dei 5 pesi MPC aggiuntivi live, aggiunta `tests/mpc_smoke.cpp`.
- **Salvaguardie mantenute rispetto al commit grezzo `fe26d27`**:
  - Floor `>= 0.0` su `Cf_tan` / `Cr_tan` in `lateral_mpc.cpp` (tangente piatta post-picco: evita autovalori instabili nell'LTV oltre il picco gomma).
  - Mantenuto `grip_scale: 0.900` e `brk_margin` trail-braking `0.82` di default per conservare margine di sicurezza contro variazioni di attrito/meteo in gara.

---

## v4.5-M1-clean — 2026-12-11 (Identificazione grey-box strutturata `idpipe`, MPC 7-stati con rilassamento gomme e semplificazione codebase)

**In pista (`traj_filo5.csv`, simulatore reale Yas Marina)**:
- **`grip_scale = 0.90`** (`run_20261211_074341.csv`, 5 giri): miglior giro **`104.554 s` (`1'44.55''`)**, giri lanciati `104.580 / 104.560 / 104.554 s` (`σ = 0.011 s`), **0 testacoda**, **0.000% track limits**, oscillazione sterzo 3.5–5.5 Hz **`0.60 mrad`** vs `2.09 mrad` della baseline `v4.4.5` (`run_20261207_230744.csv`, `105.372 s`) → **`-0.818 s/giro`** e **oscillazione ridotta di 3.5×**.
- **Sweep live `grip_scale`** (`run_20261211_082802.csv`, 7 giri, tutti `0` testacoda e `0.000%` track limits): `0.93` → **`104.092 s`** (`0.66 mrad`), `0.95` → **`103.860 s`** (`0.73 mrad`), `0.97` → **`103.728 s`** (`0.73 mrad`, `-1.644 s` sulla `v4.4.5`). Fissato **`grip_scale: 0.90`** di default in YAML per mantenere margine di sicurezza rispetto a possibili variazioni di attrito/meteo in gara.

**Motivazione**:
- La campagna di identificazione ad anello aperto sul simulatore reale (`idcampaign_20261210_204745.csv`, 44 manovre, 2.54M campioni a 500 Hz) ha mostrato che il modello grey-box con rilassamento gomme (`Iz = 772.5 kg·m²`, `σf = 0.470 m`, `σr = 0.385 m`, Pacejka Stage 03+05, `steer_delay = 52 ms`, `steer_tau = 16 ms`) abbatte l'errore di fase FRF `δ → r` da **30.8° a 5.7°** e l'errore di predizione a 1 s del **42–52%**.
- Nel confronto A/B controllato, un approccio Black-Box puro (`M2`) è stato scartato in open-loop (50% errore FRF e segno errato oltre picco) e un residuo Hybrid (`M3`) è stato scartato in closed-loop (`run_20261211_080448.csv`: 6–7 spin, `9.88 mrad` per Jacobiani locali non regolarizzati).

**Modifiche principali**:
- **`LateralMpc` 7-stati** (`include/control/lateral_mpc.hpp`, `src/lateral_mpc.cpp`): stati `[e_y, e_psi, v_y, r, delta, Fyf, Fyr]` con aggiornamento esponenziale esatto del rilassamento gomme, osservatori interni `Fyf_est_/Fyr_est_`, Jacobiani analitici `7×7` a 4 substep Crank-Nicolson (`10 ms`). Rimossi `kCmono = 1.32`, `comb_scale` euristico e damping artificiale `v_damp`.
- **Semplificazione codebase** (`racing_controller.*`, `control_node.*`, `datatypes.hpp`, `param/*.yaml`): rimossi il fallback PID laterale, l'intero blocco ILC (`LoadIlcInitFile`, bin 20 m) e il thread asincrono di rebuild profilo (~450 righe rimosse; `parameters.param.yaml` ridotto da 61 a 49 parametri). Pesi MPC puliti (`w_ey 5.0`, `w_course 14.0`, `w_yaw 10.0`, `w_du 25.0`).
- **Backup baseline `v4.4.5`**: salvato fuori workspace in `~/sim_challenge/backups/control/control_backup_v445_20261211` con `COLCON_IGNORE`.

---

## v4.4.5 — 2026-12-07 (Revisione dei fix v4.4.4 con A/B sul testbed: ripristinati LON-3 lato trazione e LON-7)

**In pista**: secondo giro **1:45.42** (prova dell'utente su `traj_filo5` con ILC iniziale; nessun log registrato), contro 1:45.41 della v4.4.3: nessuna regressione.

**Motivazione**: la v4.4.4 (sotto) applicava tutti i fix scritti da Gemini per le 26 criticità (`MPC-1..6`, `PROF-1..5`, `LON-1..9`, `ROS-1..6`, file `Critical Issues Report.md`). Ogni fix è stato rivisto sul codice e valutato con un A/B sul testbed con la pianta identificata: `traj_filo5`, `REAL_GEARBOX`, 4 scenari (nom / Iz 700 / Iz 900 / grip post. −3%), con ILC iniziale (6 giri) e con ILC da 1.0 (8 giri).

**Risultato dell'A/B sulla v4.4.4**: stabilità invariata (0 testacoda, 0 contatti con la linea bianca, 4 Hz 1.2–1.4 mrad), ma **+0.23 s/giro** con ILC iniziale (105.22 → 105.45 s nello scenario nominale) e +0.13 s con ILC da 1.0. La bisezione attribuisce la perdita a due fix:
- **LON-3, lato trazione** (integrale bloccato a pedale ≥ 0.999 o con taglio TC/ESP): **−0.19 s/giro**. Metà viene dal pedale, metà dal TC.
- **LON-7** (carico posteriore nel TC calcolato a punto fisso invece che da `a_cmd`): **−0.06 s/giro**.
- I fix MPC-1..6 non cambiano il tempo sul giro. MPC-3 porta le iterazioni ADMM da ~33 a ~56 per passo; il tempo per passo resta sotto 1 ms in media.

### Adottati
- **MPC-1**: la box `alpha_f` resta dentro il tubo raggiungibile con i limiti di velocità sterzo, quindi niente QP infeasible e niente vincolo anti-sottosterzo saltato a grandi slip. `u_bar` viene proiettato sui limiti di rate tra un passo RTI e l'altro.
- **MPC-2**: warm-start ADMM. La riga `N+0` (sterzo assoluto `u_0`) ora parte da `u_1` precedente invece che dall'incremento `Δu_1`.
- **MPC-3**: il residuo duale ADMM è quello KKT, `‖ρ·Cᵀ·Δz‖∞ < 5e-3`.
- **MPC-4**: `w_em_hold_` decade anche in `low_speed_mode_`.
- **MPC-5**: clamp `dt_hist_` a [1e-4, 0.15] s e coda di ritardo non coperta integrata con `u_hist_[0]`. A 100 Hz `du_max_0` non cambia.
- **MPC-6**: con `dt_ctrl ≤ 1e-4` viene restituito il comando precedente, senza passi di sterzo a tempo nullo.
- **PROF-1**: lo step-up ILC richiede che entrambi i bin siano stati visitati.
- **PROF-2**: `LoadTrackBorders` scrive su buffer temporanei, fa una ricerca globale di fallback e rifiuta i bordi se la distanza supera 50 m, se ci sono valori non finiti o se la larghezza è < 2 m. Bordi reali: larghezza minima 10.7 m, caricati regolarmente.
- **PROF-3**: wrap di `s` in [0, L), limite |x|, |y| < 1e9 e indice dei bin ILC protetto.
- **PROF-4**: `LoadTrack` usa `kNominalDs` e non modifica lo stato se la validazione fallisce.
- **PROF-5 / ROS-2**: `LoadIlcInitFile` analizza i token con `strtod` e rifiuta NaN, Inf o testo. Header `racing_line=` e `track_length=` **obbligatori**.
- **LON-1**: flag `has_front_wheels` / `has_rear_wheels`, così una ruota bloccata (ω = 0) non spegne più ABS e `bias_adapt_`.
- **LON-2**: blocco delle scalate anche su rpm calcolati da `vx` e resync di `gear_cmd_` se la marcia non entra entro 0.6 s.
- **LON-3, solo lato frenata**: l'integrale non cresce in frenata quando ABS o tetti idraulici/di attrito saturano.
- **LON-4**: tetti idraulici dentro `Ff_cap`/`Fr_max`, così la forza tagliata passa all'altro asse. Il bias non si sposta indietro se il posteriore è vicino a `brake_rear_max`, e c'è protezione da bloccaggio posteriore nella banda ay 5–8 m/s².
- **LON-5**: con `vx < −0.5` niente gas, marcia 1 e freno simmetrico al 25%.
- **LON-6**: `rw_f_est_` filtrato fin dal primo campione, con clamp ±8% su `Rw_f`.
- **LON-8**: reset su riavvio simulazione prima di `SanitizeInput`. `ResetStates` azzera anche `last_valid_*`, `last_pedal_cmd_` e le stime dei raggi ruota.
- **LON-9**: pressioni freno accoppiate per asse e ≥ 0. `brake_eff_` non si aggiorna nei passi con `ax` o pressioni sostituiti.
- **ROS-1**: i default C++ (`ControllerParams`, `MpcConfig`, `VehicleModel`) coincidono con i valori YAML.
- **ROS-3**: log "Speed profile rebuilt" corretto, e i parametri vengono applicati anche prima del primo `/sim_out`.
- **ROS-4**: contatore di sequenza `/sim_out` per i messaggi con `stamp == 0`.
- **ROS-5**: range più stretti (`brake_front_max ≥ 5`, `upshift_rpm ≤ 8000`, `sim_out_timeout_s ≥ 0.02`) e controlli incrociati (`beta_cut < beta_cut_full`, timeout ≥ 1.5 periodi, target di scalata ≥ 1500 rpm). Vincoli fisici `vehicle.*` all'avvio.
- **ROS-6**: nome di default del nodo `base_software_control` (col launch non cambia niente), pub/sub creati dopo le validazioni, `#include` mancanti, dipendenze in `package.xml`, rimosso il blocco `CAR_NAME` da `CMakeLists.txt`.

### Non adottati (e perché)
- **LON-3, lato trazione**: resta la condizione v4.4.3. Il bias d'uscita è limitato a +2 m/s² (`lon_int_limit`) e validato in pista (18 giri, 0 testacoda). Bloccarlo costa 0.19 s/giro senza vantaggi misurabili di stabilità.
- **LON-7**: resta il carico posteriore calcolato da `a_cmd`. `tc_grip_scale` / `tc_grip_corner` sono stati tarati con questa formula; cambiarla senza ritarare costa 0.06 s/giro. Da rivalutare insieme a un ritaratura del TC.

### Validazione
- Build `colcon --symlink-install` nel container: OK. Compilazione `-Wall -Wextra -Wpedantic`: 0 warning.
- Testbed (filo5, ILC iniziale, cambio reale): nom **105.222**, Iz700 **105.222**, Iz900 **105.218**, grip −3% **105.382** s, identici alla v4.4.3. 0 testacoda, 0 contatti, 4 Hz 1.15–1.31 mrad. Con ILC da 1.0: 106.03 / 106.03 / 106.04 / 106.54 s, identici alla v4.4.3.
- Avvio del nodo: ILC filo5 caricato (media 1.1187), bordi 10561/10561 punti, profilo stimato 104.87 s.
- Non testati dal vivo: i nuovi controlli di `ros2 param set` (la validazione iniziale all'avvio passa).
- Script A/B e varianti di bisezione in `mpc_tuning/ab_v444/`. Backup della v4.4.3 in `backups/control/control_backup_pre_v444_20261207`.

---

## v4.4.4 — 2026-12-07 (Audit Multi-Agente Neon & Fix Criticità Logiche)

**Motivazione**: revisione completa della logica di controllo tramite 4 auditor specializzati (`MPC-1..6`, `PROF-1..5`, `LON-1..9`, `ROS-1..6`) su tutti i moduli principali di `base_software_control`, raccolta in `Critical Issues Report.md` e risolta preservando il tuning validato CMA-ES `v4.4.3`.

### Modifiche implementate
- **MPC & Solver (`src/lateral_mpc.cpp`, `include/control/lateral_mpc.hpp`)**: proiezione *rate-reachable* forward/backward per `alpha_f` e `u_bar` tra passaggi RTI (`MPC-1`), fix dell'indice di shift ADMM sul blocco 1 (`MPC-2`), residuo KKT duale scalato con `C_admm^T` (`MPC-3`), decadimento esponenziale di `w_em_hold_` a bassa velocità (`MPC-4`), integrazione completa della coda temporale e range `dt` rilassato nel Smith predictor (`MPC-5`), guardia `dt_ctrl <= 1e-4` (`MPC-6`).
- **Profiler, Geometria & ILC (`src/racing_controller.cpp`, `include/control/datatypes.hpp`)**: gating `ilc_visited_[b] && ilc_visited_[b1]` sugli step-up ILC (`PROF-1`), fallback globale e rifiuto atomico su bordi pista corrotti in `LoadTrackBorders()` (`PROF-2`), normalizzazione wrap di `s` e indici bin difensivi (`PROF-3`), `LoadTrack()` con `kNominalDs` isolato da mutazioni di stato (`PROF-4`), parsing rigoroso header e token numerici `std::strtod` in `LoadIlcInitFile()` (`PROF-5`).
- **Controllo Longitudinale & Sicurezza (`include/control/racing_controller.hpp`, `src/racing_controller.cpp`)**: flag `has_front_wheels`/`has_rear_wheels` per mantenere attivo ABS/bias adapt anche a bloccaggio 100% (`LON-1`), `SelectGear()` basato anche su `rpm_ground` da `vx` con resync timeout (`LON-2`), anti-windup `int_lon_` post-allocazione (`LON-3`), inclusione dei limiti idraulici `Ff_hw_max`/`Fr_hw_max` e banda `5..8 m/s^2` su `bias_adapt_` (`LON-4`), guardia retromarcia `vx < -0.5` (`LON-5`), filtraggio `rw_f_est_` simmetrico intorno a `veh.Rw_f` (`LON-6`), punto fisso a 2 iterazioni su `a_lt` in TC (`LON-7`), reset completo prima di `SanitizeInput()` al riavvio simulazione (`LON-8`), pairing e clamp delle pressioni freno con blocco `brake_eff_` su sensori sostituiti (`LON-9`).
- **Wrapper ROS 2, Parametri & Packaging (`include/control/control_node.hpp`, `src/control_node.cpp`, `CMakeLists.txt`, `package.xml`)**: allineamento completo dei default C++ ai file YAML (`ROS-1`), verifica obbligatoria metadata `racing_line=` / `track_length=` (`ROS-2`), gestione `params_dirty_` e `rebuild_base_version_` (`ROS-3`), deduplica basata su sequenza quando `stamp == 0` (`ROS-4`), controlli incrociati in `ValidateParameters()` e vincoli fisici di avvio (`ROS-5`), nome nodo `"base_software_control"`, pub/sub posticipati a fine costruttore, pulizia `CMakeLists.txt` e dipendenze `package.xml` (`ROS-6`).

### Validazione
- Check coerenza YAML/C++: **97/97 chiavi dichiarate, 0 discrepanze**; `g++ -Wall -Wextra -Wpedantic -Werror`: **0 warning**; `colcon build` ROS 2 Jazzy (`-Werror`): **OK (`28.9 s`)**.
- Testbed chiuso 500 Hz (`traj_filo5.csv` + `ilc_init_traj_filo5.csv`, `REAL_GEARBOX=1`, 6 giri): `nom` **105.456 s**, `izb` **105.454 s**, `izh` **105.456 s**, `g97` **105.624 s** — **0 testacoda e 0 track-limit touch in tutti e 4 gli scenari**.

---

## v4.4.3 — 2026-12-07 (ILC iniziale da traj_filo5, controllo nome linea, rimozione terminologia "corridor")

**Motivazione**: run `run_20261207_192443` su `traj_filo5` (pesi CMA v4.4.1, `grip_scale 0.795`, v4.4.2): **18 giri, 0 testacoda**, |β| max 3.9°, tutti i giri tra **105.41 e 105.56 s** già dal 1° (miglior giro: lap 4, **1:45.408**). Il replay mostra che all'avvio il nodo aveva accettato il file ILC di `traj_filo2`: le due linee differiscono di 0.12 m in lunghezza (5212.63 vs 5212.75 m), il controllo sulla sola lunghezza non le distingue (replay con quel file: errore pedale 0.015; senza: 0.217).

### Modifiche implementate
- **ILC iniziale da `traj_filo5`**: `traj_db/ilc_init_traj_filo5.csv` = stato ILC #4, attivo per tutto il giro da 1:45.408 (media 1.1187, min 1.079, max 1.120 = cap). Profilo v/a in `traj_db/ilc_init_traj_filo5_profile_va.csv` (tempo teorico 104.87 s, stampato anche dal nodo all'avvio). `constants.param.yaml`: `ilc_init_file` → `ilc_init_traj_filo5.csv`.
- **Controllo sul nome della racing line** (`datatypes.hpp` `LoadIlcInitFile`, `control_node.cpp`): il file ILC porta `# racing_line=<nome file>`; se diverso dal `racing_line_file` attivo il file viene rifiutato con warning (verificato: file di filo2 con linea filo5 → `ignored`, profilo 107.67 s da ILC 1.0). Aggiunto l'header anche a `ilc_init_traj_filo2.csv`. `replay_ilc` scrive l'header automaticamente (e accetta `ILC_INIT` per riprodurre l'avvio del nodo).
- **Rimossa la terminologia "corridor"** (strada del *reference corridor* abbandonata dal team): il codice non conteneva alcuna implementazione del reference corridor; le occorrenze di "corridor" indicavano i **vincoli sui limiti pista** dell'MPC (bordi inner/outer, soft, `mpc_border_margin`), che restano **invariati**. Rinominati commenti e messaggi in "track-limit bounds/constraints" (`lateral_mpc.hpp/.cpp`, `racing_controller.hpp/.cpp`, `control_node.cpp`, `constants.param.yaml`). Nessuna modifica logica.

### Validazione
- Testbed (`traj_filo5`, `REAL_GEARBOX=1`, ILC iniziale filo5, 6 giri): nominale 108.09 → **105.22 s**, Iz 700 105.22 s, Iz 900 105.22 s, grip post. −3% 105.39–105.45 s; **0 testacoda** in tutti gli scenari.
- Nodo: `ILC start-up profile loaded ... ilc_init_traj_filo5.csv (261 bins, mean scale 1.1187)`, `profile est lap 104.87 s`.
- Nota: l'ILC è saturo al cap `ilc_max_scale = 1.12` in quasi tutti i settori → i giri sono piatti a 105.4–105.5 s; per scendere ancora servono `ilc_max_scale`/`grip_scale` più alti o il profilo di trazione meno conservativo (vedi v4.4.2).

---

## v4.4.2 — 2026-12-07 (ILC iniziale dal giro migliore + cambio predittivo)

**Motivazione**: run del 07/12 (`run_20261207_180849`, `traj_filo2`, pesi CMA v4.4.1 con `grip_scale = 0.795`, verificato col replay): 12 giri senza testacoda, tempi da 108.1 a **105.89 s** (miglior giro), RMS 4 Hz sterzo 1.0–1.7 mrad, |β| max 3.6°. L'ILC impiega 11 giri a portare il profilo a regime → ogni avvio riparte da ILC = 1.0 e perde ~2 s/giro nei primi giri. Richiesta: profilo v/a del giro migliore come default all'accensione; cambio più reattivo.

### Modifiche implementate
- **ILC iniziale da file** (`racing_controller.hpp/.cpp`, `control_node.cpp`, `datatypes.hpp`, `constants.param.yaml`):
  - Nuovo parametro di avvio `ilc_init_file` (read-only, come `racing_line_file`): moltiplicatori ILC per settore (20 m) caricati dopo `LoadTrack()` con `SetIlcInit()` → profilo v/a ricostruito in modo sincrono all'avvio. Il file viene **rifiutato** (warning, ILC = 1.0) se illeggibile, se la lunghezza della racing line differisce di oltre 0.5 m (`# track_length=` nell'header) o se il numero di settori non coincide.
  - `ResetStates()` riporta l'ILC alla baseline caricata (non più a 1.0). L'ILC continua ad apprendere sopra la baseline.
  - Nuovi getter `ilc_scale()`, `accel_profile()`; helper `LoadIlcInitFile()` in `datatypes.hpp`.
  - File generato: `traj_db/ilc_init_traj_filo2.csv` = stato ILC #11, attivo per tutto il giro migliore (105.89 s), media 1.1172 (min 1.062, max 1.120 = `ilc_max_scale`). Profilo v/a corrispondente in `traj_db/ilc_init_traj_filo2_profile_va.csv` (tempo teorico 105.48 s, identico a quello stampato dal nodo all'avvio).
  - Strumento `mpc_tuning/replay/` (`export_log.py` + `replay_ilc.cpp`): rigioca un log del simulatore a 100 Hz nel controllore vero e ricostruisce lo stato ILC di ogni giro. Fedeltà sul log del 07/12: errore RMS sterzo 2.8 mrad, pedale 0.011 (con `grip_scale 0.915` l'errore pedale sale a 0.19 → la run è stata fatta con 0.795).
- **Cambio predittivo** (`racing_controller.cpp` `SelectGear`, nuovo parametro `shift_lookahead`):
  - Log: latenza di cambiata misurata 208 ms (costante, salita e scalata); durante la latenza il simulatore **mantiene la coppia piena** nella marcia vecchia (ax invariato), nessun taglio. La mappa motore è piatta sopra 5500 rpm → la marcia bassa dà sempre più spinta fino al limitatore: la cambiata ottima termina appena sotto 8000 rpm. Con anticipo fisso 0.06 s e soglia 7850 rpm, 1ª–3ª toccavano il limitatore per 40–130 ms per cambiata (0.64 s/giro totali, ax −1 m/s²), 4ª–6ª cambiavano a ~7930 rpm.
  - Ora `rpm_pred = rpm + rpm_dot · shift_lookahead` con `shift_lookahead = 0.20 s` e `upshift_rpm = 7975` (rpm a fine cambiata).

### Validazione testbed (`traj_filo2`, `REAL_GEARBOX=1` = cambio come nel sim reale, 4 scenari di pianta, 6 giri)
| Caso | Giri 1 → 6 (nominale) | Testacoda |
|---|---|---|
| v4.4.1 (cambio vecchio) | 110.97, 107.77, 107.42, 107.10, 106.78, 106.48 | 0/4 |
| + cambio predittivo | 110.97, 107.77, 107.42, 107.08, 106.77, 106.47 | 0/4 |
| + ILC iniziale | 108.42, **105.54**, 105.52, 105.51, 105.51, 105.51 | 0/4 |
- Il testbed riproduce la progressione reale (reale 108.1 → 107.7 → 107.2 → 106.9 s).
- Guadagno del cambio predittivo: ~0.01–0.02 s/giro (il cambio non è il collo di bottiglia, vedi sotto). ILC iniziale: max|α_r| 4.3–4.9° (vs 3.9–4.1°) nei primi giri, nessun testacoda anche con grip posteriore −3%.
- **Analisi rettilinei**: 13.6 s/giro con pedale < 0.98 in 5ª–6ª, ma a pedale pieno l'accelerazione misurata coincide con il modello (`AxDriveMax`): il limite è il **profilo di velocità**, che in 5ª chiede 2.1–2.7 m/s² contro ~3.1 disponibili (riduzione `drv_share` da curvatura residua). Il tetto del CSV non incide (testbed con `use_csv_speed = false`: stessi tempi). Non modificato: proposta separata.
- **needs sim validation**: primo giro più veloce già dall'uscita box (profilo a regime con freni/gomme fredde).
- Nota: `grip_scale` in `parameters.param.yaml` è 0.795 (modificato dall'utente dopo la v4.4.1), coerente con la run e con il file ILC.
- Backup: `~/sim_challenge/backups/control/control_backup_pre_v446_20261207`.
- Pulizia workspace: backup spostati in `~/sim_challenge/backups/control/` (fuori dal workspace colcon), rimossi il build/install duplicato in `~/sim_challenge`, i file `:Zone.Identifier`, `.lnk` e `parameters.param.yaml.bak` (spostato nei backup); build pulita da zero.

---

## v4.4.1 — 2026-12-07 (Tuning parametri MPC con CMA-ES)

**Motivazione**: il set manuale `mpc_w_ey=5, mpc_w_course=8, mpc_w_du=90, grip_scale=0.795` (1'47" in pista) riduce l'oscillazione a 4 Hz ma nel testbed con pianta identificata (`Iz≈780`, `σf≈0.58 m`) si gira nello scenario `Iz_basso`. Ottimizzati i pesi con `mpc_tuning/tune_mpc.py` (CMA-ES, 30 generazioni, 4 scenari di pianta, 5 giri, `traj_filo3`, `use_csv_speed=true`). **Solo parametri: nessuna modifica al codice.**

### Modifiche (`param/parameters.param.yaml`)
| Parametro | Prima (yaml) | Set 1'47" (live) | Nuovo |
|---|---|---|---|
| `mpc_w_ey` | 20.0 | 5 | **5.18** |
| `mpc_w_course` | 32.0 | 8 | **14.58** |
| `mpc_w_yaw` | 3.0 | 3 | **20.0** (limite superiore dell'intervallo di ricerca) |
| `mpc_w_du` | 45.0 | 90 | **61.0** |
| `grip_scale` | 0.790 | 0.795 | **0.915** |
| `brake_grip_scale` | 0.95 | 0.95 | **0.928** |
| `mpc_alpha_r_limit` | 0.088 | 0.088 | **0.0945** |

### Risultati testbed (validazione 6 giri, giri 2–6)
- Nominale 105.41 s, Iz_basso 105.41 s, Iz_alto 105.46 s, grip −3% 105.67 s; **0 testacoda**, 0 tocchi linea bianca, max|e_y| ≤ 0.47 m, max|α_r| ≤ 5.0°, RMS 4 Hz 4.6–6.9 mrad (v4.4 default: 14.6 mrad e testacoda; set 1'47": 108.8 s).
- **needs sim validation**: `grip_scale 0.915` è aggressivo; se il simulatore ha meno grip del testbed, riportarlo a ~0.85.
- Backup yaml precedente: `mpc_tuning/parameters.param.yaml.pre_cma`.

---

## v4.4 — 2026-12-06 (Code Review Hardening)

**Motivazione**: chiudere le criticità emerse dalla code review indipendente (4 reviewer: `racing_controller`, `lateral_mpc`, `control_node`, `executor/build`). Ogni finding è stato verificato sul codice prima di intervenire; quelli non confermati sono elencati in fondo come falsi positivi / rinviati. Priorità: robustezza (NaN/Inf, staleness, data race, eccezioni), poi build, poi le correzioni che toccano la dinamica (minime, continue, marcate **needs sim validation**).

### Modifiche implementate
- **Guard NaN/Inf completo su `Step()` + comando di sicurezza** (`racing_controller.hpp/.cpp`):
  - Nuovo `SanitizeInput()`: campi critici (`x, y, heading, vx, vy, yaw_rate`, + plausibilità `|v| < 150 m/s`, `|r| < 20 rad/s`) non validi → `SafeCommand()`; campi non critici sostituiti senza contaminare gli stati: `ax → 0`, `ay → vx·r`, `steer_angle` → ultimo comando valido con `has_steer_angle = false` (dead-reckoning MPC), `engine_rpm` → ultimo valido, ruota NaN → ruota gemella dello stesso asse (entrambe NaN → 0 = sensore assente, bypass ABS/TC), pressioni NaN → 0, `t_sim` NaN → fallback geometrico, marcia fuori `1..6` → ultima marcia valida (fix L5: niente più `G = 8.69` di 1ª durante la cambiata).
  - Nuovo `SafeCommand()` (pubblico): **mantiene l'ultimo sterzo valido**, pedale `0`, frenata moderata a ripartizione anteriore (`25%` dei limiti `brake_front_max/brake_rear_max` sopra `5 m/s` ≈ `22.5/12.5 bar` ≈ `0.5 g`, `10%` sotto). Sostituisce il vecchio "sterzo 0 / pedale 0 / freni 0" a 70 m/s.
  - Nuovo `FinalizeCommand()`: guard finale su tutte le uscite (NaN/Inf → `RecoverFromFault()` + `SafeCommand()`), clamp di range, invariante "mai gas e freno insieme"; `ScrubInternalStates()` resetta ogni stato persistente non finito (`int_lon_`, `tc_int_`, `abs_int_`, `rpm_dot_filt_`, `brake_eff_`, `rw_*_est_`, ...), così un NaN non resta mai latched.
  - `PedalForTorque(NaN)` ora restituisce `0` (prima restituiva `1.0` = gas pieno). `WrapAngle` in forma chiusa (`std::remainder`, Inf → 0: i `while` non terminavano mai su Inf). `Interp`/`Wrap` protetti da `s` non finito e traccia vuota; `Step()` prima di `LoadTrack` → `SafeCommand()` (prima `% 0`).
  - `Diagnostics::fault_count` (contatore cumulativo dei fault gestiti).
- **MPC: protezione NaN interna, recovery e coerenza vincoli** (`lateral_mpc.hpp/.cpp`):
  - Guard su tutti gli ingressi `MpcInputState` e su `dt`; ingresso non valido → sterzo mantenuto senza toccare lo stato. Fault numerico (rollout, `ff`, LLT, ADMM, warm-start) → `ResetToSteer(u_hold)` (reset completo ma history/piano re-inizializzati sull'ultimo comando valido, nessun gradino) e `MpcResult::fault = true`.
  - Controllo `llt.info() == Eigen::Success` prima della risoluzione ADMM; `MpcResult::qp_converged` esposto; warm-start scartato se il duale diverge (`|y|∞ > 1e6`).
  - Comando finale proiettato sulla riga rigida di rate `k = 0` (`u_prev ± du_max_0`): un'iterata ADMM non convergente non può più violarla.
  - `u_bar[0]` del warm-start limitato alla stessa finestra di rate della riga `k = 0` (prima `± 0.136`, finestra rigida `± 0.051` → trust region e rate row potevano essere disgiunte, L1).
  - Storico ritardo portato da `16` a **`64`** coppie `(u, dt)` (a 500 Hz venivano compensati solo `32 ms` dei `52 ms`; a 100 Hz comportamento identico). Accoppiamento `(u, dt)` corretto: il comando più recente viene ri-associato all'intervallo appena trascorso (L7). Dead-reckoning dello sterzo guidato dal comando emesso `td` fa (`DelayedCommand`), non dalla voce più vecchia dello storico (L5, ora raggiungibile quando la misura sterzo è invalida); `delta_meas` saturato a `±2·steer_max`.
  - Nessuno shift del warm-start ADMM quando `dt ≤ 1e-4` (doppio shift, L8). Rimosso codice morto `sin_max_f/r`.
- **Data race parametri / rebuild profilo** (`racing_controller.hpp/.cpp`, `control_node.cpp`):
  - Il worker asincrono lavora su **snapshot** di `ControllerParams`, `VehicleModel` e scala ILC (`params_snap_`, `veh_snap_`, `ilc_snap_buf_`, scritti solo a worker fermo); `AyMax/AxBrakeMax/AxBrakeTrailMax/AxDriveMax/EngineTorque/PedalForTorque` resi statici con parametri espliciti.
  - Richieste di rebuild con worker occupato **accodate** (`rebuild_pending_`, lanciate da `Step()` appena il worker è libero) invece di essere perse (L1); eccezioni nel worker catturate (niente `std::terminate`), fallimento di `std::thread` non lascia più `profile_busy_` bloccato a `true`. `LoadTrack` fa `join` del worker prima di riscrivere la traccia.
  - Buffer ILC preallocati (`ilc_next_buf_`, `ilc_snap_buf_`): nessuna allocazione nel thread di controllo al giro (resta solo la creazione del `std::thread`, una volta per giro).
  - Cambio live di `grip_scale/brake_grip_scale/traction_scale/v_max/ilc_enable/ilc_max_scale/brake_front_max/brake_rear_max` → **rebuild asincrono** (`RequestProfileRebuild()`), non più `BuildSpeedProfile()` sincrono da ~14 ms dentro il timer; log del tempo stimato quando il nuovo profilo diventa attivo (`profile_version()`). `ilc_max_scale` abbassato è rispettato subito nel profilo.
- **Nodo ROS 2** (`control_node.hpp/.cpp`, `control_executor.cpp`, `parameters.param.yaml`):
  - **Failsafe staleness `/sim_out`**: nessun messaggio o stamp congelato per più di `sim_out_timeout_s` (nuovo parametro, default `0.10 s`) → pubblica `SafeCommand()` senza chiamare `Step()`, `ERROR` all'ingresso + `WARN` throttled, `WARN` all'uscita dal failsafe.
  - Stamp duplicato (timer più veloce di `/sim_out`) → ripubblica l'ultimo comando senza rieseguire `Step()`.
  - Parametri: `add_on_set_parameters_callback` con **validazione** (finiti + range per ogni double live, p.es. `steer_limit ∈ [0.01, 1]`, `ilc_max_scale ≥ 0.85`, `brake_*_max ≥ 0`, `mpc_alpha_r_limit > 0`, `control_rate_hz ∈ [10, 1000]`), parametri di sola lettura all'avvio (`control_rate_hz`, file, `use_csv_speed`, `vehicle.*`) rifiutati a runtime; la configurazione iniziale è validata con le stesse regole. `add_post_set_parameters_callback` → flag `params_dirty_`: i ~70 `get_parameter()` (anche `debug_log`) vengono eseguiti **solo quando un parametro cambia**, non più a ogni tick.
  - Validazione `vehicle.*` (massa, passi, raggi, `K_brake`, Pacejka > 0 e finiti, `gear_ratios` > 0) e `control_rate_hz` nel costruttore; timer creato con `rclcpp::Duration::from_seconds`.
  - `gear_data` NaN/fuori range non passa più per `std::lround` (UB) → marcia invalida gestita dal controllore. Guard finale `isfinite` anche nel nodo prima di pubblicare.
  - Caricamento file: `ReadRow` (`datatypes.hpp`) ignora celle vuote/CRLF e lancia `std::runtime_error` con colonna e testo della cella (prima `std::invalid_argument` non catturata da `std::stod`); `LoadCsvRows` riporta file/riga mancante. Racing line non valida → errore **fatale chiaro**; `main()` cattura le eccezioni del costruttore → `RCLCPP_FATAL` + exit code `1` (prima `std::terminate`). `racing_line_file` ha default vuoto con messaggio esplicito.
  - Bordi pista: `LoadTrackBorders()` ora restituisce `bool` (dati NaN/corti/incoerenti rifiutati); qualunque fallimento → **`RCLCPP_ERROR` esplicito** ("TRACK BORDERS NOT LOADED ... protezione track-limit DEGRADATA"), niente più falso "Track borders loaded".
- **Build** (`CMakeLists.txt`, `package.xml`):
  - Rimossa la registrazione component morta (`PLUGIN "polimove::control::ControlNode"` inesistente, mai registrata con `RCLCPP_COMPONENTS_REGISTER_NODE`) e la dipendenza `rclcpp_components`; l'eseguibile usato dal launch resta `control_exe`.
  - `control_exe` creato con `ament_auto_add_executable` e linkato alla libreria (i sorgenti non sono più compilati due volte).
  - Rimosso `-O3` forzato; `CMAKE_BUILD_TYPE` di default `Release` se non specificato (`-O3 -DNDEBUG`, asserzioni Eigen disattivate nell'hot path). `find_package(Threads)` + link `Threads::Threads`; Eigen come include di sistema.
  - `package.xml`: aggiunto `<depend>eigen</depend>`, rimossi `rosidl_default_generators/runtime` e `member_of_group rosidl_interface_packages` (il pacchetto non definisce interfacce); descrizione aggiornata.
  - Install di `param/` e `launch/` con esclusione di `*.bak` e `*:Zone.Identifier`; eliminati i file `*:Zone.Identifier` (metadati Windows) da `include/control/` e `launch/` (copie presenti nel backup).
- **Correzioni che toccano dinamica/taratura — needs sim validation** (minime, continue, comportamento nominale preservato):
  - **[needs sim validation] Continuità modello di frenata** (`AxBrakeTrailMax`): rimosso lo switch netto a `κ = 1e-4` tra modello rettilineo (`1.18×`) e trail (`1.00×`, `0.85` posteriore); ora blend sul carico laterale `w = clamp(v²κ / 4, 0, 1)` tra `AxBrakeMax` e il modello trail originale. Curve reali (`ay ≥ 4 m/s²`) invariate; quasi-rettilinei con rumore di curvatura tornano al modello rettilineo (intento v4.3).
  - **[needs sim validation] Rate-limit nello Jacobiano MPC**: linearizzazione secante della saturazione di rate (`σ = min(1, rate_max·τ / |u−δ|)`, floor `0.2`) su `Ac(4,4)`/`Bc(4)`. Guadagno invariato per slew `< 1.45 rad/s` medi per step (guida nominale), ridotto solo negli slew aggressivi.
  - **[needs sim validation] Emergency countersteer, fase di decadimento**: target `u_em = −1.8·α_r + (1 − c_em)·u_ff` con `c_em` che va da `1` (`|α_r| ≥ 7.45°`, legge originale identica) a `0` (`|α_r| ≤ 4.9°`); il piano decade verso lo stesso target (non più verso `0`); comando miscelato limitato a `2×` la velocità dell'attuatore (l'attuatore satura comunque a `1×`).
  - **[needs sim validation] Isteresi legge cinematica**: ingresso `< 7.0 m/s`, uscita `> 8.0 m/s` (prima switch secco a `7.5`), comando cinematico limitato a `3.4 rad/s`.
  - **[needs sim validation] Slip anteriore con geometria di sterzo**: velocità di riferimento ruota anteriore `(vx ∓ t_f r/2)·cos δ + (vy + a r)·sin δ` (prima `vx` del corpo, bias `+2–5` punti di slip a `δ = 0.2–0.32 rad`) → ABS anteriore, `sf_live`, `bias_adapt_`, ILC `sbf`.
  - **[needs sim validation] ESP senza gas**: con frenata differenziale ESP attiva il pedale è `0` (prima `pedal·(1 − esp_bar/15)` con fino a `15 bar` sulla ruota esterna).
  - **[needs sim validation] Reset ILC**: su riavvio del tempo simulato (`ResetStates`), se la scala ILC appresa era ≠ 1 viene lanciato un rebuild asincrono del profilo (prima il profilo restava fino a `+12%` più veloce della nuova base ILC).
  - **[needs sim validation] Localizzazione**: se il punto migliore nella finestra locale dista `> 15 m` (stallo del nodo / teletrasporto) si rifà la ricerca globale (prima aggancio al bordo finestra).
  - Primo campione `rw_r_est_` filtrato (parte già dal valore verificato `0.3095 m`) invece di essere copiato grezzo.

### Finding respinti / non modificati (con motivazione)
- **Path `$HOME/sim_challenge/...` in `constants.param.yaml` (executor/build CRITICAL #1, control_node M5 terzo punto)**: falso positivo. Il nodo gira nel container ADE dove `$HOME/sim_challenge` = `/home/mbb/adehome/sim_challenge` (i log di build mostrano `/home/mbb/sim_challenge/build`). Path invariati; migliorata solo la gestione degli errori di caricamento (vedi sopra).
- **Brake/pressioni bar vs Pa (control_node L3)**: non verificabile dal codice; comando in bar e osservatore `brake_eff_` in Pa sono coerenti con i dati reali usati in v3–v4.3 (`sbf90`, `brake_eff`). Nessuna modifica.
- **Step nel callback di `/sim_out` invece del timer (control_node M6, executor #5)**: cambio architetturale che altera la latenza su cui è tarato `steer_delay_s = 0.052` (include ~6 ms di latenza ROS). Applicato solo lo skip degli stamp duplicati.
- **Callback group / mutex ridondanti con `SingleThreadedExecutor` (control_node L1)**: non è un bug; lasciati (innocui, pronti per un executor multi-thread).
- **Clamp `brake_eff_ ∈ [0.85, 2.0]` (racing_controller L6, prima parte)**: scelta di taratura (protegge da sovra-pressione su campioni spuri; l'ABS limita comunque), non modificata.
- **`veh.Rw` vs `rw_r_est_` nel pedale/AxDriveMax (L7)**: incoerenza dello `0.45%`, trascurabile e parte della taratura attuale.
- **Soglie ILC hard-coded non legate a `mpc_alpha_r_limit`/`mpc_border_margin` (L8, prima parte)**: taratura validata sul simulatore; non modificate (corretto solo il rebuild su `ilc_enable`/`ilc_max_scale`).
- **FF non lineare senza `comb_scale` e con Pacejka vera vs `kCmono` (MPC L2)**, **picco di `Fy` oltre `0.159 rad` con floor `0.25·C` nello Jacobiano (L3)**, **CN 2 sub-step vs RK2 4 sub-step (L4)**, **`pred_alpha_r_max` dell'iterata precedente (L9)**: modificano il guadagno/la taratura nominale del loop laterale o del governor; rinviati a una campagna di identificazione + validazione sul simulatore.
- **ADMM con `rho` fisso (MPC M5, prima parte)**: l'output è ora proiettato sui vincoli rigidi e il warm-start divergente viene scartato; `rho` adattivo rinviato (cambierebbe la convergenza tarata).
- **`cfg.border_margin` inutilizzato nell'MPC (L10)**: il margine è applicato nel callback dell'orizzonte (`racing_controller.cpp`); non è un bug.
- **Header `datatypes.hpp`: `Track`, `LateralCmd`, `LongitudinalCmd`, `VehicleConstants` inutilizzati (executor #13)**: codice morto innocuo, lasciato. `respawn=True, respawn_delay=0.5` nel launch lasciato: il restart automatico in gara è voluto; ora un errore di configurazione produce un `FATAL` leggibile invece di un abort.
- **Nessun comando pubblicato prima del primo `/sim_out`**: invariato (stato del veicolo ignoto).

### Verifica (ROS 2 non installato su questa macchina: `colcon build` non eseguibile)
- `g++ -std=c++20 -Wall -Wextra -Wpedantic -fsyntax-only -I include -I /usr/include/eigen3 src/racing_controller.cpp src/lateral_mpc.cpp` → 0 errori / 0 warning.
- `control_node.cpp` + `control_executor.cpp`: syntax/type check con stub minimali di `rclcpp` e `custom_msgs` (solo scratchpad, fuori dal pacchetto, macro di log con controllo formato `printf`) → 0 errori / 0 warning.
- Harness standalone (scratchpad) `RacingController` + `LateralMpc` in anello chiuso su ovale sintetico, 200 s a 100 Hz con iniezione periodica di NaN/Inf su `ax, steer_angle, engine_rpm, wheel_*, brake_p, x, yaw_rate, t_sim, ay`, marcia `0`, heading `1e300`, rewind del tempo, rebuild asincrono, teletrasporto, NaN nell'orizzonte MPC, compilato con `-fsanitize=address,undefined`: **HARNESS PASSED, 0 failure**, 20.000 step, 197 iniezioni, 41 fault gestiti dal safe path, nessun output non finito, nessuna sovrapposizione gas/freno, nessun errore ASan/UBSan; build `-O2`: `step avg/max = 0.235 / 1.75 ms`. Confronto nominale (senza fault) con il backup pre-review sullo stesso plant sintetico: `rms e_y` `0.599 → 0.590 m` (plant cinematico semplificato: solo controllo di regressione grossolana, non validazione dinamica).
- **Verifica completata nel container ADE (2026-12-07)**:
  - `check_params.py`: **0 mismatch** (incluso `sim_out_timeout_s`).
  - `colcon build --symlink-install` in `sim_challenge_container`: **`30.2 s`, 0 errori / 0 warning**.
  - **Testbed 500 Hz (6 giri, validazione preliminare delle voci `needs sim validation`)**:
    - Nominale (`1.00`): **0 spin**, **0 border touches**, Lap 6 = **`1'55.84''`**, `max |e_y| = 0.52 m`, `max |alpha_r| = 4.9°`, `dsteer_rms = 0.0130 rad`, `step avg/max = 0.317 / 5.890 ms`, `admm = 30.4`.
    - Stress test (`-7%` rear grip, `0.93`): **0 spin**, **0 border touches**, Lap 3 = `1'57.83''`, `max |alpha_r|` `8.2° → 5.2°`, `max |e_y| = 0.43 m`, `step avg/max = 0.292 / 3.050 ms`.
  - Resta solo la validazione finale su simulatore reale ROS 2 (6–8 giri) per confermare in pista le voci `needs sim validation`.
- **Simulatore reale (`run_20261206_230956.csv`, 10 giri completi + parziale, 53.42 km, 589.541 campioni)** — analisi con le stesse metriche dell'audit (raggio posteriore `0.3109 m`, tutti i giri, peso override ricalcolato dai dati):
  - **Miglior giro**: **`114.806 s` (`1'54.806''`, Lap 9)** — `-0.222 s` vs v4.2, `-0.404 s` vs v4.1, **`-3.394 s` vs v3**. Media giri 1–9: `115.162 s`.
  - Progressione completa: L1 `115.546` · L2 `115.532` · L3 `115.358` · L4 `115.232` · L5 `115.182` · L6 `114.950` · L7 `114.982` · L8 `114.868` · L9 `114.806` s (monotona salvo L7, +0.03 s).
  - **Stabilità**: **0 testacoda**, **0 campioni con anche una sola ruota fuori pista** su tutti i giri (Lap 0 incluso), **override d'emergenza mai attivato** (`w_em = 0` ricalcolato su tutti i giri, `max |alpha_r| ≤ 6.0°` per giro → anche la frenata T14/T15 resta sotto la soglia di `7.45°`), **0 inversioni a fondo corsa** (rilevatore: cambio segno di `|steer_cmd| > 0.30` entro 1.5 s).
  - `|e_y|` mediano `1.8–2.0 cm`, p95 `7–8 cm`, max `0.62–0.85 m` (giri ≥ 1); il `1.75 m` del Lap 0 è l'offset tra griglia di partenza e punto 0 di `optimal.csv`.
  - Frenata: `sbf90` sceso progressivamente `11.7% → 8.4%`; `sbr90 = 2.8–3.4%` (con `Rw_r = 0.3109 m`, confrontabile con v3/v4.1/v4.2: **nessun cambiamento significativo**, non va presentato come miglioramento).
  - **Oscillazione 3–6 Hz invariata**: `steer_cmd 13.92 mrad` @ `3.91 Hz`, `steer_act 12.85 mrad`, `yaw 0.0963 rad/s` (v4.1 `13.8`, v4.2 `13.59` mrad, stesso metodo). Resta il principale limite dinamico aperto.
  - Registrazione: 376 buchi > 4 ms (`4.72 s` totali, max `0.483 s`); le statistiche a conteggio di campioni sono approssimate.
  - Nota: la colonna `out_s` non ha permesso di isolare la finestra `s = 4700–4790 m` (risultato `NaN`); il limite su T14/T15 è dedotto dal massimo `|alpha_r|` sull'intero giro.

---

## v4.3 — 2026-12-06 (Anti-Ping-Pong Recovery, T14/T15 Trail-Braking Transition & Rw_r Free-Rolling Filter Fix)

**Motivazione**: risolvere i due difetti reali emersi dall'audit indipendente di v4.2 (`run_20261206_211338.csv`): (1) le 2 uscite di pista a `s = 4700–4790 m` (Lap 0 e Lap 3) accompagnate dal ping-pong `+0.32 ↔ -0.32 rad` al rientro dall'emergency countersteer; (2) il filtro di calibrazione online di `rw_r_est_` che accettava anche campioni con pedale premuto, sottostimando il raggio a `0.3055 m` rispetto al reale `0.3095 m`.

### Modifiche implementate
- **Anti-ping-pong in uscita da emergency countersteer** (`lateral_mpc.hpp`, `lateral_mpc.cpp`):
  - Aggiunta isteresi / decadimento morbido `w_em_hold_` (`0.35 s`) sull'emergency countersteer, così `w_em` non crolla istantaneamente a `0` appena `|alpha_r|` rientra sotto `7.45°`.
  - Durante il recupero (`w_em_hold_ > 0.02 || |alpha_r| > 4.9°`), l'errore laterale passato all'MPC è saturato a `clamp(e_y, -1.5, +1.5)`, il peso `w_ey` è attenuato di `1 / (1 + 4 * w_em_hold_)` e il vincolo corridoio rigido è rilassato se `|e_y| > 1.5 m`, permettendo un rientro in linea progressivo senza mai saturare lo sterzo sul lato opposto (`-0.32 rad`).
- **Stabilità frenata in curva T14/T15 (`s = 4700–4790 m`)** (`racing_controller.cpp`):
  - Ripristinato il cap dischi caldi rettilinei in `AxBrakeMax(v)` da `1.26×` a **`1.18×`** (v4.1 aveva `0.00%` track limits su tutti i giri).
  - Anticipata la transizione da frenata rettilinea (`0.97`) a trail-braking (`0.82`) nel backward pass da `ay ∈ [4, 10] m/s²` a **`ay ∈ [2, 8] m/s²`**.
- **Fix filtro free-rolling `rw_r_est_`** (`racing_controller.hpp`, `racing_controller.cpp`):
  - Inizializzato `rw_r_est_` al valore free-rolling verificato **`0.3095 m`** (invece di `0.3055 m`).
  - Aggiunta la condizione `last_pedal_cmd_ < 0.01` al filtro di calibrazione online così non calibra mai a gas premuto.

### Validazione (Testbed 500 Hz, 6 giri — prima del test sul simulatore reale)
- **Nominale (`1.00`)**: **0 spin**, **0 border touches**, Lap 6 = **`1'55.76''`**, `step avg/max = 0.206 / 4.919 ms` (`< 10 ms` garantito), `mpc avg = 0.203 ms` (`30.5` iterazioni ADMM).
- **Stress test (`-7%` rear grip, `0.93`)**: **0 spin**, **0 border touches**, Lap 6 = `1'57.87''`, `max |alpha_r|` `8.2° → 5.1°`, `step avg/max = 0.200 / 4.082 ms`.
- **Build ROS 2**: `check_params.py` 0 mismatch, `colcon build --symlink-install` 0 errori / 0 warning.

---

## v4.2 — 2026-12-06 (4 Hz Damping, Async Profile Rebuild, ADMM Warm-Start & Rw_r Calibration)

**Motivazione**: risolvere i 4 limiti principali emersi dall'audit indipendente del report sulla v4.1 (`run_20261205_220139.csv`): oscillazione laterale a `3.8–4.0 Hz` sul simulatore reale, overrun della deadline di `10 ms` al passaggio sul traguardo (`BuildSpeedProfile()` ~14 ms), inversione a fondo corsa post-override al Lap 1, e bias del ~2% sullo slip di trazione dovuto al raggio ruota posteriore.

### Modifiche implementate
- **Compensazione ritardo indipendente dal periodo & fix 3.8–4.0 Hz** (`lateral_mpc.hpp`, `lateral_mpc.cpp`, `racing_controller.hpp`, `parameters.param.yaml`):
  - Sostituito il buffer di ritardo fisso (`5 × 10 ms`) con uno storico dinamico a 16 coppie `(u, dt)` che integra esattamente `steer_delay_s` indipendentemente da `control_rate_hz`.
  - Aggiornato `steer_delay_s` da `0.045 s` a **`0.052 s`** (`46 ms` attuatore + `~6 ms` latenza media ROS 2).
  - Introdotto **speed-scheduled steering damping**: sopra `28 m/s`, i pesi `w_du` e `w_d2u` scalano linearmente da `1.0×` fino a `2.4×` a `73 m/s` (e il peso del primo step `k = 0` scala con `dt_mpc / dt_eff`), smorzando il modo a `3.8–4.0 Hz` ad alta velocità senza penalizzare l'agilità nelle curve lente.
- **ADMM warm-starting inter-step, early stopping & riallineamento post-override** (`lateral_mpc.hpp`, `lateral_mpc.cpp`):
  - Persistenza e shift dei vettori `(z_admm, y_admm)` tra campioni consecutivi con check di convergenza primale/duale (`2e-4`, max `45` iterazioni).
  - Quando l'emergency countersteer (`w_em > 0.05`) interviene sopra `7.45°`, `u_plan_` viene riallineato con decadimento esponenziale verso `u_cmd` e il warm-start ADMM viene resettato, eliminando il rischio di saturazione sul lato opposto (`-0.32 rad`) al rientro dall'override.
- **Rebuild asincrono del profilo velocità** (`racing_controller.hpp`, `racing_controller.cpp`):
  - Estratto `ComputeProfileBuffers(...)` e introdotto `LaunchAsyncProfileRebuild()` su un worker `std::thread` dedicato con doppio buffer (`v_prof_next_`, `a_prof_next_`) e swap atomico `O(1)` in `Step()`, eliminando l'overrun di `~14 ms` al taglio del traguardo.
  - Aggiunto guard `std::isfinite(...)` sugli ingressi di `Step()` (protezione NaN/Inf).
- **Calibrazione online `Rw_r` & spinta frenata rettilinea** (`racing_controller.hpp`, `racing_controller.cpp`):
  - Aggiunta calibrazione online del raggio ruota posteriore `rw_r_est_` (inizializzato a `0.3055 m` dai campioni free-rolling reali) usata nel calcolo di slip trazione e frenata posteriore.
  - In `AxBrakeMax(v)`, alzato il cap dischi caldi rettilinei da `1.18×` a **`1.26×`** e resa leggermente più pronta la ripartizione adattiva sul dritto (`sf > 6.5%`, gain `0.45`, clamp `[-0.14, +0.04]`).
- **Diagnostica estesa** (`racing_controller.hpp`, `control_node.cpp`):
  - Aggiunti `admm_iters`, `override_w` e `rw_r_est` in `Diagnostics`, con `RCLCPP_WARN_THROTTLE` automatico su ogni evento di emergency override e log esteso in `debug_log`.

### Validazione (Testbed 500 Hz + Simulatore Reale `run_20261206_211338.csv`)
- **Testbed 500 Hz (6 giri)**:
  - Nominale (`1.00`): **0 spin**, **0 border**, Lap 6 = `1'55.79''`, `dsteer_rms` `-14%` (`0.0131 rad`), `mpc avg` `-36%` (`0.237 ms`, `30.7` iterazioni ADMM totali).
  - Stress test (`-7%` rear grip): **0 spin**, **0 border**, `1'57.73''`, `max |alpha_r|` `8.2° → 5.2°`.
- **Simulatore reale (`run_20261206_211338.csv`, 9 giri / 50.09 km / 551.874 campioni)**:
  - **Miglior giro**: **`1'55.03''`** (Lap 8, **`-0.18 s` vs v4.1**, **`-3.17 s` vs v3**!), progressione `1'55.52'' → 1'55.43'' → 1'55.32'' → 1'55.30'' → 1'55.03''`.
  - **Stabilità**: **0 testacoda** su 50 km; 2 attivazioni dell'emergency countersteer (`[WARN] [OVERRIDE]` a `s = 4732–4782 m` nei Lap 0 e Lap 3, con brevi uscite `TL = 1.39%` e `0.83%`, poi **0.00% track limits** su tutti gli altri 7 giri e `max |e_y| = 0.54–0.79 m`, mediano `~2.0 cm`).
  - **Frenata & bilanciamento**: `sbf90 = 10.5%`, **`sbr90 = 5.2%`** (era `3.4%` in v4.1 e `1.9%` in v3!), `ax p10 = -22.3 m/s²`, `Full gas = 41.2%`.
  - **Spettro 3–6 Hz (`vx > 30 m/s`)**: `13.59 mrad` RMS con picco a `3.66 Hz` (quasi invariato rispetto ai `13.8 mrad` di v4.1) → conferma che il modo a ~3.7 Hz non è guidato solo da `w_du`/`T_d` e andrà investigato sul guadagno laterale `w_ey`/`w_course` o sul simulatore in una futura v4.3.
- **Build ROS 2**: `check_params.py` 0 mismatch, `colcon build --symlink-install` 0 errori / 0 warning.

---

## Storico Versioni Precedenti (Sintesi)

### v4.1 — 2026-12-05 (`1'55.21''` reale, 0 spin, 0.00% track limits su 6 giri)
- Separazione margine frenata rettilinea (`0.97`, warm cap `1.18×`) vs trail-braking in curva (`0.83`).
- Soglia blocco downshift in curva abbassata da `12.0` a `8.5 m/s²`.
- Introdotto emergency countersteer (`|alpha_r| > 7.45°`, blend verso `-1.8 * alpha_r`).
- Soglie lap-to-lap speed adaptation aggiornate (`|alpha_r| < 4.47°`, `|e_y| < 0.72 m`, cap `1.12`).
- **Simulatore reale (`run_20261205_220139.csv`)**: **`1'55.21''`** (`-2.99 s` vs v3), **0 spin** (incluso Lap 0), **0.00% track limits**, `|e_y|` mediano `~2 cm` / max `0.75 m`, frenata rettilinea `-19.7 m/s²` mediana (`-1.1 s/giro`).

### v4 — 2026-12-05 (`1'56.02''` reale, 1 spin al Lap 0 poi 0 spin per 6 giri)
- Introdotta lap-to-lap speed adaptation (ILC-like, bin da `20 m`).
- Brake bias adattivo su slip (`bias_adapt_`) + ABS con termine derivativo clampato (`abs_kd = 0.04`).
- Trazione uscita curva rilassata + vincolo anti-sottosterzo `alpha_f_limit = 0.155 rad` nell'MPC.
- **Simulatore reale (`run_20261205_205758.csv`)**: **`1'56.02''`** (`-2.18 s` vs v3), `|alpha_f| p95` abbattuto da `15.0° → 4.52°`, `max |e_y|` da `3.75 m → 0.65 m`, `0.00%` track limits.

### v3 — 2026-12-05 (`1'58.20''` reale, 0 spin, 0.00% track limits)
- Sostituito PID laterale con **Delay-Compensated Nonlinear RTI-MPC** (25 step / 1.0 s, Smith predictor `45 ms`, Crank-Nicolson, ADMM QP senza librerie esterne oltre Eigen3, modello `Cm = 1.32`).
- Identificazione completa da 361.879 campioni a 500 Hz (`Iz = 1326.3 kg·m²`, Pacejka `Bf/Cf/Br/Cr`, `R²(ay) = 0.9945`, ritardo sterzo `44 ms`).
- Speed profiler accoppiato a 2 assi + osservatore online efficacia freni carboceramici `brake_eff_`.

### v1 / v2 — Baseline (2026-12-05)
- Controllore PID laterale + profilo singolo asse (`2'04''` conservativo; 1–12 spin/giro quando spinto).
