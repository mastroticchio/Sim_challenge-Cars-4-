# Yas Marina Vehicle Model & Constraints — Datasheet per Ottimizzazione Traiettoria

Questo documento raccoglie **tutti i parametri fisici ufficiali e identificati sperimentalmente** (su ~360.000 campioni a 500 Hz del simulatore `linux_simulator_eva_sim_challenge_YasMarina`, $R^2 = 0.9945$–$0.99999$) per la generazione della traiettoria a tempo minimo e del profilo di velocità.

---

## 1. Massa e Geometria (Specifica ufficiale)

| Parametro | Simbolo | Valore | Unità |
|---|---:|---:|---|
| Massa veicolo | $m$ | `720.0` | kg |
| Distanza asse anteriore – CoG | $l_f$ (`a`) | `1.760` | m |
| Distanza asse posteriore – CoG | $l_r$ (`b`) | `1.355` | m |
| Passo | $L = l_f + l_r$ | `3.115` | m |
| Altezza CoG | $h$ | `0.358` | m |
| Carreggiata anteriore | $t_f$ | `1.6059` | m |
| Carreggiata posteriore | $t_r$ | `1.5105` | m |
| Raggio effettivo ruota anteriore (misurato) | $R_{w,f}$ | `0.3103` | m |
| Raggio effettivo ruota posteriore (motrice) | $R_{w,r}$ | `0.3109` | m |
| Momento d'inerzia d'imbardata (identificato) | $I_z$ | `1326.3` | kg·m² |
| Gravità | $g$ | `9.81` | m/s² |

- **Carico verticale statico**:
  - $F_{z0,f} = m g \frac{l_r}{L} = 3072.8\text{ N}$ (43.5%)
  - $F_{z0,r} = m g \frac{l_f}{L} = 3990.4\text{ N}$ (56.5%)
- **Semilarghezza di ingombro ruote anteriori**: $t_f / 2 = \mathbf{0.803\text{ m}}$ (più eventuale larghezza gomma ~0.15 m).

---

## 2. Aerodinamica (Yas Marina — bilanciamento spostato avanti rispetto a Monza)

| Parametro | Simbolo | Valore | Unità | Note |
|---|---:|---:|---|---|
| Densità aria | $\rho$ | `1.225` | kg/m³ | |
| Resistenza aerodinamica | $C_d A$ | `1.194` | m² | $c_2 = \frac{1}{2}\rho C_d A = 0.7313\text{ N·s}^2/\text{m}^2$ |
| Deportanza anteriore | $C_{l,f} A$ | `2.038` | m² | +11% rispetto a Monza (`1.832`) |
| Deportanza posteriore | $C_{l,r} A$ | `1.736` | m² | -11% rispetto a Monza (`1.948`) |

$$F_D = \frac{1}{2}\rho C_d A\, v^2, \qquad F_{z,\text{aero},f} = \frac{1}{2}\rho C_{l,f} A\, v^2, \qquad F_{z,\text{aero},r} = \frac{1}{2}\rho C_{l,r} A\, v^2$$

> **Implicazione per la traiettoria**: la deportanza è **54% anteriore / 46% posteriore**, mentre il peso statico è 43.5% ant / 56.5% post. Ad alta velocità la vettura è intrinsecamente **sovrasterzante** ($k_{us} \approx -0.000508\text{ rad·s}^2/\text{m}$): **l'asse posteriore è sempre l'asse limitante in curva** a qualsiasi velocità.

---

## 3. Pneumatici — Modello Pacejka d'Asse (Identificato dai log reali, $R^2(a_y) = 0.9945$)

Nel modello single-track (bicycle model) con sensibilità al carico effettiva d'asse (che **include già** la perdita dovuta al trasferimento di carico laterale tra ruota interna ed esterna):

$$F_{y,i}(\alpha_i, F_{z,i}) = F_{z,i} \cdot \left(d_{i0} + d_{i1}\frac{F_{z,i} - F_{z0,i}}{F_{z0,i}}\right) \cdot \sin\!\Big(C_i \arctan(B_i \alpha_i)\Big)$$

| Asse | $B$ | $C$ | $d_0$ | $d_1$ | Rigidezza iniziale $B C d_0$ | Picco $\alpha_{\text{peak}}$ |
|---|---:|---:|---:|---:|---:|---:|
| **Anteriore** | `13.013` | `1.623` | `1.770` | `-0.306` | `37.39` 1/rad | **`6.40°`** (`0.112 rad`) |
| **Posteriore** | `11.081` | `1.817` | `1.620` | `-0.242` | `32.62` 1/rad | **`6.06°`** (`0.106 rad`) |

> **Attenzione critica**: al posteriore $C_r = 1.817$ è molto ripido: **oltre $6.06^\circ$ di deriva la forza laterale crolla rapidamente** innescando testacoda.

### Limite reale di accelerazione laterale stazionaria $a_{y,\max}(v)$ (100% grip, asse posteriore limitante)

| Velocità $v$ [m/s] | $a_{y,\max,f}$ [m/s²] | $a_{y,\max,r}$ [m/s²] | **Limite reale vettura $a_{y,\max}$ [m/s²]** | Consigliato per traiettoria (`0.90–0.93`) |
|---:|---:|---:|---:|---:|
| `15` | 18.66 | **16.69** | **16.69** (1.70 G) | 15.0 – 15.5 |
| `25` | 20.82 | **18.08** | **18.08** (1.84 G) | 16.3 – 16.8 |
| `35` | 23.78 | **20.05** | **20.05** (2.04 G) | 18.0 – 18.6 |
| `45` | 27.16 | **22.50** | **22.50** (2.29 G) | 20.2 – 20.9 |
| `55` | 30.49 | **25.25** | **25.25** (2.57 G) | 22.7 – 23.5 |
| `65` | 33.19 | **28.11** | **28.11** (2.87 G) | 25.3 – 26.1 |
| `75` | 34.53 | **30.84** | **30.84** (3.14 G) | 27.8 – 28.7 |

### Aderenza longitudinale (frenata e trazione)
- **Singola gomma nominale (frenata dritta)**: $\mu_{0,f} = 1.80, \mu_{1,f} = -0.10$; $\mu_{0,r} = 1.66, \mu_{1,r} = -0.11$.
- **Slip longitudinale ottimale**: ~**9–11%** in frenata, ~**8–9%** in trazione (RWD, solo asse posteriore).
- **Accoppiamento combinato (ellisse di aderenza)**: in frenata e accelerazione includere sempre il trasferimento di carico longitudinale:
  $$\Delta F_{z,\text{lon}} = m \, a_x \, \frac{h}{L}, \qquad F_{z,f} = F_{z0,f} + F_{z,\text{aero},f} - \Delta F_{z,\text{lon}}, \qquad F_{z,r} = F_{z0,r} + F_{z,\text{aero},r} + \Delta F_{z,\text{lon}}$$
  *(Nota: in frenata $a_x < 0$ scarica il posteriore, quindi in trail-braking il limite laterale posteriore scende sensibilmente!)*

---

## 4. Motore, Cambio e Velocità di Punta (Trazione Posteriore — RWD)

- **Rapporti totali di trasmissione** $G_1 \dots G_6$:
  `[8.6894, 6.4416, 4.9733, 4.0048, 3.3550, 2.9188]`
- **Limitatore**: `8000 rpm` (upshift ottimale `~7850 rpm`).
- **Tempo di cambiata**: ~`0.18–0.20 s` di ritardo innesto marcia.
- **Freno motore a gas 0**: $T_{eb} \approx -30.0\text{ Nm}$ (forza alla ruota $F_{\text{coast}} = T_{eb} G_i / R_{w,r}$).
- **Velocità di punta reale sul rettilineo**: **~80.1 – 81.5 m/s** (~288–293 km/h), dove la forza motore in 6ª (`~4850 N`) bilancia il drag aerodinamico (`~4680 N` a 80 m/s).
- **Forza alla ruota**: $F_{\text{eng}} = \frac{T_e(\text{pedal}, \text{rpm}) \cdot G_i}{R_{w,r}}$ con $\text{rpm} = \frac{v \cdot G_i}{R_{w,r}} \cdot \frac{30}{\pi}$.

### Curva di coppia a pieno gas (`pedal = 1.00`)

| RPM | 2500 | 2750 | 3000 | 3250 | 3500 | 3750 | 4000 | 4250 | 4500 | 4750 | 5000 | 5250 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **T [Nm]** | 153.8 | 167.4 | 198.6 | 245.8 | 308.6 | 376.9 | 421.9 | 448.1 | 468.3 | 485.5 | 502.7 | 520.0 |

| RPM | 5500 | 5750 | 6000 | 6250 | 6500 | 6750 | 7000 | 7250 | 7500 | 7750 | 8000 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **T [Nm]** | **537.2** | 532.0 | 525.9 | 522.6 | 520.6 | 518.7 | 516.8 | 517.1 | 518.0 | 518.8 | 518.8 |

---

## 5. Impianto Frenante (con Modello Termico Carbon-Ceramico!)

- **Pressione massima comandabile per ruota**: Anteriore `90 bar`, Posteriore `50 bar` (il simulatore moltiplica il comando ROS in `bar` per `1e5` → `Pa`).
- **Guadagno coppia frenante a freddo** (giro 0 / inizio staccata dopo rettilineo lungo):
  - $K_{\text{brake},f} = 1.51 \times 10^{-4}\text{ Nm/Pa}$ per ruota
  - $K_{\text{brake},r} = 1.38 \times 10^{-4}\text{ Nm/Pa}$ per ruota
- **Effetto termico riscontrato in telemetria**: durante una staccata pesante i dischi carbon-ceramici si scaldano e il guadagno effettivo sale fino a **~1.75–1.85×** (da `1.45e-4` a `2.65e-4 Nm/Pa`), per poi raffreddarsi sul rettilineo ($\tau_{\text{cool}} \approx 6\text{ s}$).
- **Decelerazione reale raggiungibile sul dritto**: fino a **`-25` / `-29 m/s²`** (~2.6–3.0 G) a dischi caldi; a freddo ~`-22 m/s²` (limitata dalla pressione max a freddo).

---

## 6. Attuatori (Ritardi e Saturazioni misurati, $R^2 = 0.99999$)

| Attuatore | Ritardo puro | Dinamica / Rate limit | Saturazione |
|---|---:|---|---|
| **Sterzo (angolo ruota)** | `44.0 ms` | 1° ordine $\tau = 16.9\text{ ms}$, rate max **`3.63 rad/s`** | **`±0.320 rad`** (±18.3°) |
| **Acceleratore (`pedal`)** | `48.0 ms` | quasi istantaneo ($\tau \approx 1\text{ ms}$) | `[0, 1]` |
| **Freni (`pFL/FR`, `pRL/RR`)** | `~50–78 ms` | rate limit `~1060 bar/s` (ant), `~760 bar/s` (post) | `[0, 90]` / `[0, 50]` bar |

---

## 7. Vincoli Geometrici CRITICI per Generare una Traiettoria Veloce e Fattibile

Dall'analisi delle traiettorie precedenti (es. `optimal.csv`) e della pista Yas Marina (`inner_track_line.csv`, `outer_track_line.csv`, larghezza `10.3–13.1 m`):

1. **Curvatura massima geometrica (`|kappa|`)**:
   - Lo sterzo fisico satura a `0.320 rad` e il picco della gomma anteriore è a `6.4°`.
   - **`optimal.csv` aveva un picco al tornantino T5 di `|kappa| = 0.1087 1/m` (`R = 9.2 m`), che chiede `L·kappa = 0.339 rad > 0.320 rad` (fisicamente impossibile!)**.
   - **Vincolo consigliato**:
     $$|\kappa(s)| \le \mathbf{0.095\text{ m}^{-1}} \quad (R_{\min} \ge 10.5\text{ m})$$
2. **Derivata della curvatura (`|dκ/ds|`, continuità $G^2$ / $G^3$)**:
   - Nelle S veloci (es. T2–T3) un salto rapido di curvatura genera una coppia d'inerzia d'imbardata extra $\Delta F_y \approx \frac{I_z v^2 |\mathrm{d}\kappa/\mathrm{d}s|}{L}$ che scarica/satura il posteriore, e `optimal.csv` aveva rumore di curvatura locale (`-0.003` ↔ `-0.015` ogni 6 m).
   - **Vincolo consigliato**: traiettoria **liscia almeno $C^2$** (spline / penalità su $\mathrm{d}\kappa/\mathrm{d}s$ e $\mathrm{d}^2\kappa/\mathrm{d}s^2$), con $|\mathrm{d}\kappa/\mathrm{d}s| \le 0.0025\text{ m}^{-2}$ nelle curve veloci (`v > 35 m/s`).
3. **Margine dai bordi pista (`track_limits`)**:
   - La semicarreggiata anteriore è **`0.803 m`**.
   - **Vincolo consigliato per il CoG**: distanza minima da `inner_track_line.csv` e `outer_track_line.csv` $\ge \mathbf{1.20\text{ m}}$ (idealmente `1.25–1.35 m` nei punti di uscita veloce), così il controllore ha ~`0.40 m` di margine senza mai violare i track limits.
4. **Formato file CSV richiesto dal controllore**:
   - **3 righe** separate da virgola: riga 1 = `x [m]`, riga 2 = `y [m]`, riga 3 = `v_ref [m/s]` (circuito chiuso, spaziatura consigliata `0.5–1.0 m`).
