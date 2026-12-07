# mintime_qss — linea e profilo di velocità a tempo minimo (quasi-statico)

Dai bordi `inner_track_line.csv` / `outer_track_line.csv` genera la traiettoria ottimizzata e il profilo di velocità
già pronti per il controllore (che non ricalcola più il profilo).

## Installazione ed esecuzione

```bash
pip install casadi numpy scipy matplotlib
python3 mintime_qss.py --inner inner_track_line.csv --outer outer_track_line.csv --out out_yas
python3 mintime_qss.py --help          # tutti i parametri
```

Tempo di calcolo: circa 1,5 minuti (IPOPT, 2113 nodi a 2,5 m).

## Cosa fa

1. **Pista**: centerline dai due bordi, spline periodica, larghezze sinistra/destra per ray casting lungo le normali.
2. **NLP a tempo minimo** (CasADi + IPOPT), variabile indipendente = ascissa della centerline.
   - Stati: scostamento laterale n, angolo relativo ξ, velocità v, curvatura κ.
   - Controlli: dκ/ds, forza motrice, freno anteriore, freno posteriore.
   - Modello a due assi:
     - deportanza e trasferimento di carico longitudinale;
     - picco Pacejka identificato e sensibile al carico, per asse;
     - ellisse d'aderenza per asse;
     - carico da accelerazione d'imbardata Iz·v²·|dκ/ds|/L (come nel controllore);
     - inviluppo motore sulle 6 marce, limiti di pressione freni, resistenza aerodinamica.
   - Vincoli: |κ| ≤ 0,095 m⁻¹, margini dai bordi.
3. **Linea finale**: spline quintica periodica, ricampionata a 0,5 m; ψ, κ e dκ/ds analitici.
4. **Profilo di velocità finale**: passata forward-backward con lo stesso modello sulla geometria finale.
   Garantisce che la v esportata sia fattibile per il modello sulla linea esportata. Concorda con l'NLP entro 0,1 s.
5. **Controllo ruote**: le 4 impronte (± metà carreggiata + 0,15 m di mezza larghezza gomma, deriva stazionaria
   stimata) devono restare a ≥ `wheel_clear_min` (0,35 m) dentro i bordi. Dove non succede, il margine viene alzato
   localmente e l'NLP viene risolto di nuovo.

## Output (`--out`)

| File | Contenuto |
|---|---|
| `reference_line.csv` | 3 righe: x, y, v — formato del controllore |
| `reference_line_g0.86.csv`, `_g0.89.csv` | stessa linea, profili con grip 0,86 / 0,89 (per le prove) |
| `trajectory_extended.csv` | 7 righe: s, x, y, ψ, κ, v, ax — stesso formato a righe |
| `trajectory_table.csv` | colonne con intestazione (analisi, MATLAB) + clearance ruote |
| `summary.json` | tempo stimato, controlli, tutti i parametri usati |
| `trajectory.png` | mappa colorata per velocità, v(s), ax/ay(s) |

## Parametri principali

| Parametro | Default | Significato |
|---|---|---|
| `--grip-lat`, `--grip-brake`, `--grip-drive` | 0.92 | frazione del limite identificato usata (non c'è più l'adattamento giro-giro) |
| `--grip-variants` | `0.86,0.89` | profili extra sulla stessa linea |
| `--brake-cap-factor` | 1.18 | guadagno freni rispetto al freddo nominale (come il controllore v4.4) |
| `--rear-brake-factor` | 0.85 | capacità frenante posteriore (come `AxBrakeTrailMax`) |
| `--drive-scale` | 0.95 | inviluppo motore (perdite di cambiata) |
| `--yaw-k` | 0.65 | peso del carico da accelerazione d'imbardata |
| `--wheel-clear-min` | 0.35 | m tra bordo gomma e linea di confine sulla traiettoria pianificata |
| `--cog-margin` | 1.30 | margine iniziale del baricentro dai bordi |
| `--kappa-max` | 0.095 | curvatura massima (sterzo 0,32 rad) |
| `--reverse` | off | inverte il senso di marcia rispetto all'ordine dei punti dei bordi |

## Ipotesi da verificare

- **Senso di marcia** = ordine dei punti nei file dei bordi (antiorario). Se il vostro `reference_line.csv` originale
  va al contrario, usate `--reverse`.
- Il primo punto è il più vicino a `inner[0]` (presunto traguardo).
- I bordi usano solo le righe 1–2 (x, y); quota/pendenze (righe 3–5) sono ignorate.
- Il tempo stimato è quello del **modello**. La v4.4 ha girato circa 2 s sopra il proprio profilo: aspettatevi uno scarto simile.
