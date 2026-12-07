#!/usr/bin/env python3
"""
Ottimizzazione dei parametri della funzione costo dell'MPC (e del grip del profilo) per minimizzare
il tempo sul giro, usando come simulatore il testbed con la pianta laterale IDENTIFICATA
(Iz ~ 780 kg m^2, rilassamento gomma anteriore ~ 0.58 m), che riproduce i testacoda reali.

Algoritmo: CMA-ES (implementazione numpy, nessuna dipendenza extra), valutazione ROBUSTA su piu'
varianti di pianta in parallelo. Ogni candidato viene penalizzato per testacoda, uscite di pista,
deriva posteriore eccessiva e oscillazione a 4 Hz.

Uso (DENTRO il container):
    docker exec -it sim_challenge_container bash
    cd /home/mbb/sim_challenge/mpc_tuning && ./build.sh
    python3 tune_mpc.py --gens 30                 # ottimizzazione
    python3 tune_mpc.py --resume --gens 20        # riprende dallo stato salvato
    python3 tune_mpc.py --validate best.json      # solo validazione di un set di parametri
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
BIN = os.path.join(HERE, "testbed_tune")
TRAJ_DEFAULT = "/home/mbb/sim_challenge/traj_db/traj_filo3.csv"

# ------------------------------------------------------------------------------------------------
# Spazio di ricerca: (nome, min, max, scala log?, valore iniziale = set che ha fatto 1'47" in pista)
# ------------------------------------------------------------------------------------------------
PARAMS = [
    ("mpc_w_ey",          1.0,   40.0, True,  5.0),
    ("mpc_w_course",      2.0,   64.0, True,  8.0),
    ("mpc_w_yaw",         0.5,   20.0, True,  3.0),
    ("mpc_w_du",         20.0,  300.0, True, 90.0),
    ("grip_scale",        0.70,   0.95, False, 0.795),
    ("brake_grip_scale",  0.80,   1.00, False, 0.95),
    ("mpc_alpha_r_limit", 0.060,  0.100, False, 0.088),
]

# Parametri fissi passati a ogni prova (come nella configurazione reale)
FIXED = {"use_csv_speed": 1}

# Scenari di robustezza della pianta: (nome, Iz, sigma_f, sigma_r, grip posteriore)
SCENARIOS = [
    ("nominale",   780.0, 0.58, 0.10, 1.00),
    ("Iz_basso",   700.0, 0.50, 0.05, 1.00),
    ("Iz_alto",    900.0, 0.70, 0.20, 1.00),
    ("grip_-3%",   780.0, 0.58, 0.10, 0.97),
]
CTRL_IZ = 1326.3   # Iz usato dal controllore attuale (constants.param.yaml)

# Penalita'
SPIN_BASE = 200.0         # [s] un testacoda costa sempre piu' di qualunque giro valido
TOUCH_PER_SAMPLE = 0.05   # [s] per campione a 100 Hz con una ruota sulla linea bianca
AR_SOFT_DEG = 5.5         # [deg] deriva posteriore oltre cui si penalizza
AR_PEN = 5.0              # [s/deg]
RMS4_SOFT = 6.0           # [mrad] oscillazione 4 Hz oltre cui si penalizza
RMS4_PEN = 0.5            # [s/mrad]


def to_params(u):
    """u in [0,1]^n -> dizionario di parametri fisici."""
    out = {}
    for ui, (name, lo, hi, lg, _) in zip(u, PARAMS):
        ui = float(np.clip(ui, 0.0, 1.0))
        out[name] = lo * (hi / lo) ** ui if lg else lo + ui * (hi - lo)
    return out


def to_unit(p):
    u = []
    for name, lo, hi, lg, _ in PARAMS:
        v = p[name]
        u.append(math.log(v / lo) / math.log(hi / lo) if lg else (v - lo) / (hi - lo))
    return np.clip(np.array(u), 0.0, 1.0)


def run_one(params, scen, traj, laps):
    name, iz, sf, sr, rg = scen
    args = [BIN, str(iz), str(sf), str(sr), str(CTRL_IZ), str(laps), "-", "0", f"plant_rear_grip={rg}"]
    args += [f"{k}={v}" for k, v in {**FIXED, **params}.items()]
    env = dict(os.environ, TRAJ=traj)
    try:
        out = subprocess.run(args, capture_output=True, text=True, timeout=240, env=env).stdout
        line = [l for l in out.splitlines() if l.startswith("RESULT ")][-1]
        return json.loads(line[7:])
    except Exception as e:  # crash / timeout = trattato come testacoda immediato
        return {"laps": [], "spins": 1, "spin_dist": 0.0, "dist": 0.0, "track_len": 5200.0,
                "touch": 0, "max_ey": 99, "max_ar_deg": 99, "max_af_deg": 99, "rms4hz_mrad": 99, "error": str(e)}


def score_run(r, laps):
    """Costo di una singola prova [s]: media dei giri dal 2 in poi + penalita'."""
    if r["spins"] > 0 or len(r["laps"]) < laps:
        frac = min(r["dist"] / max(laps * r["track_len"], 1.0), 1.0)
        return SPIN_BASE + 100.0 * (1.0 - frac)
    lt = float(np.mean(r["laps"][1:])) if laps > 1 else r["laps"][0]
    pen = TOUCH_PER_SAMPLE * r["touch"]
    pen += AR_PEN * max(r["max_ar_deg"] - AR_SOFT_DEG, 0.0)
    pen += RMS4_PEN * max(r["rms4hz_mrad"] - RMS4_SOFT, 0.0)
    return lt + pen


def evaluate_batch(cands, traj, laps, workers):
    """cands: lista di dict parametri -> lista di (costo aggregato, dettagli per scenario)."""
    jobs = [(i, s) for i in range(len(cands)) for s in SCENARIOS]
    with ThreadPoolExecutor(max_workers=workers) as ex:
        futs = {ex.submit(run_one, cands[i], s, traj, laps): (i, s[0]) for i, s in jobs}
        res = {k: f.result() for f, k in futs.items()}
    out = []
    for i in range(len(cands)):
        det = {s[0]: res[(i, s[0])] for s in SCENARIOS}
        costs = np.array([score_run(det[s[0]], laps) for s in SCENARIOS])
        # aggregazione robusta: meta' media, meta' caso peggiore
        out.append((0.5 * costs.mean() + 0.5 * costs.max(), det, costs))
    return out


def fmt(p):
    return " ".join(f"{k}={v:.4g}" for k, v in p.items())


def write_outputs(best, prefix="best"):
    p = best["params"]
    with open(os.path.join(HERE, f"{prefix}.json"), "w") as f:
        json.dump(best, f, indent=2)
    with open(os.path.join(HERE, f"{prefix}_ros2_param_set.sh"), "w") as f:
        f.write("#!/bin/bash\n# Applica i parametri ottimizzati al controllore in esecuzione\n")
        for k, v in p.items():
            f.write(f"ros2 param set /polimove/base_software_control {k} {v:.6g}\n")
    with open(os.path.join(HERE, f"{prefix}_parameters.yaml.txt"), "w") as f:
        f.write("# Da copiare in param/parameters.param.yaml (sezione ros__parameters)\n")
        for k, v in p.items():
            f.write(f"      {k}: {v:.6g}\n")


def validate(params, traj, laps, workers):
    print(f"\nVALIDAZIONE ({laps} giri) su {os.path.basename(traj)}: {fmt(params)}")
    (agg, det, costs), = evaluate_batch([params], traj, laps, workers)
    for (s, *_), c in zip(SCENARIOS, costs):
        r = det[s]
        print(f"  {s:10s} costo {c:7.2f} | giri {r['laps']} | spin {r['spins']} touch {r['touch']} "
              f"max|ey| {r['max_ey']:.2f} m max|ar| {r['max_ar_deg']:.2f} deg rms4Hz {r['rms4hz_mrad']:.2f} mrad")
    print(f"  costo aggregato {agg:.3f}")
    return agg


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--traj", default=TRAJ_DEFAULT)
    ap.add_argument("--laps", type=int, default=5, help="giri per prova (costo = media dei giri 2..N); >=5 perche' l'ILC alza la velocita' a ogni giro")
    ap.add_argument("--gens", type=int, default=30)
    ap.add_argument("--popsize", type=int, default=10)
    ap.add_argument("--sigma", type=float, default=0.15, help="passo iniziale (spazio normalizzato [0,1])")
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 4) - 2))
    ap.add_argument("--resume", action="store_true")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--validate", metavar="JSON", help="valida i parametri di un file json e termina")
    a = ap.parse_args()

    if not os.path.exists(BIN):
        sys.exit("testbed_tune non trovato: eseguire prima ./build.sh dentro il container")

    if a.validate:
        p = json.load(open(a.validate))["params"]
        validate(p, a.traj, max(a.laps, 6), a.workers)
        validate(p, "/home/mbb/sim_challenge/traj_db/optimal.csv", 3, a.workers)
        return

    n = len(PARAMS)
    state_f = os.path.join(HERE, "cma_state.json")
    hist_f = os.path.join(HERE, "history.jsonl")
    rng = np.random.default_rng(a.seed)

    # --- parametri CMA-ES standard (Hansen) ---
    lam = a.popsize
    mu = lam // 2
    w = np.log(mu + 0.5) - np.log(np.arange(1, mu + 1))
    w /= w.sum()
    mueff = 1.0 / np.sum(w ** 2)
    cc = (4 + mueff / n) / (n + 4 + 2 * mueff / n)
    cs = (mueff + 2) / (n + mueff + 5)
    c1 = 2 / ((n + 1.3) ** 2 + mueff)
    cmu = min(1 - c1, 2 * (mueff - 2 + 1 / mueff) / ((n + 2) ** 2 + mueff))
    damps = 1 + 2 * max(0, math.sqrt((mueff - 1) / (n + 1)) - 1) + cs
    chiN = math.sqrt(n) * (1 - 1 / (4 * n) + 1 / (21 * n * n))

    if a.resume and os.path.exists(state_f):
        st = json.load(open(state_f))
        m, sigma = np.array(st["m"]), st["sigma"]
        C, pc, ps = np.array(st["C"]), np.array(st["pc"]), np.array(st["ps"])
        gen0, best = st["gen"], st["best"]
        print(f"Ripreso dalla generazione {gen0}, miglior costo {best['cost']:.3f}")
    else:
        m = to_unit({name: x0 for name, *_, x0 in PARAMS})
        sigma, C, pc, ps, gen0 = a.sigma, np.eye(n), np.zeros(n), np.zeros(n), 0
        p0 = to_params(m)
        print(f"Valutazione del punto di partenza: {fmt(p0)}")
        (c0, det0, costs0), = evaluate_batch([p0], a.traj, a.laps, a.workers)
        best = {"cost": float(c0), "params": p0, "costs": costs0.tolist(), "gen": 0}
        print(f"  costo iniziale {c0:.3f}  (per scenario: {np.round(costs0, 2).tolist()})")

    print(f"CMA-ES: {n} parametri, popolazione {lam}, {len(SCENARIOS)} scenari, {a.workers} processi paralleli\n")
    for gen in range(gen0 + 1, gen0 + a.gens + 1):
        t0 = time.time()
        evals, ev_ = np.linalg.eigh(C)
        evals = np.maximum(evals, 1e-20)
        B, Dg = ev_, np.sqrt(evals)
        Z = rng.standard_normal((lam, n))
        Y = Z @ np.diag(Dg) @ B.T
        X = m + sigma * Y
        Xc = np.clip(X, 0.0, 1.0)            # valutazione sul punto proiettato nei limiti
        cands = [to_params(x) for x in Xc]
        res = evaluate_batch(cands, a.traj, a.laps, a.workers)
        f = np.array([r[0] for r in res]) + 1e3 * np.sum((X - Xc) ** 2, axis=1)  # penalita' fuori limite
        order = np.argsort(f)

        with open(hist_f, "a") as fh:
            for i in range(lam):
                fh.write(json.dumps({"gen": gen, "cost": float(f[i]), "params": cands[i],
                                     "costs": res[i][2].tolist()}) + "\n")
        if f[order[0]] < best["cost"]:
            i = order[0]
            best = {"cost": float(f[i]), "params": cands[i], "costs": res[i][2].tolist(), "gen": gen}
            write_outputs(best)

        # --- aggiornamento CMA-ES ---
        y_w = w @ Y[order[:mu]]
        m = m + sigma * y_w
        Cinvsqrt = B @ np.diag(1 / Dg) @ B.T
        ps = (1 - cs) * ps + math.sqrt(cs * (2 - cs) * mueff) * (Cinvsqrt @ y_w)
        hsig = np.linalg.norm(ps) / math.sqrt(1 - (1 - cs) ** (2 * gen)) / chiN < 1.4 + 2 / (n + 1)
        pc = (1 - cc) * pc + hsig * math.sqrt(cc * (2 - cc) * mueff) * y_w
        Yk = Y[order[:mu]]
        C = ((1 - c1 - cmu) * C + c1 * (np.outer(pc, pc) + (1 - hsig) * cc * (2 - cc) * C)
             + cmu * (Yk.T @ np.diag(w) @ Yk))
        C = 0.5 * (C + C.T)
        sigma *= math.exp((cs / damps) * (np.linalg.norm(ps) / chiN - 1))
        sigma = float(np.clip(sigma, 1e-3, 0.5))

        json.dump({"m": m.tolist(), "sigma": sigma, "C": C.tolist(), "pc": pc.tolist(), "ps": ps.tolist(),
                   "gen": gen, "best": best}, open(state_f, "w"))
        nsp = sum(1 for r in res for s in SCENARIOS if r[1][s[0]]["spins"] > 0)
        print(f"gen {gen:3d} | migliore gen {f[order[0]]:7.3f} | mediana {np.median(f):7.2f} | "
              f"testacoda {nsp:2d}/{lam * len(SCENARIOS)} | sigma {sigma:.3f} | "
              f"BEST {best['cost']:.3f} | {time.time() - t0:5.1f} s", flush=True)

    print("\n=== MIGLIOR SET ===")
    print(fmt(best["params"]))
    print(f"costo {best['cost']:.3f} (scenari {np.round(best['costs'], 2).tolist()})")
    write_outputs(best)
    validate(best["params"], a.traj, max(a.laps, 6), a.workers)
    print("\nFile scritti: best.json, best_ros2_param_set.sh, best_parameters.yaml.txt, history.jsonl")


if __name__ == "__main__":
    main()
