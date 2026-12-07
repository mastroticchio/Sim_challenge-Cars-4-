# Installazione Rapida — `base_software_control` (v4.4.3 — `1:45.408`, 0 spin)

Per avere il controllore subito funzionante nel container ADE (`sim_challenge_container`):

1. **Copia il pacchetto ROS 2** sostituendo la cartella `control`:
   ```bash
   cp -r Sim_Challenge/base_software_control/* ~/sim_challenge/sim_challenge_base_software/control/
   ```
2. **Copia le traiettorie e i file ILC** in `~/sim_challenge/traj_db/` (richiesti da `param/constants.param.yaml`, default attivo: `traj_filo5.csv` + `ilc_init_traj_filo5.csv`):
   ```bash
   mkdir -p ~/sim_challenge/traj_db
   cp Sim_Challenge/traj_db/*.csv ~/sim_challenge/traj_db/
   ```
3. **Verifica i bordi pista** (usati dai vincoli track-limit dell'MPC; già presenti anche in `Sim_Challenge/Yas_Marina/track_lines/`):
   - `~/sim_challenge/trajectory_db/track_lines/inner_track_line.csv`
   - `~/sim_challenge/trajectory_db/track_lines/outer_track_line.csv`
4. **Compila dentro il container ADE**:
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/sim_challenge/sim_interface/install/setup.bash
   cd ~/sim_challenge/sim_challenge_base_software
   colcon build --symlink-install
   ```
5. **Lancia il controllore** come di consueto (`base_software_control.launch.py`). All'avvio deve stampare:
   `ILC start-up profile loaded ... ilc_init_traj_filo5.csv (261 bins, mean scale 1.1187)` e `profile est lap 104.87 s`.
