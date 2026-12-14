# v4.6 Performance — candidato sperimentale Yas Marina

Pacchetto completo ROS2, da sostituire alla cartella control esistente. Conservare la traiettoria e i bordi attuali. Non contiene nuovi dati pista.

Dentro il container, dopo aver estratto lo ZIP in /tmp/v46:

```bash
export HOME=/home/mario
source /opt/ros/jazzy/setup.bash
source ~/sim_challenge/sim_interface/install/setup.bash
cd ~/sim_challenge/sim_challenge_base_software
mkdir -p ~/sim_challenge/backups
cp -a control ~/sim_challenge/backups/control_pre_v46_$(date +%Y%m%d_%H%M%S)
cp -a /tmp/v46/base_software_control/. control/
colcon build --symlink-install --packages-select base_software_control
source install/setup.bash
ros2 launch base_software_control base_software_control.launch.py
```

Configurazione iniziale: grip 0.95, margine trail braking 0.85–0.97, limite CSV conservato. Per confronto, grip 0.90 e poi 0.97 via ros2 param set /polimove/base_software_control grip_scale 0.97. Cambiare un parametro alla volta; verificare giri validi, errori laterali, interventi ESP/ABS/TC e tempi MPC. Il cap CSV può essere disabilitato in constants.param.yaml (riavvio necessario), solo dopo confronto del profilo.

Modifiche: warm start frazionario primal/dual, reset duale se QP non convergente, riuso rollout iniziale, picco slip posteriore ricalcolato sui primi 8 intervalli dopo override, proiezione sequenziale dei limiti QP quando compatibili, derivata Pacejka senza floor, derivata metrica Frenet saturata, capacità pneumatici condivisa tra feedforward e rollout, rimozione variabili morte, esposizione pesi aggiuntivi. Conservati ABS/TC/ESP, anti-windup e modello identificato. Non introdotto combined slip aggiuntivo (rischio doppio conteggio e assenza di identificazione combinata); non modificata la discretizzazione CN, né ridotte iterazioni RTI/ADMM. Non sostituiti i governor con un minimo. Nessun tempo sul giro garantito.

Verifica locale: compilazione dei due moduli C++ con GCC C++20 e Eigen, -Wall -Wextra -Wpedantic; smoke test MPC 450 chiamate a velocità 10–80 m/s e curvature 0, ±0.002 m^-1 con stato imposto, nessun fault o comando non finito/fuori limite. Non è una simulazione closed-loop. ROS2 e custom_msgs non disponibili nell'ambiente di verifica: build colcon e prova pista da eseguire nel container originale.
