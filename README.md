# Perseguição aérea ar-ar (aero_pursuit)

Simulação de um multicóptero perseguidor (PX4 x500 com câmera RGB-D, fixa ou em gimbal) que detecta,
rastreia e persegue um drone alvo. ROS 2 Jazzy, PX4 SITL, Gazebo Harmonic ou Isaac Sim.

Cadeia: câmera → rastreador visual (TrackerVit, OpenCV DNN) → filtro de Kalman → **MPC** (acados) →
PX4 offboard. O MPC tem duas formulações, escolhidas por `mpc.params.yaw_mode`:

- `0`: **translacional**, que só planeja a translação; o rumo fica fixo;
- `3`: **perception-aware (PAMPC)**, que otimiza também o rumo relativo ao alvo.

A operação é pela estação de solo web (GCS), no navegador. Cenários tornam cada ensaio
reproduzível, e estudos rodam lotes de ensaios.

## Instalar e compilar

Ubuntu 24.04. O `install.sh` é idempotente e instala ROS 2 + Gazebo, PX4 (commit testado),
Micro-XRCE-DDS, OpenCV ≥ 4.9, acados e o workspace:

```bash
git clone --recursive git@github.com:LuccasMarchetti/multicopter_aero_pursuit_sim.git
cd multicopter_aero_pursuit_sim
./install.sh                 # ./install.sh --check mostra o que falta
```

Para recompilar à mão:

```bash
ros2_ws/src/aero_pursuit/models/download_models.sh   # modelo ONNX do rastreador (não vem no git)
cd ros2_ws && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash && colcon test             # testes
```

## Rodar um ensaio

Pela GCS: `./aero install` (uma vez), depois `aero view`. Abra a aba **Simulation** → **▶ Start**,
e depois **Scenarios** → ▶.

Pelo terminal, headless, com gravação em `datasets/`:

```bash
ros2_ws/run_scenario.sh figure8_basic      # cenário de scenarios/; GUI=1 abre o Gazebo
ros2_ws/sim_manager.sh status | logs | stop
```

Os campos de um cenário estão comentados em `scenarios/reference.yaml`.

## Rodar um estudo

Um estudo combina cenários × variantes × repetições e grava um `summary.csv`:

```bash
aero study scenarios/studies/yaw_camera_speed.yaml        # ou pela GCS: Simulation → Batch studies
aero study status
ros2 run aero_pursuit analyze_study.py datasets/studies/<estudo>_<data>
```

Os estudos da monografia estão em `scenarios/studies/`.

## Estrutura

| Pasta | Conteúdo |
|---|---|
| `ros2_ws/src/aero_pursuit` | Nós C++: percepção, estimação, controle (`src/control/mpc.cpp`, `acados/pursuit_ocp.py`), cenários, gravação |
| `ros2_ws/src/aero_pursuit_gcs` | GCS web (Python + JS) |
| `ros2_ws/*.sh` | Simulação Gazebo (`sim_manager.sh`, `launch_gz_and_drones.sh`), instaladores |
| `scenarios/` | Cenários, estudos (`studies/`) e vídeos do TCC (`videos_tcc/`) |
| `isaac/` | Mundo Isaac Sim (Pegasus) |
| `docker/` | Imagens Gazebo + GCS e perseguidor na Raspberry Pi |
| `tools/videos/` | Gravação dos vídeos do TCC |
| `aero`, `launcher/` | Comando `aero` e lançador das GCSs da rede |

### Comandos `aero`

Rode `aero` sem argumentos para ver a lista. Os principais são `aero status`, `aero view`,
`aero sim gazebo|isaac`, `aero sim start|stop`, `aero study ...`, `aero build` e `aero update`.

### Isaac Sim

Precisa de uma GPU RTX. Rode `aero isaac setup` uma vez e depois `aero sim isaac`; a GCS passa a
usar o Isaac. O lado do mundo está em `isaac/host.sh` e o lado ROS em `isaac_world.launch.xml`.

### Raspberry Pi

O perseguidor também roda embarcado numa Raspberry Pi 5, com o simulador no PC:

```bash
docker/pursuer.sh build <usuario@pi>
docker/pursuer.sh run <usuario@pi>
```

Na GCS, escolha **Simulation** → *Pursuer execution* = `remote`.
