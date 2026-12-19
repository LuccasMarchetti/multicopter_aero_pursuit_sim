# Perseguição aérea ar-ar com MPC (aero_pursuit)

Simulação de um multicóptero perseguidor (PX4 x500 com câmera RGB-D, fixa ou em gimbal de arfagem)
que detecta, rastreia e persegue outro drone, mantendo uma distância fixa dele. Roda com ROS 2 Jazzy,
PX4 SITL e **Gazebo Harmonic** ou **Isaac Sim 5.1** (via Pegasus). É a simulação do TCC
*Controle preditivo aplicado à perseguição aérea entre multirrotores* (EESC-USP).

```
câmera RGB + profundidade ─► vision_tracker ─► target_estimator ─► pursuit_controller ─► offboard_control ─► PX4
 (Gazebo ou Isaac Sim)       TrackerVit (ONNX)    filtro de Kalman     MPC (acados) +       setpoints de
                             caixa + profundidade  posição/vel. rel.   supervisor de modos   velocidade/aceleração
                                    ▲                                         │
                  target_acquisition: 1ª caixa pela verdade do simulador     └─► gimbal (arfagem da câmera)
```

- **Percepção**: o TrackerVit segue o alvo na imagem; a profundidade vem de um percentil baixo dos
  pixels da caixa (a face do alvo). Sem profundidade válida, publica só a direção (linha de visada).
- **Estimação**: filtro de Kalman de velocidade constante, no referencial ENU do perseguidor.
  No modo **onisciente** a medida é a posição exata do simulador (referência sem visão).
- **Controle**: MPC sobre um duplo integrador 3D, resolvido a cada ciclo (20 Hz) pelo acados, com
  limites de aceleração, velocidade e taxa de guinada. Duas formulações, em `mpc.params.yaw_mode`:
  - `0` **translacional**: planeja só a translação até o ponto a `target_distance` do alvo;
  - `3` **perception-aware (PAMPC)**: otimiza também o rumo, para manter o alvo no campo de visão.
- **Supervisor**: `TRACKING` (estimativa recente) → `COASTING` (extrapola por até `coast_timeout`)
  → `LOST` (para de comandar; o PX4 segura a posição). `APPROACH` quando só há direção, sem distância.

## Instalação

**Nativa** (Ubuntu 24.04). O `install.sh` é idempotente: instala só o que falta (ROS 2 Jazzy +
Gazebo, PX4 no commit testado, Micro-XRCE-DDS, OpenCV ≥ 4.9 com TrackerVit, acados, modelo ONNX)
e compila o workspace. Leva de 40 a 60 min na primeira vez.

```bash
git clone --recursive git@github.com:LuccasMarchetti/multicopter_aero_pursuit_sim.git
cd multicopter_aero_pursuit_sim
./install.sh --check        # diagnóstico: o que falta nesta máquina
./install.sh                # instala e compila
./aero install              # GCS como serviço + comando `aero` + início automático
```

**Docker** (qualquer Linux; nada de ROS no host). A imagem tem Gazebo, PX4, OpenCV, acados e a
GCS; o código é montado do repositório e compilado num volume.

```bash
./aero install --docker     # constrói a imagem na primeira vez (~30-50 min) e sobe a GCS
aero build                  # recompila depois de editar C++ ou mensagens
```

**Isaac Sim** (opcional): precisa de GPU NVIDIA RTX (driver ≥ 550). `aero isaac setup` instala, uma
vez, o Isaac Sim 5.1, o Pegasus e o PX4 do lado do Isaac; depois `aero sim isaac` troca o simulador
da GCS (`aero sim gazebo` volta). O lado ROS continua sendo o mesmo workspace.

Recompilar à mão (nativo):

```bash
cd ros2_ws && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test --packages-select aero_pursuit && colcon test-result --verbose
```

O solver do MPC é gerado e compilado pelo acados na primeira vez que um par (N, dt) é usado e
fica em cache (`~/.cache/aero_pursuit/acados`). Até lá, o controlador usa o solver padrão (N=20, dt=0,1 s).

## Operação pela GCS (estação de solo no navegador)

Tudo se opera por uma página web: iniciar a simulação, ver a câmera, selecionar o alvo, mudar
parâmetros, rodar cenários e estudos, pilotar com joystick e rever gravações.

```bash
aero view       # abre a GCS deste computador (http://localhost:8095 nativo, :8080 no Docker)
aero access     # endereços para outro computador: https://<ip>:8443/?token=...
aero status     # GCS, simulador escolhido, simulação e fator de tempo real (RTF)
```

De outro computador basta um navegador: abra o link `https://<ip>:8443/?token=...` que o `aero access`
mostra e aceite o certificado autoassinado uma vez. Fora da rede local, aba **Network** → **Start
tunnel** cria um link público (Cloudflare) protegido pelo mesmo token.

Uma perseguição, passo a passo:

1. **Simulation**: escolha o simulador, a câmera (fixa ou gimbal) e o joystick, e clique em **▶ Start**.
2. **Pursuit**: arraste um retângulo sobre o alvo no vídeo para iniciar o rastreador (botão direito
   ou Esc para parar), ou ligue o **modo onisciente** para perseguir sem visão.
3. Mova o alvo com o joystick (abaixo) ou rode um cenário em **Scenarios** → ▶.
4. **Control** e **Parameters** mudam a distância, os pesos e a formulação do MPC com a simulação rodando.

As demais abas: **Drones** (veículo comandado, drones-alvo, pausar/resetar o mundo), **Plots**
(séries da telemetria), **Video** (codec, resolução, taxa), **Topics** (inspecionar e publicar) e
**Help**. O painel ao lado do vídeo mostra a cena 3D com as trajetórias e a predição do MPC (amarela),
e a vista **Gazebo** é uma câmera livre do simulador.

### Joystick

O controle pode estar ligado **no computador onde a página está aberta**, inclusive remoto. O
navegador lê o controle (Gamepad API) e manda os eixos para a GCS, que publica `/joy`; o nó
`drone_joy_teleop` converte em velocidade do drone selecionado.

1. Em **Simulation**, *Joystick* = `browser (this GCS)` antes de iniciar (`USB on the server` é para
   um controle ligado no computador da simulação).
2. Conecte o controle e aperte qualquer botão (o navegador só o mostra depois disso).
3. Aba **Joystick**: confira o controle detectado e ligue **Send commands to the simulator (/joy)**.
4. A página precisa ser `http://localhost` ou `https://` (a Gamepad API não funciona em `http://<ip>`).

| Comando | Controle (modo 2) | Teclado |
|---|---|---|
| Frente / trás | analógico direito vertical | W / S |
| Lateral | analógico direito horizontal | A / D |
| Subir / descer | analógico esquerdo vertical | R / F |
| Guinada | analógico esquerdo horizontal | Q / E |
| Drone anterior / próximo | LB / RB | `[` `]` ou PgUp / PgDn |
| Velocidade − / + | LT / RT | Z / X |

O drone comandado começa no X4; LB/RB percorre os alvos e o próprio perseguidor (ao selecioná-lo, a
perseguição é pausada). Sem controle, use o teclado (ative na mesma aba) ou o joystick virtual na tela
(botão 🎮, útil no celular). Sem pacotes por 0,5 s, a GCS manda comando neutro.

## Cenários

Um cenário (`scenarios/*.yaml`) descreve uma perseguição reproduzível: onde cada drone começa, o
caminho do alvo e como a perseguição começa. Todos os campos estão comentados em
[`scenarios/reference.yaml`](scenarios/reference.yaml); a GCS tem um editor com mapa.

```yaml
name: meu_ensaio
duration: 60                     # [s] por corrida; 0 = até o caminho do alvo acabar
repetitions: 1
target_speed: 3                  # [m/s] ao longo do caminho (0 = as velocidades escritas nele)
target:
  start: [10, 0, 12]             # ENU [m]: x leste, y norte, z para cima
  path:
    - trajectory: {type: lissajous, center: [10, 0, 12], size: [10, 25, 6], frequency: [2, 1, 3]}
      loops: 1
    - hover: 3
pursuer:
  start: [0, 0, 12]
  detection: vision              # vision | omniscient
  acquisition: auto              # 1ª caixa pela verdade do simulador (manual: arrastar no vídeo)
  start_after: 0                 # [s] até habilitar a perseguição
parameters:                      # parâmetros ROS aplicados no início de cada corrida
  /pursuit_controller_node: {target_distance: 7.0, mpc.params.yaw_mode: 3.0}
  /gimbal: {auto_pitch: true}    # true = gimbal aponta para o alvo; false = câmera fixa
```

Caminhos: `goto`, `hover`, `waypoints` (retas ou spline), `timed` (tabela t, x, y, z, por exemplo de um
CSV), formas (`circle`, `polygon`, `figure8`, `lissajous`, `helix`, `random`, com inclinação opcional) e
comportamentos reativos (`flee`, `random`, `orbit`).

```bash
ros2 run aero_pursuit scenario_tool preview scenarios/figure8_basic.yaml   # valida sem simular
ros2_ws/run_scenario.sh tuning/s3_figure8     # simulação headless do zero; GUI=1 abre o Gazebo
ros2_ws/sim_manager.sh status | logs <processo> | stop
```

## Estudos em lote

Um estudo (`scenarios/studies/*.yaml`) roda cenários × variantes × repetições e grava um
`summary.csv` com uma linha por corrida (tempo em cada modo, tempo com posição 3D, RMS dos erros,
esforço, desempenho do rastreador). Os eixos (`axes:`) combinam todas as variantes entre si:

```bash
aero study scenarios/studies/yaw_camera_speed.yaml                       # no simulador desta GCS
aero study scenarios/studies/yaw_camera_speed.yaml --sims isaac,gazebo   # um simulador depois do outro
aero study status | stop ;  aero logs study
ros2 run aero_pursuit analyze_study.py datasets/studies/<estudo>_<data>
```

Antes de cada combinação, os parâmetros que alguma combinação do lote define e esta não define
voltam ao valor que tinham antes da primeira: nenhuma corrida herda o que um estudo anterior da
cascata deixou nos nós (ex.: `controller: pid` de `degraus_pid` num estudo que não escolhe a lei).

Pela GCS: **Simulation** → **Batch studies**. Os estudos da monografia são `yaw_camera_speed*.yaml`
(formulação × câmera × velocidade × distância, em seis trajetórias de `studies/yaw_camera_speed/`).

### Simulações em paralelo

`tools/lanes.py` divide um estudo entre N cópias completas da simulação Gazebo rodando ao mesmo
tempo ("lanes"). Cada lane é um contêiner da mesma imagem e da mesma instalação da GCS, com rede e
domínio ROS próprios: Gazebo, PX4, agente XRCE, nós e `run_study.py --shard K/N` (combinações K,
K+N, K+2N...). Nada muda nos nós. As sessões vão para `datasets/` como sempre e, no fim, os
`summary.csv` das lanes são juntados em `datasets/studies/<estudo>_<tag>_<data>/`.

```bash
tools/lanes.py scenarios/studies/seno_mais.yaml scenarios/studies/seno_pd_mais.yaml --lanes 4 --tag gazebo
aero study status                  # progresso somado; por lane: docker logs -f aero-lane-K
```

Nesta máquina (16 núcleos, 2× RTX A2000) 4 lanes mantêm o fator de tempo real em ~0.98.

Numa instalação nativa (`AERO_MODE=native`, sem Docker) a lane K é um grupo de processos do host
separado por ambiente: domínio ROS 100+K com descoberta só em localhost, partição gz `<host>-laneK`,
instância K+1 da PX4 (MAV_SYS_ID continua 1), agente XRCE na porta UDP 8900+K, sem os streamers de
vídeo da GCS e logs em `logs/lanes/K/`. A simulação da própria GCS (instância 0, porta 8888) pode
continuar rodando ao lado. No luccas-X99 (Xeon de 16 threads, RX 6600), 2 lanes mantêm o tempo de
solução do MPC folgado (p95 de cerca de 10 ms); com 4, o fator de tempo real cai para 0.4–0.7 e o p95 vai a
cerca de 20 ms. Os nós seguem o relógio da simulação, então os resultados batem (dentro de cerca de 1 dB nos
pontos saturados), mas o estudo não fica muito mais rápido.

Estudos com alvo virtual (`virtual_target: true`: seno*, degraus*) sobem a simulação sem os sensores
de câmera (`AERO_CAMERAS=0`): a câmera RGB 1920x1080 e a de profundidade do perseguidor e a câmera
frontal do X4 saem, mas massa, inércia, visual e colisão continuam iguais. Assim o X99 roda 4 lanes
com fator de tempo real 1.00 e o p95 do MPC em 1–4 ms, igual a uma simulação só. Com `AERO_CAMERAS=1`
as câmeras voltam. Atenção: o pico ressonante de x com A1 em 0.5 Hz fica cerca de 0.5 dB mais baixo sem as câmeras
(+10.5 contra +11.1 dB, 3 repetições cada; a fase e o tempo de solução não mudam). Provavelmente é o
avanço do tempo de simulação com a renderização, que muda o atraso visto pelos nós ROS, já que eles
não andam em lockstep com o Gazebo. Ao comparar com estudos gravados com câmeras, leve isso em conta.

O `virtual_target.py` grava o CSV de cada corrida em `<pasta do estudo>/virtual/`. Ele também aceita
vários eixos ao mesmo tempo (`seno_multi*.yaml`: xy, círculo xyc, xz, xyz) e o modo `via_estimator`
(`seno_kf*.yaml`), em que o alvo virtual entra no filtro de Kalman como medida a 30 Hz, com ou sem
ruído, em vez de ir direto para a lei. `tools/seno_bode.py <pastas de estudo>` escreve o `bode.csv`
(ganho e fase por eixo e, no modo KF, também do filtro sozinho).

Enquanto um `run_study.py` está vivo (`datasets/study_progress.json` com o pid dele), a GCS não
reaplica os parâmetros lembrados nos nós da simulação. Sem isso, um valor mudado à mão e lembrado
(por exemplo, `acceleration_feedforward=false`) entrava nas corridas de qualquer estudo que não o fixasse.

No Isaac (`--sim isaac`), só para estudos sem visão (alvo virtual: `seno*`, `degraus*`), cada lane
é um mundo Isaac no host **sem câmeras e sem drones-alvo** (`isaac/run_world.sh --camera none`,
PX4 de instância K+1: MAVLink 4561+K, agente XRCE em UDP 8889+K, domínio ROS 100+K) e um contêiner
da imagem da GCS na rede do host com o lado ROS (`isaac_world.launch.xml`) e
`run_study.py --external-sim --shard K/N`. Os mundos sobem um por vez antes dos estudos (a partida
do Kit é pesada). Sem renderização um mundo sozinho chega a RTF ~1.24: o limite é o laço de
física/PX4, não a GPU, e 4 lanes ficam em RTF 1.00. Sem câmera a malha tem menos carga: no
teste de 8 combinações o Bode bateu com o do mundo único em A2 (≤ 0.1 dB) e ficou ~1 dB abaixo no
pico em A1, com ~5° a menos de atraso em 1 Hz.

```bash
tools/lanes.py scenarios/studies/seno_mais.yaml --lanes 4 --sim isaac
```

**Dois lotes ao mesmo tempo.** Numa máquina com folga dá para rodar um lote Gazebo e um Isaac, ou
dois Gazebo, ao mesmo tempo: o segundo lote recebe `--first-lane` depois das lanes do primeiro e uma
`--tag` própria. Um lote de N lanes a partir de F ocupa as lanes F..F+N−1 do host, e tudo o que é do
host passa a ser dessa lane: domínio ROS, instância da PX4, portas, partição gz, nome do contêiner,
logs e arquivo de progresso. O lote divide seus estudos em N shards, como sempre. Ele se recusa a
começar numa lane em uso, ou com a tag de um lote que está rodando. O progresso de cada lote fica em
`datasets/study_progress_<tag>.json`, e o `study_progress.json` soma os lotes que estão rodando.

```bash
tools/lanes.py scenarios/studies/seno.yaml --sim gazebo --lanes 4                  # lanes 0-3, tag gazebo
tools/lanes.py scenarios/studies/seno.yaml --sim isaac --lanes 2 --first-lane 4    # lanes 4-5, tag isaac
```

## Parâmetros do controlador

Em [`config/aero_pursuit.yaml`](ros2_ws/src/aero_pursuit/config/aero_pursuit.yaml) (comentados), e
mudáveis em execução pela GCS ou por `ros2 param set /pursuit_controller_node <nome> <valor>`.
Mudar N ou dt compila um solver novo (só na primeira vez).

| Parâmetro | Monografia | Significado |
|---|---|---|
| `target_distance` | 7 ou 10 m | Distância mantida do alvo |
| `mpc.params.N`, `mpc.params.dt` | 50, 0,05 s | Passos e passo do horizonte (2,5 s) |
| `mpc.params.yaw_mode` | 0 ou 3 | Translacional ou perception-aware |
| `mpc.params.q_p*`, `q_v*` | 10, 1 | Pesos do erro de posição relativa e de velocidade relativa |
| `mpc.params.r_a*` | 0,5 | Peso da aceleração (esforço) |
| `mpc.params.q_f` | 5 | Fator do custo terminal |
| `mpc.params.q_psi`, `r_r`, `r_max` | 5, 0,5, 1,2 rad/s | Rumo (PAMPC): peso do erro, peso e limite da taxa |
| `mpc.params.a_max_xy`, `a_max_z` | 8, 4 m/s² | Limites de aceleração |
| `max_vel` | 12 m/s | Limite de velocidade enviado ao PX4 |

Os valores padrão do arquivo são conservadores (N=20, dt=0,1, `max_vel` 2 m/s, distância 5 m); os
estudos da monografia definem os seus no bloco `common:`.

## Dados gravados e replay

Cada engajamento vira uma sessão em `datasets/<data>_<cenário>/`: um rosbag MCAP (estados,
setpoints, TFs, detecções, métricas) e um `session_info.yaml` com tempo em cada modo, RMS dos erros e
desempenho do rastreador. Na aba **Simulation**, o replay reproduz uma sessão: *no simulador* (o
Gazebo refaz as poses gravadas e renderiza a câmera de novo) ou *só a gravação* (3D, gráficos e
estado, também com o Isaac). `tools/videos/` tem os scripts usados para gravar os vídeos do TCC.

`datasets/` é área de trabalho, não armazenamento. Depois de um estudo que valha guardar,
`tools/archive_datasets.sh` copia as sessões e estudos para o arquivo (`~/aero_data` no X99, uma
pasta por máquina de origem), sem sobrescrever nem apagar nada.

## Nós ROS 2

Todos rodam como componentes num único processo (`aero_pursuit_container`); as imagens não passam
pelo DDS.

| Nó | Função |
|---|---|
| `vision_tracker_node` | Rastreador (TrackerVit) + profundidade → `/target_3d_position`, `/target_bearing`, `/target_detection` |
| `target_estimator_node` | Filtro de Kalman (ou verdade no modo onisciente) → `/target_3d_state_filtered` |
| `pursuit_controller_node` | Supervisor + MPC → `/offboard/trajectory_setpoint`, `/pursuit/status`, `/pursuit/metrics`, `/pursuit/predicted_path` |
| `offboard_control` | Decolagem e modo Offboard do PX4; segura a posição sem setpoints |
| `gimbal` (`gimbal_node`) | Arfagem da câmera: fixa ou apontando para o alvo |
| `target_acquisition` | Primeira caixa do rastreador a partir da verdade do simulador; IoU e trocas de identidade |
| `scenario_runner` | Executa cenários: insere drones, posiciona, voa o caminho do alvo, repete |
| `session_recorder` | Grava as sessões (MCAP + `session_info.yaml`) |
| `drone_joy_teleop` | `/joy` → velocidade do drone selecionado |
| `spectator_camera`, `video_streamer`, `gcs_telemetry` | Câmera livre, vídeo e telemetria para a GCS |
| `world_replay` | Replay de sessões no Gazebo |

## Estrutura

| Caminho | Conteúdo |
|---|---|
| `ros2_ws/src/aero_pursuit/` | Pacote principal: `src/{perception,estimation,control,scenario,sim,nodes}`, `acados/pursuit_ocp.py` (formulação do MPC), `config/`, `launch/`, `test/` |
| `ros2_ws/src/aero_pursuit_gcs/` | GCS: servidor Python (aiohttp + rclpy) e interface em `web/` (JS puro, sem build) |
| `ros2_ws/*.sh` | Simulação Gazebo (`sim_manager.sh`, `run_scenario.sh`, `launch_gz_and_drones.sh`), instaladores |
| `isaac/` | Mundo do Isaac Sim (`aero_world.py`, Pegasus + PX4), `host.sh` e `setup_host.sh` |
| `scenarios/` | Cenários, estudos (`studies/`) e cenários dos vídeos (`videos_tcc/`) |
| `docker/` | Imagem e compose (Gazebo + GCS) e perseguidor embarcado (`pursuer.sh`, Raspberry Pi 5) |
| `aero`, `launcher/` | Comando `aero` e lançador que lista as GCSs da rede |
| `datasets/`, `logs/` | Sessões gravadas e logs de cada simulação (fora do git) |

Comandos `aero` (rode `aero` sem argumentos para a lista completa): `install`, `status`, `view`,
`access`, `gcs start|stop|restart|logs`, `sim gazebo|isaac`, `sim start|stop`, `study`, `build`,
`update` (git pull + reinício da GCS), `isaac setup|status|down`, `logs gcs|sim|px4|study`.

**Perseguidor embarcado**: o lado do perseguidor também roda numa Raspberry Pi 5, com o simulador no
PC (`docker/pursuer.sh build|run <usuario@pi>`; na GCS, *Pursuer execution* = `remote`).

## Problemas comuns

| Sintoma | O que fazer |
|---|---|
| Perseguidor não engaja | Aba Pursuit: estado do supervisor e do rastreador. Selecione o alvo no vídeo ou use o modo onisciente |
| Cenário parado em STAGING | Algum drone não chegou à posição inicial ou o PX4 não decolou; `aero logs px4` |
| Joystick não aparece | Aperte um botão; use `localhost` ou `https://` (não `http://<ip>`) |
| Joystick aparece mas o drone não se move | Ligue *Send commands to the simulator (/joy)*; confira o drone selecionado (aba Drones) e *Joystick* = `browser` |
| RTF baixo | `aero status`; feche abas de vídeo que não estiver olhando; no Isaac, a GPU costuma ser o limite |
| GCS não vê a simulação | Mesmo `ROS_DOMAIN_ID` dos dois lados (`~/.config/aero/aero.env`) |
| PX4 sem sensores ("Found 0 compass") | Sobrou uma simulação anterior: `aero sim stop` (ou `ros2_ws/stop_simulation.sh`) e inicie de novo |
