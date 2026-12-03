#!/usr/bin/env python3
"""Gravador dos vídeos do TCC (só grava; não publica nada além da pose da câmera livre).

Para cada ensaio (run_id do /scenario/status em RUNNING) grava, em <out>/<run_id>/:
  externa.avi        /spectator/image, resolução nativa, MJPEG q95 (um quadro por mensagem)
  camera_bordo.avi   /camera (imagem crua da câmera de bordo; o overlay da GCS é desenhado na
                     composição a partir do MCAP: overlay_gcs.py), idem
  *_stamps.csv       índice do quadro, stamp do header (tempo de simulação), tempo de parede
  run.yaml           início/fim RUNNING, início do engajamento (sim), RTF (amostras, média, mínimo)
Os .avi têm fps nominal; a composição reamostra pelos stamps (sincronismo exato).

  python3 video_recorder.py --out DIR [--pose x y z yaw pitch] [--bordo-topic /camera]
"""
import argparse
import csv
import queue
import threading
import time
from pathlib import Path

import cv2
import rclpy
import yaml
from cv_bridge import CvBridge
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import CameraInfo, Image

from aero_pursuit.msg import PursuitStatus, ScenarioStatus, SpectatorCommand, TargetDetection
from rcl_interfaces.srv import GetParameters

# Parâmetros lidos de volta dos nós no início de cada ensaio (regra 2 da tarefa).
READ_PARAMS = {
    '/pursuit_controller_node': ['max_vel', 'target_distance', 'mpc.params.ref_horizontal', 'mpc.params.N',
                                 'mpc.params.dt', 'mpc.params.q_px', 'mpc.params.q_py', 'mpc.params.q_pz',
                                 'mpc.params.q_vx', 'mpc.params.q_vy', 'mpc.params.q_vz', 'mpc.params.r_ax',
                                 'mpc.params.r_ay', 'mpc.params.r_az', 'mpc.params.q_f', 'mpc.params.a_max_xy',
                                 'mpc.params.a_max_z', 'mpc.params.q_psi', 'mpc.params.r_r', 'mpc.params.r_max',
                                 'mpc.params.yaw_mode'],
    '/gimbal': ['pitch_deg', 'max_rate_deg', 'auto_pitch'],
}

RUNNING = 3


class Writer:
    """MJPEG (.avi, MJPG) num thread próprio; abre no primeiro quadro (tamanho nativo)."""

    def __init__(self, path: Path, fps: float, quality: int):
        self.path, self.fps, self.quality = path, fps, quality
        self.q = queue.Queue(maxsize=240)
        self.vw = None
        self.n = 0
        self.dropped = 0
        self.size = None
        self.csv_f = open(path.with_name(path.stem + '_stamps.csv'), 'w', newline='')
        self.csv = csv.writer(self.csv_f)
        self.csv.writerow(['frame', 'stamp', 'wall'])
        self.th = threading.Thread(target=self.loop, daemon=True)
        self.th.start()

    def put(self, img, stamp, wall):
        try:
            self.q.put_nowait((img, stamp, wall))
        except queue.Full:
            self.dropped += 1

    def loop(self):
        while True:
            item = self.q.get()
            if item is None:
                break
            img, stamp, wall = item
            if self.vw is None:
                h, w = img.shape[:2]
                self.size = (w, h)
                self.vw = cv2.VideoWriter(str(self.path), cv2.CAP_OPENCV_MJPEG,
                                          cv2.VideoWriter_fourcc(*'MJPG'), self.fps, (w, h),
                                          [cv2.VIDEOWRITER_PROP_QUALITY, self.quality])
                if not self.vw.isOpened():
                    raise RuntimeError(f'VideoWriter não abriu {self.path}')
            self.vw.write(img)
            self.csv.writerow([self.n, f'{stamp:.6f}', f'{wall:.6f}'])
            self.n += 1

    def close(self):
        self.q.put(None)
        self.th.join()
        if self.vw is not None:
            self.vw.release()
        self.csv_f.close()
        return {'frames': self.n, 'dropped_queue': self.dropped,
                'size': list(self.size) if self.size else None}


class Recorder(Node):
    def __init__(self, a):
        super().__init__('tcc_video_recorder')
        self.a = a
        self.out = Path(a.out)
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.run = None          # dict do ensaio atual
        self.last_clock = None   # (wall, sim) da última amostra de RTF
        self.sim_now = None
        self.create_subscription(ScenarioStatus, '/scenario/status', self.on_status, 10)
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        # Imagens: reliable (a ponte ros_gz publica reliable; best effort perdia ~1/6 dos quadros de 6 MB).
        # Assinadas só no primeiro RUNNING (o PX4 já decolou): com as imagens reliable desde a subida
        # da simulação, o serviço de comando do PX4 (XRCE) não ficou pronto e o perseguidor não decolou.
        self.img_qos = qos_profile_sensor_data if a.best_effort else QoSProfile(
            depth=5, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.img_subs = None
        # --replay (replay "no simulador" da GCS): o tempo de simulação é o do simulador do replay;
        # cada quadro leva o stamp ORIGINAL das poses que o world_replay acabou de aplicar
        # (/replay/tf do bag), para sincronizar com as outras visões da corrida original.
        self.replay_stamp = None
        if a.replay:
            self.create_subscription(TFMessage, '/replay/tf', self.on_replay_tf, 50)
            self.subscribe_images()
        self.spec_pub = self.create_publisher(SpectatorCommand, '/spectator/command', 10)
        # Assinante externo de /camera/camera_info desde o início (só conta mensagens): a ponte ros_gz
        # dela é lazy; sem um assinante fora do contêiner de componentes, em parte das simulações a
        # aquisição automática ficou sem intrínsecos e nunca mandou o ROI (ver RESUMO.md).
        self.caminfo_n = 0
        # Contagem de /target_detection no ensaio atual, em <out>/deteccoes (lida pelo run_each.py).
        self.det_n = 0
        self.controllers = set()   # controladores vistos no /pursuit/status durante o ensaio
        if not a.replay:
            self.create_subscription(TargetDetection, '/target_detection', self.on_det, qos_profile_sensor_data)
            self.create_subscription(PursuitStatus, '/pursuit/status', self.on_pstatus, 10)
        if not a.replay:
            self.create_subscription(CameraInfo, '/camera/camera_info', self.on_caminfo, qos_profile_sensor_data)
        self.param_clients = {n: self.create_client(GetParameters, f'{n}/get_parameters') for n in READ_PARAMS}
        if a.pose:
            self.create_timer(2.0, self.send_pose)
        self.create_timer(1.0, self.rtf_tick)
        self.get_logger().info(f'gravando em {self.out}')

    def send_pose(self):
        x, y, z, yaw, pitch = self.a.pose
        m = SpectatorCommand()
        m.mode = 'free'
        m.position.x, m.position.y, m.position.z = x, y, z
        m.yaw, m.pitch = yaw, pitch
        self.spec_pub.publish(m)

    def on_replay_tf(self, m):
        for tr in m.transforms:
            t = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
            if self.replay_stamp is None or t > self.replay_stamp:
                self.replay_stamp = t

    def on_pstatus(self, m):
        if self.run is not None and m.mode_name not in ('DISABLED',):
            self.controllers.add(m.controller)

    def on_det(self, m):
        self.det_n += 1

    def on_caminfo(self, m):
        self.caminfo_n += 1

    def on_clock(self, m):
        self.sim_now = m.clock.sec + m.clock.nanosec * 1e-9

    def rtf_tick(self):
        if self.sim_now is None:
            return
        wall = time.monotonic()
        if self.last_clock is not None:
            dw, ds = wall - self.last_clock[0], self.sim_now - self.last_clock[1]
            with self.lock:
                if self.run is not None and dw > 0 and ds >= 0:
                    self.run['rtf'].append(round(ds / dw, 4))
        self.last_clock = (wall, self.sim_now)
        try:
            (self.out / 'deteccoes').write_text(f'{self.run["run_id"] if self.run else "-"} {self.det_n}\n')
        except Exception:
            pass

    def on_status(self, s: ScenarioStatus):
        stamp = s.header.stamp.sec + s.header.stamp.nanosec * 1e-9
        if self.img_subs is None and s.state in (2, RUNNING) and 'take off' not in s.message:
            self.subscribe_images()   # STAGING com o PX4 já no ar (ver __init__)
        with self.lock:
            cur = self.run
            if s.state == RUNNING and (cur is None or cur['run_id'] != s.run_id):
                if cur is not None:
                    self.close_run(stamp)
                self.open_run(s, stamp)
            elif s.state != RUNNING and cur is not None:
                self.close_run(stamp)
            if self.run is not None and s.engaged and self.run['engaged_start'] is None:
                self.run['engaged_start'] = stamp

    def subscribe_images(self):
        if self.img_subs is None:
            a = self.a
            self.img_subs = [] if a.no_externa else [
                self.create_subscription(Image, a.externa_topic, lambda m: self.on_image(m, 'externa'), self.img_qos)]
            if not a.replay and not a.no_bordo:
                self.img_subs.append(
                    self.create_subscription(Image, a.bordo_topic, lambda m: self.on_image(m, 'camera_bordo'), self.img_qos))
            self.get_logger().info('imagens assinadas')

    def open_run(self, s, stamp):
        self.subscribe_images()
        d = self.out / s.run_id
        d.mkdir(parents=True, exist_ok=True)
        self.det_n = 0
        self.controllers = set()
        self.run = {'run_id': s.run_id, 'dir': d, 'scenario': s.scenario, 'variant': s.variant,
                    'detection': s.detection, 'running_start': stamp, 'engaged_start': None,
                    'rtf': [], 'wall_start': time.time(),
                    'writers': {} if self.a.no_externa else
                    {'externa': Writer(d / self.a.externa_name, self.a.externa_fps, self.a.quality)}}
        if not self.a.replay and not self.a.no_bordo:
            self.run['writers']['camera_bordo'] = Writer(d / 'camera_bordo.avi', self.a.bordo_fps, self.a.quality)
        self.get_logger().info(f'início {s.run_id}')
        run = self.run
        if not self.a.replay:
            threading.Thread(target=self.read_params, args=(run,), daemon=True).start()
        if self.a.pose:
            self.send_pose()

    def read_params(self, run, delay=3.0):
        """Lê os parâmetros 3 s após o início (já aplicados pelo scenario_runner no staging)."""
        time.sleep(delay)
        out = {}
        for node, names in READ_PARAMS.items():
            cli = self.param_clients[node]
            if not cli.wait_for_service(timeout_sec=2.0):
                out[node] = 'indisponível'
                continue
            fut = cli.call_async(GetParameters.Request(names=names))
            t0 = time.time()
            while not fut.done() and time.time() - t0 < 5.0:
                time.sleep(0.05)
            if not fut.done():
                out[node] = 'sem resposta'
                continue
            vals = {}
            for n, v in zip(names, fut.result().values):
                vals[n] = {1: v.bool_value, 2: v.integer_value, 3: v.double_value, 4: v.string_value}.get(v.type)
            out[node] = vals
        run['params'] = out

    def close_run(self, stamp):
        r, self.run = self.run, None
        info = {k: r[k] for k in ('run_id', 'scenario', 'variant', 'detection', 'running_start', 'engaged_start')}
        info['running_end'] = stamp
        info['wall_start'] = r['wall_start']
        info['wall_end'] = time.time()
        rtf = r['rtf']
        info['camera_info_recebidas'] = self.caminfo_n
        info['deteccoes_recebidas'] = self.det_n
        info['controladores'] = sorted(self.controllers)
        info['rtf'] = {'mean': round(sum(rtf) / len(rtf), 4) if rtf else None,
                       'min': min(rtf) if rtf else None, 'samples_1s': rtf}
        info['params_read'] = r.get('params', 'replay: sem perseguidor' if self.a.replay else 'não lidos (ensaio curto demais?)')
        info['views'] = {k: w.close() for k, w in r['writers'].items()}
        if 'externa' in info['views']:
            info['views']['externa']['topic'] = self.a.externa_topic
        if 'camera_bordo' in info['views']:
            info['views']['camera_bordo']['topic'] = self.a.bordo_topic
        if self.a.pose:
            info['spectator_pose'] = dict(zip(('x', 'y', 'z', 'yaw', 'pitch'), self.a.pose))
        (r['dir'] / 'run.yaml').write_text(yaml.safe_dump(info, sort_keys=False, allow_unicode=True))
        self.get_logger().info(f"fim {info['run_id']}: RTF médio {info['rtf']['mean']} mín {info['rtf']['min']}, "
                               f"quadros {[v['frames'] for v in info['views'].values()]}")

    def on_image(self, m: Image, view: str):
        with self.lock:
            r = self.run
            if r is None:
                return
            w = r['writers'][view]
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.a.replay:
            if self.replay_stamp is None:
                return
            stamp = self.replay_stamp
        img = self.bridge.imgmsg_to_cv2(m, 'bgr8')
        w.put(img, stamp, time.time())

    def shutdown(self):
        with self.lock:
            if self.run is not None:
                self.close_run(self.sim_now or 0.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--pose', type=float, nargs=5, metavar=('X', 'Y', 'Z', 'YAW', 'PITCH'))
    ap.add_argument('--externa-topic', default='/spectator/image')
    ap.add_argument('--bordo-topic', default='/camera')
    ap.add_argument('--externa-fps', type=float, default=30.0)
    ap.add_argument('--bordo-fps', type=float, default=30.0)
    ap.add_argument('--quality', type=int, default=95)
    ap.add_argument('--replay', action='store_true', help='replay no simulador: só a externa, stamp de /replay/tf')
    ap.add_argument('--externa-name', default='externa.avi')
    ap.add_argument('--no-bordo', action='store_true', help='só a externa (passada separada)')
    ap.add_argument('--no-externa', action='store_true', help='só o bordo (a externa sai do replay no simulador)')
    ap.add_argument('--best-effort', action='store_true', help='QoS best effort nas imagens')
    a = ap.parse_args()
    rclpy.init()
    node = Recorder(a)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
