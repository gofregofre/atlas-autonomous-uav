"""Jutge de la navegació (Fites 4 i 5): distància REAL als obstacles i arribada a l'objectiu.

Fa servir /ground_truth/pose (la realitat de Gazebo) NOMÉS per puntuar. No publica res que
llegeixi el cervell (planner_node, path_follower, mapper, ekf_node).

Entrades:
  /ground_truth/pose   (PoseStamped, ENU 'map')
  /plan                (nav_msgs/Path; l'últim punt és l'objectiu vigent)
  config/beacons.yaml    columnes de les Fites 2–4 (use_beacons, per defecte sí)
  config/obstacles.yaml  zona de combat de la Fita 5 (use_obstacles, per defecte no)

Mètriques (log cada `log_period` s i resum en aturar-se amb Ctrl+C):
  - distància mínima de la posició real del dron a la SUPERFÍCIE de cada objecte
    (obstacles.surface_distances): columna d = |p - c| - radi, en planta; obstacle de la zona de
    combat: distància 3D a la caixa més propera. marge = d - drone_radius (x500: 0.386 m fins a
    la punta d'hèlix, model SDF; és una esfera: conservador en vertical).
  - distància a l'objectiu (actual i mínima), velocitat horitzontal real (màx), altitud (mín/màx).
  - csv (paràmetre, opcional): t, x, y, z, v, d_superficie_min, d_objectiu a cada mostra.

Ús:
  ros2 run drone_slam_nav nav_monitor
  ros2 run drone_slam_nav nav_monitor --ros-args -p csv:=/tmp/vol.csv
  ros2 run drone_slam_nav nav_monitor --ros-args -p use_beacons:=false -p use_obstacles:=true
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker, MarkerArray

from . import obstacles as obs
from .beacons import default_config_path, load_beacons

TOPIC_GROUND_TRUTH = '/ground_truth/pose'
TOPIC_PLAN = '/plan'
TOPIC_MARKERS = '/obstacles/markers'   # zona de combat per a RViz2 (latched)


class NavMonitor(Node):

    def __init__(self):
        super().__init__('nav_monitor')
        self.declare_parameter('use_beacons', True)       # columnes (Fites 2–4)
        self.declare_parameter('beacons_file', '')
        self.declare_parameter('use_obstacles', False)    # zona de combat (Fita 5)
        self.declare_parameter('obstacles_file', '')
        self.declare_parameter('drone_radius', 0.386)    # m: x500, centre -> punta d'hèlix (SDF)
        self.declare_parameter('min_altitude', 1.0)      # m: per sota no es compta com a "en vol"
        self.declare_parameter('log_period', 2.0)        # s
        self.declare_parameter('csv', '')

        self.radi_col = 0.0
        self.columnes = []
        if self.get_parameter('use_beacons').value:
            cfg = load_beacons(self.get_parameter('beacons_file').value or default_config_path())
            self.radi_col = float(cfg['column']['radius'])
            self.columnes = [(b['name'], b['x'], b['y']) for b in cfg['beacons']]
        self.obstacles = {}
        if self.get_parameter('use_obstacles').value:
            cfg = obs.load_obstacles(self.get_parameter('obstacles_file').value
                                     or obs.default_config_path())
            self.obstacles = obs.all_world_boxes(cfg)
            # per dibuixar: sense la part enterrada
            self.caixes_vis = [(o['name'], b) for o in cfg['obstacles']
                               for b in obs.world_boxes(o, 0.0)]
        self.radi_dron = self.get_parameter('drone_radius').value
        self.min_alt = self.get_parameter('min_altitude').value
        csv = self.get_parameter('csv').value
        self.csv = open(csv, 'w', encoding='utf-8') if csv else None
        if self.csv:
            self.csv.write('t,x,y,z,v,d_superficie_min,d_objectiu\n')

        noms = [c[0] for c in self.columnes] + list(self.obstacles)
        self.d_min = {nom: math.inf for nom in noms}
        self.on_min = {}
        self.goal = None
        self.d_goal = math.inf
        self.d_goal_min = math.inf
        self.v = 0.0
        self.v_max = 0.0
        self.z_rang = [math.inf, -math.inf]
        self.anterior = None     # (t, x, y)
        self.t0 = None
        self.n = 0
        self.ultima = None       # (nom, d) de l'objecte més proper a l'última mostra

        qos_latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(PoseStamped, TOPIC_GROUND_TRUTH, self._on_real, 10)
        if self.obstacles:
            self.pub_markers = self.create_publisher(MarkerArray, TOPIC_MARKERS, qos_latched)
            self.pub_markers.publish(self._markers())
        self.create_subscription(Path, TOPIC_PLAN, self._on_plan, qos_latched)
        self.create_timer(self.get_parameter('log_period').value, self._log)
        if not noms:
            self.get_logger().warn('Cap objecte a vigilar (use_beacons i use_obstacles a false)')
        self.get_logger().info(f'Columnes: {[c[0] for c in self.columnes]} (radi {self.radi_col} m); '
                               f'obstacles: {len(self.obstacles)} '
                               f'({sum(len(c) for c in self.obstacles.values())} caixes); '
                               f'dron de radi {self.radi_dron} m. Esperant {TOPIC_GROUND_TRUTH}...')

    def _markers(self):
        """Zona de combat com a caixes de RViz2 (frame `map`, publicat un cop, latched)."""
        arr = MarkerArray()
        for i, (nom, b) in enumerate(self.caixes_vis):
            m = Marker(type=Marker.CUBE, action=Marker.ADD, ns=nom, id=i)
            m.header.frame_id = 'map'
            m.pose.position.x, m.pose.position.y, m.pose.position.z = b.x, b.y, b.z0 + b.sz / 2
            m.pose.orientation.z, m.pose.orientation.w = math.sin(b.yaw / 2), math.cos(b.yaw / 2)
            m.scale.x, m.scale.y, m.scale.z = b.sx, b.sy, b.sz
            m.color.r, m.color.g, m.color.b = (float(c) for c in b.color[:3])
            m.color.a = 0.6
            arr.markers.append(m)
        return arr

    def _on_plan(self, msg):
        if msg.poses:
            p = msg.poses[-1].pose.position
            nou = (p.x, p.y)
            if self.goal is None or math.hypot(nou[0] - self.goal[0], nou[1] - self.goal[1]) > 0.05:
                self.get_logger().info(f'Objectiu (final de /plan): ({nou[0]:.2f}, {nou[1]:.2f})')
                self.d_goal_min = math.inf
            self.goal = nou

    def _on_real(self, msg):
        t = self.get_clock().now().nanoseconds * 1e-9
        x, y, z = msg.pose.position.x, msg.pose.position.y, msg.pose.position.z
        if self.t0 is None:
            self.t0 = t
        if self.anterior is not None and t - self.anterior[0] >= 0.1:
            ta, xa, ya = self.anterior
            self.v = math.hypot(x - xa, y - ya) / (t - ta)
            self.anterior = (t, x, y)
        elif self.anterior is None:
            self.anterior = (t, x, y)
        self.n += 1

        en_vol = z >= self.min_alt
        dist = obs.surface_distances(x, y, z, self.columnes, self.radi_col, self.obstacles)
        d_sup = min(dist.values(), default=math.inf)
        if en_vol:
            for nom, d in dist.items():
                if d < self.d_min[nom]:
                    self.d_min[nom] = d
                    self.on_min[nom] = (x, y, z)
        if en_vol:
            self.v_max = max(self.v_max, self.v)
            self.z_rang = [min(self.z_rang[0], z), max(self.z_rang[1], z)]
        if self.goal is not None:
            self.d_goal = math.hypot(x - self.goal[0], y - self.goal[1])
            self.d_goal_min = min(self.d_goal_min, self.d_goal)
        self.ultima = (min(dist, key=dist.get), d_sup) if dist else None
        if self.csv:
            self.csv.write(f'{t - self.t0:.3f},{x:.3f},{y:.3f},{z:.3f},{self.v:.3f},'
                           f'{d_sup:.3f},{self.d_goal:.3f}\n')

    def _text_resum(self):
        if not self.d_min:
            return 'cap objecte a vigilar'
        nom = min(self.d_min, key=self.d_min.get)
        d = self.d_min[nom]
        if math.isinf(d):
            return 'encara no ha volat (altitud < min_altitude)'
        x, y, z = self.on_min[nom]
        return (f'MÍNIM a superfície: {d:.2f} m ({nom}, dron a ({x:.2f}, {y:.2f}, {z:.2f})), '
                f'marge sobre el radi del dron {d - self.radi_dron:+.2f} m '
                f'[{"OK" if d > self.radi_dron else "XOC"}] | objectiu: mínim {self.d_goal_min:.2f} m | '
                f'v màx {self.v_max:.2f} m/s | z [{self.z_rang[0]:.2f}, {self.z_rang[1]:.2f}] m')

    def _log(self):
        if self.anterior is None:
            self.get_logger().warn(f'Esperant {TOPIC_GROUND_TRUTH}')
            return
        _, x, y = self.anterior
        ara = ''
        if self.ultima is not None:
            nom, d = self.ultima
            ara = f' | més proper ara: {nom} a {d:.2f} m'
        self.get_logger().info(f'real ({x:.2f}, {y:.2f}) v {self.v:.2f} m/s{ara} | a l\'objectiu '
                               f'{self.d_goal:.2f} m || {self._text_resum()}')

    def resum_final(self):
        self.get_logger().info('RESUM: ' + self._text_resum())
        for nom, d in self.d_min.items():
            self.get_logger().info(f'  {nom}: distància mínima a la superfície {d:.2f} m')
        if self.csv:
            self.csv.close()
            self.csv = None


def main(args=None):
    rclpy.init(args=args)
    node = NavMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.resum_final()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
