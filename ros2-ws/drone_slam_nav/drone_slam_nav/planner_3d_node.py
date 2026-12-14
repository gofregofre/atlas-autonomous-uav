"""Node planner_3d_node (Fita 5c, Fase 34): camí 3D sobre /map3d/grid_bytes des de la pose de PX4.

IMPORTANT ("cervell"): només fa servir el mapa 3D i la pose ESTIMADA (/px4/pose). Mai /ground_truth.

Entrades:
  /map3d/grid_bytes  (std_msgs/UInt8MultiArray del mapper_3d, 1 Hz, RELIABLE + TRANSIENT_LOCAL)
  /px4/pose          (geometry_msgs/PoseWithCovarianceStamped, ENU 'map', 20 Hz)
  /goal_pose         (geometry_msgs/PoseStamped, 'map'; el "2D Goal Pose" de RViz2 dona z = 0,
                      i aleshores s'usa el paràmetre goal_z) o bé els paràmetres goal_x/y/z.

Cada 1/rate s (1 Hz) i en arribar un objectiu nou:
  1. Si el mapa ha CANVIAT (bytes diferents): VoxelMap3D.from_grid_bytes + inflate_cylinder
     (R_xy 0,90 m, R_z 1,0 m: era 0,70, DIARI §50) + capes permeses z ∈ [1,0, 5,5] m.
  2. Si hi ha camí i el tros que queda (des del punt més proper al dron) és lliure al mapa NOU, es
     manté (estabilitat, com planner_node 2D). Si no, o si l'objectiu és nou: planner_3d.plan_path_3d
     (A* 3D en 2 passades + string-pulling 3D + B-spline verificada; DIARI §44).

Publica:
  /plan          (nav_msgs/Path 'map', latched): punts cada ~0,4 m amb z 3D real; orientació = yaw
                 del tram horitzontal que en surt. Path BUIT = no hi ha camí (el seguidor s'atura).
  /plan_markers  (visualization_msgs/Marker LINE_STRIP 3D, latched): verd si l'ha donat la 1a passada,
                 taronja si la 2a (camí més directe a través del desconegut).

CPU (lliçó del DIARI §42): subscripcions raw=True (els callbacks només guarden bytes; el mapa de
663 KB i la pose de 20 Hz es deserialitzen 1 cop per segon com a molt) i EventsExecutor.

Ús:
  ros2 run drone_slam_nav planner_3d_node
  ros2 run drone_slam_nav planner_3d_node --ros-args -p goal_x:=-10.0 -p goal_y:=-1.5 -p goal_z:=2.0
"""
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message

from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import ColorRGBA, Header, UInt8MultiArray
from visualization_msgs.msg import Marker

from .planner_3d import (PASSADES, path_yaws_3d, pending_path_clear_3d, plan_path_3d,
                         planning_mask, z_limits_k)
from .spin_util import spin_events
from .voxel_map_3d import VoxelMap3D, decode_grid_meta

TOPIC_GRID = '/map3d/grid_bytes'
TOPIC_POSE = '/px4/pose'
TOPIC_GOAL = '/goal_pose'
TOPIC_PLAN = '/plan'
TOPIC_MARKERS = '/plan_markers'


class Planner3DNode(Node):

    def __init__(self):
        super().__init__('planner_3d_node')
        lliure = ParameterDescriptor(dynamic_typing=True)    # 9, 9.0 o 'nan' des d'un launch
        self.declare_parameter('rate', 1.0)                  # Hz màx. de replanificació
        self.declare_parameter('r_xy', 0.90)                 # m, inflat horitzontal (pla §2.1)
        # m, inflat vertical: 1,0 -> 4 vòxels; cobreix l'error d'alçada de PX4 que admet el
        # criteri 7 (0,35 m): (4 + 0,5) * 0,25 - 0,35 = 0,775 m >= 0,70 m reals (DIARI §50)
        self.declare_parameter('r_z', 1.0)
        self.declare_parameter('z_min', 1.0)                 # m, capes permeses
        self.declare_parameter('z_max', 5.5)
        self.declare_parameter('weight', 1.3)                # w del Weighted A*
        self.declare_parameter('w_z', 1.4)                   # penalització vertical
        self.declare_parameter('k_unknown', 3.0)             # K_unk
        self.declare_parameter('max_expansions', 2500)       # per passada
        self.declare_parameter('time_budget_ms', 60.0)       # total de les 2 passades
        self.declare_parameter('ds', 0.4)                    # m entre punts de /plan
        self.declare_parameter('goal_x', math.nan, lliure)
        self.declare_parameter('goal_y', math.nan, lliure)
        self.declare_parameter('goal_z', 2.0, lliure)
        self.declare_parameter('pose_topic', TOPIC_POSE)
        self.declare_parameter('log_period', 10.0)           # s, resum de temps (p50/p95/màx)
        p = {n: self.get_parameter(n).value for n in [
            'rate', 'r_xy', 'r_z', 'z_min', 'z_max', 'weight', 'w_z', 'k_unknown',
            'max_expansions', 'time_budget_ms', 'ds', 'goal_x', 'goal_y', 'goal_z', 'log_period']}
        for n in ('goal_x', 'goal_y', 'goal_z'):
            p[n] = float(p[n])
        p['max_expansions'] = int(p['max_expansions'])
        self.p = p
        pose_topic = str(self.get_parameter('pose_topic').value)

        # raw=True: bytes serialitzats + instant d'arribada (es deserialitza al temporitzador)
        self.raw_map = None
        self.raw_pose = None
        self.map_bytes_usats = None     # bytes del mapa que s'ha inflat per últim cop
        self.mapa = None                # dict: grid, inflat, bloq, origin, res
        self.goal = None
        self.goal_nou = False
        self.cami = None                # ndarray (M, 3) vigent
        self.passada = 0
        self.n_plans = 0
        self.n_inflats = 0
        self.ms_plans = []              # temps total de plan_path_3d (ms) des de l'últim resum
        self.ms_inflats = []

        if not math.isnan(p['goal_x']) and not math.isnan(p['goal_y']):
            self.goal = (p['goal_x'], p['goal_y'], p['goal_z'])
            self.goal_nou = True

        qos_latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(UInt8MultiArray, TOPIC_GRID, self._on_map, qos_latched, raw=True)
        self.create_subscription(PoseWithCovarianceStamped, pose_topic, self._on_pose, 10, raw=True)
        self.create_subscription(PoseStamped, TOPIC_GOAL, self._on_goal, 10)
        self.pub_plan = self.create_publisher(Path, TOPIC_PLAN, qos_latched)
        self.pub_markers = self.create_publisher(Marker, TOPIC_MARKERS, qos_latched)
        self.create_timer(1.0 / p['rate'], self._on_timer)
        if p['log_period'] > 0:
            self.create_timer(p['log_period'], self._log)

        self.get_logger().info(
            f"Inflat R_xy {p['r_xy']} m / R_z {p['r_z']} m, z ∈ [{p['z_min']}, {p['z_max']}] m, "
            f"A* w {p['weight']} w_z {p['w_z']} K_unk {p['k_unknown']}, "
            f"{p['max_expansions']} expansions/passada, {p['time_budget_ms']} ms. Objectiu: "
            + (f'({self.goal[0]:.2f}, {self.goal[1]:.2f}, {self.goal[2]:.2f})' if self.goal else
               f'esperant {TOPIC_GOAL}'))

    # ------------------------------------------------------------ entrades

    def _on_map(self, raw):
        self.raw_map = raw

    def _on_pose(self, raw):
        self.raw_pose = raw

    def _on_goal(self, msg):
        if msg.header.frame_id not in ('', 'map'):
            self.get_logger().warn(f"Objectiu en frame '{msg.header.frame_id}' ignorat (cal 'map')")
            return
        z = msg.pose.position.z
        if abs(z) < 1e-3:                    # "2D Goal Pose" de RViz2: no porta alçada
            z = self.p['goal_z']
        self.goal = (msg.pose.position.x, msg.pose.position.y, z)
        self.goal_nou = True
        self.get_logger().info(f'Objectiu nou: ({self.goal[0]:.2f}, {self.goal[1]:.2f}, '
                               f'{self.goal[2]:.2f})')
        self._on_timer()                     # resposta immediata

    # ------------------------------------------------------------ mapa

    def _actualitza_mapa(self):
        """Reinfla només si els bytes del mapa han canviat. Retorna False si encara no hi ha mapa."""
        raw = self.raw_map
        if raw is None:
            return self.mapa is not None
        if raw == self.map_bytes_usats:
            return True
        t0 = time.perf_counter()
        msg = deserialize_message(raw, UInt8MultiArray)
        shape, origin, res = decode_grid_meta([(d.label, d.size, d.stride) for d in msg.layout.dim])
        grid = np.frombuffer(msg.data, dtype=np.uint8).reshape(shape)
        inflat = VoxelMap3D.from_grid_bytes(grid, shape, origin, res).inflate_cylinder(
            self.p['r_xy'], self.p['r_z'])
        zk = z_limits_k(origin[2], res, self.p['z_min'], self.p['z_max'])
        self.mapa = {'grid': grid, 'inflat': inflat, 'bloq': planning_mask(inflat, *zk),
                     'origin': np.asarray(origin, dtype=float), 'res': float(res)}
        self.map_bytes_usats = raw
        self.n_inflats += 1
        self.ms_inflats.append((time.perf_counter() - t0) * 1000.0)
        return True

    # ------------------------------------------------------------ planificació

    def _on_timer(self):
        if self.raw_pose is None or self.goal is None or not self._actualitza_mapa():
            return
        pos = deserialize_message(self.raw_pose, PoseWithCovarianceStamped).pose.pose.position
        dron = np.array([pos.x, pos.y, pos.z])

        motiu = None
        if self.goal_nou:
            motiu = 'objectiu nou'
        elif self.cami is None:
            motiu = 'sense camí'
        else:
            i = int(np.argmin(np.linalg.norm(self.cami - dron, axis=1)))
            pendent = self.cami[i:]
            m = self.mapa
            if not pending_path_clear_3d(m['bloq'], pendent, dron, m['origin'], m['res']):
                motiu = 'camí bloquejat pel mapa nou'
            else:
                self.cami = pendent
        self.goal_nou = False

        if motiu is not None:
            self.cami = self._planifica(dron, motiu)
        self._publica()

    def _planifica(self, dron, motiu):
        m, p = self.mapa, self.p
        punts, info = plan_path_3d(
            m['grid'], m['origin'], m['res'], dron, self.goal, r_xy=p['r_xy'], r_z=p['r_z'],
            z_min=p['z_min'], z_max=p['z_max'], inflated=m['inflat'], weight=p['weight'],
            w_z=p['w_z'], k_unknown=p['k_unknown'], max_expansions=p['max_expansions'],
            time_budget_ms=p['time_budget_ms'], ds=p['ds'])
        self.ms_plans.append(info['ms'])
        st = info['astar']
        exp = f"exp {st.get('expansions_1', 0)}+{st.get('expansions_2', 0)}"
        if punts is None:
            self.passada = 0
            self.get_logger().warn(f"Sense camí ({motiu}): {info['motiu']}; {exp}, "
                                   f"{info['ms']:.1f} ms")
            return None
        if info['objectiu_mogut'] is not None:
            x, y, z = info['objectiu_mogut']
            self.get_logger().warn(f"Objectiu dins de la zona inflada o fora de z: el moc a "
                                   f"({x:.2f}, {y:.2f}, {z:.2f})")
        if info['sortida']:
            self.get_logger().warn('El dron és en un vòxel prohibit (a terra o massa a prop d\'un '
                                   'obstacle): primer tram = pas de sortida')
        self.passada = st['passada']
        self.n_plans += 1
        v = info['vertexs']
        self.get_logger().info(
            f"Pla #{self.n_plans} ({motiu}): passada {st['passada']} ({PASSADES[st['passada']]}), "
            f"{exp}, A* {st['ms']:.1f} ms, total {info['ms']:.1f} ms; {len(info['celes'])} vòxels "
            f"-> {len(v)} vèrtexs -> {len(punts)} punts ({info['suavitzat']}), "
            f"{info['llargada']:.2f} m, z {punts[:, 2].min():.2f}..{punts[:, 2].max():.2f} m. "
            f"Vèrtexs: " + ' '.join(f'({x:.2f}, {y:.2f}, {z:.2f})' for x, y, z in v))
        return punts

    # ------------------------------------------------------------ sortides

    def _publica(self):
        header = Header(stamp=self.get_clock().now().to_msg(), frame_id='map')
        msg = Path(header=header)
        marker = Marker(header=header, ns='plan_3d', id=0)
        if self.cami is None or len(self.cami) == 0:
            marker.action = Marker.DELETE
        else:
            for (x, y, z), yaw in zip(self.cami, path_yaws_3d(self.cami)):
                ps = PoseStamped(header=header)
                ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = float(x), float(y), float(z)
                ps.pose.orientation.z = math.sin(yaw / 2.0)
                ps.pose.orientation.w = math.cos(yaw / 2.0)
                msg.poses.append(ps)
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.08
            marker.color = (ColorRGBA(r=0.20, g=0.85, b=0.35, a=1.0) if self.passada == 1 else
                            ColorRGBA(r=1.00, g=0.60, b=0.10, a=1.0))
            marker.points = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in self.cami]
            if len(marker.points) == 1:          # LINE_STRIP en vol >= 2 (si no, RViz2 avisa)
                marker.points.append(marker.points[0])
        self.pub_plan.publish(msg)
        self.pub_markers.publish(marker)

    def _log(self):
        def pct(v):
            if not v:
                return '-'
            a = np.asarray(v)
            return (f'p50 {np.percentile(a, 50):.1f} / p95 {np.percentile(a, 95):.1f} / '
                    f'màx {a.max():.1f} ms (n={len(a)})')
        self.get_logger().info(f'Plans: {pct(self.ms_plans)}; inflats: {pct(self.ms_inflats)}; '
                               f'plans totals {self.n_plans}, inflats totals {self.n_inflats}')
        self.ms_plans, self.ms_inflats = [], []


def main(args=None):
    rclpy.init(args=args)
    node = Planner3DNode()
    spin_events(node)   # EventsExecutor + tancament segur (DIARI §57)


if __name__ == '__main__':
    main()
