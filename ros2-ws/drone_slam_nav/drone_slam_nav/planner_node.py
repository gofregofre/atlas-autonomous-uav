"""Node planner_node: camí A* sobre /map des de la pose de l'EKF fins a l'objectiu.

IMPORTANT ("cervell"): només fa servir /map i /ekf/pose. Mai /ground_truth.

Entrades:
  /map        (nav_msgs/OccupancyGrid del mapper, 0..100 o -1 = desconegut)
  /ekf/pose   (geometry_msgs/PoseWithCovarianceStamped)
  /goal_pose  (geometry_msgs/PoseStamped; el botó "2D Goal Pose" de RViz2)
              o bé els paràmetres goal_x, goal_y en engegar el node.

Cada 1/rate s (1 Hz):
  1. Mapa -> probabilitats -> obstacles (p >= 0.65) inflats `inflation_radius` m.
  2. Si hi ha camí i el tros que queda (dron -> waypoints pendents) és lliure al mapa NOU,
     es manté (evita que el camí salti d'un costat a l'altre d'una columna).
  3. Si no hi ha camí, ha canviat l'objectiu o el camí queda bloquejat: A* + simplificació.

Publica:
  /plan          (nav_msgs/Path, frame 'map'): [posició del dron, waypoint, ..., objectiu].
                 Orientació de cada pose = yaw del tram que en surt (el dron mira on va).
                 Path BUIT = no hi ha camí (el seguidor s'ha d'aturar).
  /map_inflated  (nav_msgs/OccupancyGrid): el mapa tal com el veu l'A* (inflat = 100).

Ús:
  ros2 run drone_slam_nav planner_node
  ros2 run drone_slam_nav planner_node --ros-args -p goal_x:=9.0 -p goal_y:=9.0
"""
import math
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from rcl_interfaces.msg import ParameterDescriptor
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import Header

from .frames import yaw_from_quaternion
from .path_utils import (closest_segment, line_of_sight, nearest_free_cell, occupancy_to_prob,
                         path_length, plan_path, planning_logodds, segment_yaws, world_to_cell)

TOPIC_MAP = '/map'
TOPIC_EKF_POSE = '/ekf/pose'
TOPIC_GOAL = '/goal_pose'
TOPIC_PLAN = '/plan'
TOPIC_MAP_INFLATED = '/map_inflated'


class PlannerNode(Node):

    def __init__(self):
        super().__init__('planner_node')

        self.declare_parameter('rate', 1.0)                # Hz de replanificació
        # m: radi x500 fins a la punta d'hèlix (0.386, model SDF) + marge. 0.9 i no 0.7: amb una
        # columna MIG VISTA (només l'arc del davant al mapa) el camí que la vorejeja pot passar a
        # sqrt(0.27² + r²) del centre: 0.75 m amb r = 0.7 (quasi xoc, vol del 2026-12-04), 0.94 amb 0.9.
        self.declare_parameter('inflation_radius', 0.9)
        self.declare_parameter('occupied_threshold', 0.65)
        self.declare_parameter('unknown_penalty', 5.0)     # K de planner.a_star
        self.declare_parameter('altitude', 2.0)            # z dels poses de /plan (només visual)
        # goal_x/goal_y: qualsevol tipus (9, 9.0, 'nan' des d'un launch) -> float
        lliure = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter('goal_x', math.nan, lliure)
        self.declare_parameter('goal_y', math.nan, lliure)

        # Fase 27: d'on ve la pose estimada (/px4/pose sense GPS ni balises)
        self.declare_parameter('pose_topic', TOPIC_EKF_POSE)
        p = {n: self.get_parameter(n).value for n in [
            'rate', 'inflation_radius', 'occupied_threshold', 'unknown_penalty', 'altitude',
            'goal_x', 'goal_y']}
        p['goal_x'], p['goal_y'] = float(p['goal_x']), float(p['goal_y'])
        self.p = p
        self.pose_topic = str(self.get_parameter('pose_topic').value)

        self.map_msg = None
        self.pose = None            # (x, y, yaw) de l'EKF
        self.goal = None            # (x, y) demanat
        self.goal_nou = False
        self.waypoints = None       # camí vigent, en metres: [inici, ..., objectiu]
        self.n_plans = 0

        if not math.isnan(p['goal_x']) and not math.isnan(p['goal_y']):
            self.goal = (p['goal_x'], p['goal_y'])
            self.goal_nou = True

        qos_latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(OccupancyGrid, TOPIC_MAP, self._on_map, qos_latched)
        self.create_subscription(PoseWithCovarianceStamped, self.pose_topic, self._on_pose, 10)
        self.create_subscription(PoseStamped, TOPIC_GOAL, self._on_goal, 10)
        self.pub_plan = self.create_publisher(Path, TOPIC_PLAN, qos_latched)
        self.pub_inflated = self.create_publisher(OccupancyGrid, TOPIC_MAP_INFLATED, qos_latched)
        self.create_timer(1.0 / p['rate'], self._on_timer)

        self.get_logger().info(
            f"Inflat {p['inflation_radius']} m, llindar {p['occupied_threshold']}, "
            f"replanificació a {p['rate']} Hz. Objectiu: "
            + (f'({self.goal[0]:.2f}, {self.goal[1]:.2f})' if self.goal else
               f'esperant {TOPIC_GOAL} ("2D Goal Pose" de RViz2)'))

    # ------------------------------------------------------------ entrades

    def _on_map(self, msg):
        self.map_msg = msg

    def _on_pose(self, msg):
        q = msg.pose.pose.orientation
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                     yaw_from_quaternion(q.x, q.y, q.z, q.w))

    def _on_goal(self, msg):
        if msg.header.frame_id not in ('', 'map'):
            self.get_logger().warn(f"Objectiu en frame '{msg.header.frame_id}' ignorat (cal 'map')")
            return
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.goal_nou = True
        self.get_logger().info(f'Objectiu nou: ({self.goal[0]:.2f}, {self.goal[1]:.2f})')
        self._on_timer()     # resposta immediata, sense esperar el temporitzador

    # ------------------------------------------------------------ planificació

    def _on_timer(self):
        if self.map_msg is None or self.pose is None or self.goal is None:
            return
        info = self.map_msg.info
        res = info.resolution
        origen = (info.origin.position.x, info.origin.position.y)
        prob = occupancy_to_prob(self.map_msg.data, info.width, info.height)
        log_plan, bloq = planning_logodds(prob, self.p['inflation_radius'] / res,
                                          self.p['occupied_threshold'])
        self._publish_inflated(bloq)

        dron = self.pose[:2]
        motiu = None
        if self.goal_nou:
            motiu = 'objectiu nou'
        elif self.waypoints is None:
            motiu = 'sense camí'
        else:
            i = closest_segment(dron, self.waypoints)
            pendents = [dron] + self.waypoints[i + 1:]
            if not self._is_free(pendents, bloq, origen, res):
                motiu = 'camí bloquejat pel mapa nou'
            else:
                self.waypoints = pendents
        self.goal_nou = False

        if motiu is not None:
            self.waypoints = self._plan(dron, prob, log_plan, bloq, origen, res, motiu)
        self._publish_plan()

    def _is_free(self, punts, bloq, origen, res):
        celes = [world_to_cell(x, y, origen, res) for x, y in punts]
        # El primer tram surt del dron: si el dron ja és dins de la zona inflada (s'hi ha acostat
        # massa), la cel·la de sortida és bloquejada; en aquest cas es mira des de la lliure més propera.
        if not self._dins(celes[0], bloq) or bloq[celes[0][1], celes[0][0]]:
            lliure = nearest_free_cell(bloq, celes[0]) if self._dins(celes[0], bloq) else None
            if lliure is None:
                return False
            celes[0] = lliure
        return all(line_of_sight(bloq, a, b) for a, b in zip(celes[:-1], celes[1:]))

    @staticmethod
    def _dins(c, bloq):
        return 0 <= c[0] < bloq.shape[1] and 0 <= c[1] < bloq.shape[0]

    def _plan(self, dron, prob, log_plan, bloq, origen, res, motiu):
        t0 = time.perf_counter()
        punts, info = plan_path(prob, log_plan, bloq, origen, res, dron, self.goal,
                                self.p['occupied_threshold'], self.p['unknown_penalty'])
        if punts is None:
            self.get_logger().warn(f'Sense camí ({motiu}): {info}')
            return None
        if info['objectiu_mogut'] is not None:
            x, y = info['objectiu_mogut']
            self.get_logger().warn(f'Objectiu massa a prop d\'un obstacle: el moc a ({x:.2f}, {y:.2f})')
        if info['sortida']:
            self.get_logger().warn('El dron és dins la zona inflada: primer tram = pas de sortida')
        cami = info['celes']
        desconegudes = sum(1 for cx, cy in cami if prob[cy, cx] == 0.5)
        self.n_plans += 1
        self.get_logger().info(
            f'Pla #{self.n_plans} ({motiu}): {len(cami)} cel·les -> {len(punts)} punts, '
            f'{path_length(punts):.2f} m ({desconegudes} cel·les desconegudes), '
            f'{1000 * (time.perf_counter() - t0):.0f} ms. Punts: '
            + ' '.join(f'({x:.2f}, {y:.2f})' for x, y in punts))
        return punts

    # ------------------------------------------------------------ sortides

    def _header(self):
        return Header(stamp=self.get_clock().now().to_msg(), frame_id='map')

    def _publish_plan(self):
        msg = Path(header=self._header())
        if self.waypoints is not None:
            yaws = segment_yaws(self.waypoints)
            yaws = yaws + [yaws[-1]] if yaws else [self.pose[2]]
            for (x, y), yaw in zip(self.waypoints, yaws):
                ps = PoseStamped(header=msg.header)
                ps.pose.position.x, ps.pose.position.y = float(x), float(y)
                ps.pose.position.z = float(self.p['altitude'])
                ps.pose.orientation.z = math.sin(yaw / 2.0)
                ps.pose.orientation.w = math.cos(yaw / 2.0)
                msg.poses.append(ps)
        self.pub_plan.publish(msg)

    def _publish_inflated(self, bloq):
        valors = np.asarray(self.map_msg.data, dtype=np.int8).reshape(bloq.shape).copy()
        valors[bloq] = 100
        msg = OccupancyGrid(header=self._header())
        msg.info = self.map_msg.info
        msg.data = valors.ravel().tolist()
        self.pub_inflated.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
