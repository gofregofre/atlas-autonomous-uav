# Demana a PX4 que aterri (VEHICLE_CMD_NAV_LAND, cada 2 s fins que és en mode Land) i espera que desarmi
# (màx 90 s). El fa servir vol_sense_gps.sh (Fita 5a, Fase 26).
import time
import rclpy
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from px4_msgs.msg import VehicleCommand, VehicleStatus
rclpy.init()
n = rclpy.create_node('aterra_p24')
qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                 history=HistoryPolicy.KEEP_LAST, depth=1)
pub = n.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', qos)
st = {}
n.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v4', lambda m: st.update(a=m.arming_state, n=m.nav_state), qos)
t0 = time.time(); last = 0
while time.time() - t0 < 90:
    rclpy.spin_once(n, timeout_sec=0.1)
    if st.get('a') == 1:
        print(f'DESARMAT després de {time.time()-t0:.0f} s'); break
    if time.time() - last > 2.0 and st.get('n') != 18:
        m = VehicleCommand(command=VehicleCommand.VEHICLE_CMD_NAV_LAND, target_system=1, target_component=1,
                           source_system=1, source_component=1, from_external=True)
        m.timestamp = n.get_clock().now().nanoseconds // 1000
        pub.publish(m); last = time.time(); print('LAND enviat, nav_state', st.get('n'))
else:
    print('TEMPS ESGOTAT', st)
