"""Torna a habilitar el GPS a l'EKF2 (ordre 43006, GPS, param3 = 1) i espera l'ACK. NOMÉS A TERRA.

Desfà l'aïllament del FDIR (Fita 5b) sense reiniciar PX4: l'ordre 43006 amb param3 = 0 deixa el
bit 0 d'EKF2_SENS_EN a 0 DESAT a parameters.bson (PRE_AUDITORIA C2). Amb el dron desarmat, PX4
desa el canvi tot seguit; l'EKF2 torna a fusionar el GPS (cs_gnss_pos True) uns 0,5 s després
(mesurat a terra 7/12: 0,51-0,52 s en 3 cicles; la pre-auditoria en preveia 10 s). No tanca la
porta de la visió: atura abans la pila (fita5b.launch.py).
Ús (dins del contenidor, entorn de ROS 2 carregat):  python3 gps_ekf2_on.py
"""
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from px4_msgs.msg import VehicleCommand, VehicleCommandAck, VehicleStatus

rclpy.init()
n = rclpy.create_node('gps_ekf2_on')
qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                 history=HistoryPolicy.KEEP_LAST, depth=5)
pub = n.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', qos)
st = {'n': 0}
n.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v4', lambda m: st.update(arm=m.arming_state), qos)
n.create_subscription(VehicleCommandAck, '/fmu/out/vehicle_command_ack_v1',
                      lambda m: st.update(ack=m.result) if m.command == 43006 and st['n'] else None, qos)
t0 = time.time()
while 'arm' not in st and time.time() - t0 < 5.0:
    rclpy.spin_once(n, timeout_sec=0.05)
if st.get('arm') != 1:
    print(f"ATURAT: arming_state = {st.get('arm')} (1 = desarmat). Només es fa a terra i desarmat.")
    sys.exit(1)
t0 = time.time()
last = 0.0
while time.time() - t0 < 5.0 and st.get('ack') != 0:
    if time.time() - last >= 0.05:
        m = VehicleCommand(command=43006, param1=0.0, param2=0.0, param3=1.0, target_system=1,
                           target_component=1, source_system=1, source_component=1, from_external=True)
        m.timestamp = n.get_clock().now().nanoseconds // 1000
        pub.publish(m)
        st['n'] += 1
        last = time.time()
    rclpy.spin_once(n, timeout_sec=0.01)
if st.get('ack') == 0:
    print(f"GPS habilitat a l'EKF2: ACK ACCEPTED als {(time.time() - t0) * 1e3:.0f} ms ({st['n']} ordres)")
else:
    print(f"SENSE ACK ACCEPTED en 5 s ({st['n']} ordres, últim resultat {st.get('ack')})")
    sys.exit(1)
