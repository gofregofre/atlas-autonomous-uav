"""Conversions entre ENU (ROS 2 / Gazebo / RViz) i NED (PX4).

ENU: x = Est,  y = Nord, z = Amunt. Yaw des de l'Est, positiu antihorari.
NED: x = Nord, y = Est,  z = Avall. Yaw des del Nord, positiu horari.
"""
import math

from .ekf import angle_wrap


def enu_to_ned(x_enu, y_enu, z_enu):
    """(Est, Nord, Amunt) -> (Nord, Est, Avall)."""
    return y_enu, x_enu, -z_enu


def ned_to_enu(x_ned, y_ned, z_ned):
    """(Nord, Est, Avall) -> (Est, Nord, Amunt)."""
    return y_ned, x_ned, -z_ned


def yaw_enu_to_ned(yaw_enu):
    return float(angle_wrap(math.pi / 2.0 - yaw_enu))


def yaw_ned_to_enu(yaw_ned):
    return float(angle_wrap(math.pi / 2.0 - yaw_ned))


def yaw_from_quaternion(x, y, z, w):
    """Yaw (rotació al voltant de Z) d'un quaternió, en el mateix marc que el quaternió.

    Fórmula estàndard Z-Y-X (yaw-pitch-roll). Resultat dins [-pi, pi).
    """
    return float(angle_wrap(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))))


def roll_pitch_flu_from_px4_q(q):
    """Roll i pitch del cos en FLU/ENU a partir del quaternió de PX4 (vehicle_attitude.q).

    PX4: q = [w, x, y, z], rotació del cos FRD (Endavant, Dreta, Avall) al món NED.
    Angles Z-Y-X en FRD/NED: roll > 0 = ala dreta avall, pitch > 0 = morro amunt.
    El mateix gir físic en FLU/ENU (eixos y i z al revés) dona:
      roll_flu = roll_frd      (gir al voltant del mateix eix endavant)
      pitch_flu = -pitch_frd   (l'eix y apunta al costat contrari: pitch > 0 = morro AVALL)
    i la rotació cos->món és R = Rz(yaw_enu) · Ry(pitch_flu) · Rx(roll_flu).
    El yaw no es retorna: el de PX4 té biaix (biaix inicial del magnetòmetre); el yaw el dona l'EKF.
    """
    w, x, y, z = (float(v) for v in q)
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    return roll, -pitch
