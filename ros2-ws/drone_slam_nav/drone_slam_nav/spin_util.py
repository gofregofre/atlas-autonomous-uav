"""Gir i tancament SEGUR dels nodes amb EventsExecutor (DIARI_ERRORS §57).

Problema mesurat (2026-12-09): en aturar la pila 5d amb Ctrl+C, 16 de 17 processos van acabar
net, però mmwave_radar_node es va quedar penjat per sempre (futex, 0 % CPU) DESPRÉS de
rclpy.try_shutdown(): ja no tenia el gestor de SIGINT de rclpy i tampoc responia a SIGTERM.
És una cursa intermitent del tancament de l'EventsExecutor (C++) de rclpy 7.1.11 (Jazzy): els
5 nodes que l'usen tenien el mateix main() i només un es va penjar. Un node orfe així queda
viu quan s'engega la pila següent (dos radars publicant /radar/points, un participant DDS de més).

Solució (dues capes):
  1. tancar l'executor explícitament (shutdown + remove_node) abans de destruir el node;
  2. arm_exit_watchdog(): signal.alarm amb l'acció PER DEFECTE de SIGALRM. Si el tancament es
     penja més de 'teardown_timeout' segons, el nucli de Linux acaba el procés (codi -14), sense
     dependre del GIL ni de cap fil de Python.
"""
import math
import signal

TEARDOWN_TIMEOUT = 3.0   # s: el tancament normal triga < 0,3 s


def arm_exit_watchdog(seconds):
    """Arma l'alarma del nucli: si el procés continua viu d'aquí a 'seconds' s, SIGALRM l'acaba
    (acció per defecte = terminar). Torna els segons armats (enter >= 1)."""
    s = max(1, int(math.ceil(float(seconds))))
    signal.signal(signal.SIGALRM, signal.SIG_DFL)
    signal.alarm(s)
    return s


def spin_events(node, teardown_timeout=TEARDOWN_TIMEOUT):
    """Fa girar 'node' amb EventsExecutor fins a Ctrl+C / SIGTERM / shutdown, i el tanca amb el
    vigilant de sortida armat (no torna mai penjat més de 'teardown_timeout' s)."""
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.experimental import EventsExecutor

    executor = EventsExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        arm_exit_watchdog(teardown_timeout)
        try:
            executor.shutdown(timeout_sec=1.0)
            executor.remove_node(node)
        except Exception:      # noqa: BLE001 (el context ja pot estar tancat: no és un error)
            pass
        node.destroy_node()
        rclpy.try_shutdown()
