"""Tests de spin_util (DIARI_ERRORS §57): cap node amb EventsExecutor pot quedar penjat en tancar.

Els tests amb rclpy obren processos fills en un domini DDS propi (ROS_DOMAIN_ID 91) i
ROS_LOCALHOST_ONLY, per no tocar cap simulació en marxa.
"""
import os
import signal
import subprocess
import sys
import textwrap
import time

import pytest

from drone_slam_nav.spin_util import TEARDOWN_TIMEOUT, arm_exit_watchdog

PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _env():
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = '91'
    env['ROS_LOCALHOST_ONLY'] = '1'
    env['PYTHONPATH'] = PKG_DIR + os.pathsep + env.get('PYTHONPATH', '')
    return env


def _child(code):
    return subprocess.Popen([sys.executable, '-c', textwrap.dedent(code)], env=_env(),
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def _wait(proc, timeout):
    t0 = time.monotonic()
    try:
        rc = proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()
        pytest.fail(f'el procés NO ha acabat en {timeout} s')
    return rc, time.monotonic() - t0


def _wait_ready(proc, timeout=15.0):
    """Espera la línia 'LLEST' del fill (node creat i girant)."""
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        line = proc.stdout.readline()
        if 'LLEST' in line:
            return
        if line == '' and proc.poll() is not None:
            break
    proc.kill()
    pytest.fail('el node fill no ha arrencat')


def test_arm_exit_watchdog_arrodoneix_amunt_i_minim_1():
    assert TEARDOWN_TIMEOUT <= 5.0
    try:
        assert arm_exit_watchdog(0.2) == 1
        assert arm_exit_watchdog(2.1) == 3
        assert arm_exit_watchdog(3) == 3
    finally:
        signal.alarm(0)


def test_watchdog_acaba_un_proces_penjat():
    p = _child("""
        import time
        from drone_slam_nav.spin_util import arm_exit_watchdog
        arm_exit_watchdog(1)
        time.sleep(60)
    """)
    rc, dt = _wait(p, 10)
    assert rc == -signal.SIGALRM
    assert dt < 5.0


def test_watchdog_no_toca_un_proces_que_acaba_be():
    p = _child("""
        from drone_slam_nav.spin_util import arm_exit_watchdog
        arm_exit_watchdog(2)
        print('fet')
    """)
    rc, _ = _wait(p, 10)
    assert rc == 0
    assert 'fet' in p.stdout.read()


NODE = """
    import time
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    from drone_slam_nav.spin_util import spin_events

    rclpy.init()
    node = Node('prova_spin_util')
    pub = node.create_publisher(String, '/prova_spin_util', 10)
    node.create_subscription(String, '/prova_spin_util', lambda m: None, 10)
    node.create_timer(0.01, lambda: pub.publish(String(data='x')))
    {penjar}
    print('LLEST', flush=True)
    spin_events(node, teardown_timeout=2.0)
    print('SORTIDA', flush=True)
"""

PENJAR = """
    def _penjat():
        time.sleep(60)
    node.destroy_node = _penjat
"""


@pytest.mark.parametrize('sig', [signal.SIGINT, signal.SIGTERM])
def test_node_amb_spin_events_surt_net(sig):
    p = _child(NODE.format(penjar=''))
    _wait_ready(p)
    time.sleep(1.0)                      # trànsit propi a 100 Hz mentre gira
    p.send_signal(sig)
    rc, dt = _wait(p, 10)
    assert rc == 0
    assert dt < 2.0
    assert 'SORTIDA' in p.stdout.read()


def test_tancament_penjat_el_mata_el_vigilant():
    """Simula el penjament del §57 (destroy_node que no torna): el procés mor igualment."""
    p = _child(NODE.format(penjar=PENJAR))
    _wait_ready(p)
    time.sleep(0.5)
    p.send_signal(signal.SIGINT)
    rc, dt = _wait(p, 15)
    assert rc == -signal.SIGALRM
    assert 1.5 < dt < 5.0
