#!/usr/bin/env python3
"""Grava una finestra a 1920x1080 / 30 fps (o en fa una captura PNG) a la pantalla DP-2.

Per què no `ffmpeg -f x11grab`: l'ffmpeg de conda-forge no porta x11grab i no tenim sudo per a l'apt.
Aquí: mss (XShm) llegeix la pantalla, i l'ffmpeg (conda) codifica.

Passos:
  1. --finestra "RViz": busca la finestra pel títol (python-xlib), la porta a DP-2 (x = 2560) i la posa
     a pantalla completa (_NET_WM_STATE_FULLSCREEN). Així la zona gravada = la finestra, exactament.
  2. Engega l'ordre --cmd (p. ex. `docker exec ... ros2 bag play ...`) després de --abans s.
  3. Grava --durada s amb un rellotge fix de 30 fps: si un fotograma arriba tard, es repeteix l'anterior
     (la durada del vídeo = temps real). Intermedi sense pèrdues (x264 -qp 0 ultrafast) i després el màster:
     H.264 -crf 16 -preset slow -pix_fmt yuv420p, sense àudio.
  --png: en lloc de vídeo, desa 1 captura PNG 1920x1080 quan han passat --abans s des de --cmd.

Ús: python3 captura.py --finestra RViz --sortida G4.mp4 --durada 15 [--cmd "..."] [--abans 0]
"""
import argparse
import os
import queue
import shlex
import subprocess
import threading
import time

import mss
import mss.tools
from Xlib import X, display, protocol

MON = {'left': 2560, 'top': 0, 'width': 1920, 'height': 1080}     # DP-2
FFMPEG = os.path.expanduser('~/miniconda3/envs/atlas_media/bin/ffmpeg')


def busca_finestra(d, nom):
    arrel = d.screen().root
    trobades = []

    def rec(w):
        try:
            t = w.get_wm_name()
            if t and nom in str(t):
                attrs = w.get_attributes()
                if attrs.map_state == X.IsViewable:
                    trobades.append(w)
            for c in w.query_tree().children:
                rec(c)
        except Exception:
            pass
    rec(arrel)
    return trobades[0] if trobades else None


def pantalla_completa_dp2(nom, timeout=60):
    d = display.Display()
    t0 = time.time()
    w = None
    while time.time() - t0 < timeout and w is None:
        w = busca_finestra(d, nom)
        if w is None:
            time.sleep(0.5)
    if w is None:
        raise SystemExit(f'No trobo cap finestra amb "{nom}" al títol')
    arrel = d.screen().root
    st = d.intern_atom('_NET_WM_STATE')
    fs = d.intern_atom('_NET_WM_STATE_FULLSCREEN')

    def estat(accio):           # 0 treure, 1 posar
        ev = protocol.event.ClientMessage(window=w, client_type=st, data=(32, [accio, fs, 0, 1, 0]))
        arrel.send_event(ev, event_mask=X.SubstructureRedirectMask | X.SubstructureNotifyMask)
        d.flush()
    estat(0)
    time.sleep(1.5)
    # _NET_MOVERESIZE_WINDOW (el gestor de finestres sí que en fa cas; un configure directe, no)
    mr = d.intern_atom('_NET_MOVERESIZE_WINDOW')
    arrel.send_event(protocol.event.ClientMessage(
        window=w, client_type=mr, data=(32, [(0xF << 8) | 10 | (2 << 12), MON['left'] + 140, 100, 1500, 800])),
        event_mask=X.SubstructureRedirectMask | X.SubstructureNotifyMask)
    d.flush()
    time.sleep(1.5)
    estat(1)
    act = d.intern_atom('_NET_ACTIVE_WINDOW')
    arrel.send_event(protocol.event.ClientMessage(window=w, client_type=act, data=(32, [1, X.CurrentTime, 0, 0, 0])),
                     event_mask=X.SubstructureRedirectMask | X.SubstructureNotifyMask)
    d.flush()
    time.sleep(2.0)
    g = w.get_geometry()
    tr = w.translate_coords(arrel, 0, 0)
    return (-tr.x, -tr.y, g.width, g.height), str(w.get_wm_name())


def grava(sortida, durada, fps, cmd, abans, vf='', keep_inter=False):
    inter = sortida + '.inter.mkv'
    ff = subprocess.Popen([FFMPEG, '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgra',
                           '-s', f'{MON["width"]}x{MON["height"]}', '-r', str(fps), '-i', '-',
                           '-c:v', 'libx264', '-preset', 'ultrafast', '-qp', '0', inter], stdin=subprocess.PIPE)
    q = queue.Queue(maxsize=90)

    def escriptor():
        while True:
            b = q.get()
            if b is None:
                break
            ff.stdin.write(b)
    th = threading.Thread(target=escriptor, daemon=True)
    th.start()
    proc = subprocess.Popen(cmd, shell=True) if cmd else None
    time.sleep(abans)
    n = int(round(durada * fps))
    repetits = 0
    with mss.MSS() as s:
        t0 = time.perf_counter()
        ultim = None
        for k in range(n):
            objectiu = t0 + k / fps
            ara = time.perf_counter()
            if ara < objectiu:
                time.sleep(objectiu - ara)
            if time.perf_counter() - objectiu > 1.0 / fps and ultim is not None:
                q.put(ultim)                       # anem tard: repeteix (manté el temps real)
                repetits += 1
                continue
            ultim = bytes(s.grab(MON).raw)
            q.put(ultim)
    q.put(None)
    th.join()
    ff.stdin.close()
    ff.wait()
    filtre = ['-vf', vf] if vf else []
    subprocess.run([FFMPEG, '-y', '-loglevel', 'error', '-i', inter] + filtre + ['-c:v', 'libx264', '-crf', '16',
                    '-preset', 'slow', '-pix_fmt', 'yuv420p', '-r', str(fps), '-an', '-frames:v', str(n),
                    sortida], check=True)
    if not keep_inter:
        os.remove(inter)
    return proc, n, repetits


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--finestra', required=True)
    ap.add_argument('--sortida', required=True)
    ap.add_argument('--durada', type=float, default=15.0)
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--cmd', default='')
    ap.add_argument('--abans', type=float, default=0.0)
    ap.add_argument('--png', action='store_true')
    ap.add_argument('--no-colocar', action='store_true')
    ap.add_argument('--vf', default='', help="filtre ffmpeg per al màster (p. ex. retall + escala de G1)")
    ap.add_argument('--guarda-intermedi', action='store_true', help='conserva el .inter.mkv sense pèrdues')
    a = ap.parse_args()
    if not a.no_colocar:
        geo, titol = pantalla_completa_dp2(a.finestra)
        print(f'finestra "{titol}" a {geo}')
        if geo != (MON['left'], MON['top'], MON['width'], MON['height']):
            print(f'AVÍS: la finestra no ocupa exactament DP-2 ({geo})')
    if a.png:
        proc = subprocess.Popen(a.cmd, shell=True) if a.cmd else None
        time.sleep(a.abans)
        with mss.MSS() as s:
            mss.tools.to_png(s.grab(MON).rgb, (MON['width'], MON['height']), output=a.sortida)
        print(f'PNG {a.sortida}')
    else:
        proc, n, rep = grava(a.sortida, a.durada, a.fps, a.cmd, a.abans, a.vf, a.guarda_intermedi)
        print(f'{a.sortida}: {n} fotogrames, {rep} repetits per retard ({100 * rep / n:.1f} %)')
    if proc:
        proc.wait()


if __name__ == '__main__':
    main()
