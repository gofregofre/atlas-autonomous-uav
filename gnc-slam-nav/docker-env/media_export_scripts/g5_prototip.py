#!/usr/bin/env python3
"""G5: el prototip de Jupyter (codi_a_transformar.txt), VERSIÓ CORREGIDA, animat en PNG 1920x1080 a 30 fps.

Què és del prototip i què no (per dir-ho a la presentació):
  - Del prototip (mateixes fórmules i paràmetres): robot "Robotito" amb model d'odometria rot1-trans-rot2,
    EKF 2D range-bearing contra balises puntuals (sigma_r 5 cm, sigma_phi 1°, R = 0,1 I, Sigma0 = 500 I),
    el·lipse al 95 % (factor 2,448), mapa log-odds 0,1 m/cel·la (lliure 0,15 / ocupat 0,85, rajos cap a
    cada balisa), A* 8-veïns amb cost d (1 + 5 p) i navegació d'1 cel·la per iteració cap al següent node.
  - Les 3 correccions del teaser (§0), marcades al codi amb "CORRECCIÓ":
      1. A* sense bucle infinit quan no hi ha ruta (retorna [] en lloc de penjar-se reconstruint el camí).
      2. Desconegut != mur: només és obstacle p >= 0,65 (abans p >= 0,5 bloquejava tot el que no s'havia vist).
      3. Jacobians G i V avaluats amb la theta ESTIMADA mu_2 (abans amb la real: data leakage).
  - Canvis per poder-ho renderitzar (no són algorisme): A* amb heapq en lloc de llistes O(N^2) (mateixa
    funció de cost i mateixa heurística); graella ampliada a 240x240 (-8..16 m) per veure l'objectiu
    (8,5; 8,5) de la Fita 4; balises = les 4 columnes de config/beacons.yaml; llavor aleatòria fixa;
    primer moviment fix (rot1 = 0, trans = 0,1 m, rot2 = 0) en lloc d'input(); figura 16:9 fons negre.

Ús: python3 g5_prototip.py [--out ~/atlas_media_export/G5_matplotlib_prototip] [--fps 30 --durada 15]
"""
import argparse
import heapq
import json
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

import enquadrament as E  # noqa: E402

np.random.seed(7)

sigma_r = 0.05
sigma_phi = np.deg2rad(1.0)
Q = np.array([[sigma_r ** 2, 0.0], [0.0, sigma_phi ** 2]])
RES = 0.1
O = 80                    # cel·la de l'origen (prototip: 50 amb 100x100; aquí 240x240 → -8..16 m)
N = 240


def angle_wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class Robotito:
    def __init__(self, x, y, th, a1, a2, a3, a4):
        self.x, self.y, self.theta = x, y, th
        self.a1, self.a2, self.a3, self.a4 = a1, a2, a3, a4

    def actualitzar_posicio(self, trans, rot1, rot2):
        self.x += trans * np.cos(self.theta + rot1)
        self.y += trans * np.sin(self.theta + rot1)
        self.theta = self.theta + rot1 + rot2

    def matrius_prediction(self, mu, trans, rot1, rot2):
        th = mu[2, 0]     # CORRECCIÓ 3: theta ESTIMADA (abans self.theta, la real)
        G = np.array([[1, 0, -trans * np.sin(th + rot1)],
                      [0, 1, trans * np.cos(th + rot1)],
                      [0, 0, 1]])
        V = np.array([[-trans * np.sin(th + rot1), np.cos(th + rot1), 0],
                      [trans * np.cos(th + rot1), np.sin(th + rot1), 0],
                      [1, 0, 1]])
        M = np.identity(3)
        M[0, 0] = self.a1 * rot1 ** 2 + self.a2 * rot2 ** 2
        M[1, 1] = self.a3 * trans ** 2 + self.a4 * (rot1 ** 2 + rot2 ** 2)
        M[2, 2] = self.a1 * rot1 ** 2 + self.a2 * trans ** 2
        return G, V, M

    @staticmethod
    def matrius_correction(mu, lx, ly):
        j, k = lx - mu[0, 0], ly - mu[1, 0]
        q = j ** 2 + k ** 2
        return np.array([[-j / math.sqrt(q), -k / math.sqrt(q), 0.0], [k / q, -j / q, -1.0]])

    def range_bearing(self, lx, ly):
        h = np.array([[math.hypot(lx - self.x, ly - self.y)],
                      [angle_wrap(np.arctan2(ly - self.y, lx - self.x) - self.theta)]])
        return h + np.random.multivariate_normal([0, 0], Q).reshape(2, 1)


def predict(robot, mu, sigma, trans, rot1, rot2, R):
    G, V, M = robot.matrius_prediction(mu, trans, rot1, rot2)
    mu_p = np.array([[mu[0, 0] + trans * np.cos(mu[2, 0] + rot1)],
                     [mu[1, 0] + trans * np.sin(mu[2, 0] + rot1)],
                     [angle_wrap(mu[2, 0] + rot1 + rot2)]])
    return mu_p, G @ sigma @ G.T + V @ M @ V.T + R


def correct(mu, sigma, zs, lands):
    for z, (lx, ly) in zip(zs, lands):
        zp = np.array([[math.hypot(lx - mu[0, 0], ly - mu[1, 0])],
                       [angle_wrap(np.arctan2(ly - mu[1, 0], lx - mu[0, 0]) - mu[2, 0])]])
        H = Robotito.matrius_correction(mu, lx, ly)
        K = sigma @ H.T @ np.linalg.inv(H @ sigma @ H.T + Q)
        inn = z - zp
        inn[1, 0] = angle_wrap(inn[1, 0])
        mu = mu + K @ inn
        mu[2, 0] = angle_wrap(mu[2, 0])
        sigma = (np.identity(3) - K @ H) @ sigma
    return mu, sigma


def el_lipse(mu, sigma, f=2.448):
    t = np.linspace(0, 2 * np.pi, 100)
    w, v = np.linalg.eigh((sigma[:2, :2] + sigma[:2, :2].T) / 2)
    return v @ np.sqrt(np.diag(np.abs(w))) @ np.vstack([f * np.cos(t), f * np.sin(t)]) + mu[:2]


def p2l(p):
    return np.log(p / (1 - p))


def l2p(l):
    return 1.0 - 1.0 / (1.0 + np.exp(l))


def actualitzar_mapa(grid, x, y, th, zs):
    lliures, ocupades = set(), set()
    for z in zs:
        r, phi = z[0, 0], z[1, 0]
        a = th + phi
        for k in range(math.floor(r / RES)):
            lliures.add((math.floor((x + k * RES * np.cos(a)) / RES) + O,
                         math.floor((y + k * RES * np.sin(a)) / RES) + O))
        ocupades.add((math.floor((x + r * np.cos(a)) / RES) + O, math.floor((y + r * np.sin(a)) / RES) + O))
    lliures -= ocupades
    for cx, cy in lliures:
        if 0 <= cx < N and 0 <= cy < N:
            grid[cy, cx] += p2l(0.15) - p2l(0.5)
    for cx, cy in ocupades:
        if 0 <= cx < N and 0 <= cy < N:
            grid[cy, cx] += p2l(0.85) - p2l(0.5)


def cost_transicio(p, dx, dy, llindar=0.65, K=5.0):
    if p >= llindar:          # CORRECCIÓ 2: abans p >= 0.5 → el desconegut (0,5) era un mur
        return math.inf
    return (math.sqrt(2) if dx and dy else 1.0) * (1.0 + K * p)


def a_star(grid, start, goal):
    prob = l2p(grid)
    obert = [(math.dist(start, goal), 0.0, start)]
    g = {start: 0.0}
    pare = {start: None}
    tancat = set()
    while obert:
        _, gc, c = heapq.heappop(obert)
        if c in tancat:
            continue
        if c == goal:
            cami = [c]
            while pare[cami[-1]] is not None:
                cami.append(pare[cami[-1]])
            return cami                       # [goal, ..., start] com el prototip
        tancat.add(c)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                n = (c[0] + dx, c[1] + dy)
                if (dx, dy) == (0, 0) or not (0 <= n[0] < N and 0 <= n[1] < N) or n in tancat:
                    continue
                gn = gc + cost_transicio(prob[n[1], n[0]], dx, dy)
                if gn < g.get(n, math.inf):
                    g[n], pare[n] = gn, c
                    heapq.heappush(obert, (gn + math.dist(n, goal), gn, n))
    return []                                 # CORRECCIÓ 1: sense ruta → [] (abans bucle infinit)


def simula(max_iter=400):
    lands = [(6.0, 6.0), (-6.0, 6.0), (-6.0, -6.0), (6.0, -6.0)]
    goal_c = (math.floor(E.OBJECTIU[0] / RES) + O, math.floor(E.OBJECTIU[1] / RES) + O)
    robot = Robotito(0.0, 0.0, 0.0, 0.05, 0.06, 0.02, 0.01)
    mu, sigma, R = np.zeros((3, 1)), np.identity(3) * 500, np.identity(3) * 0.1
    grid = np.zeros((N, N))
    rot1, trans, rot2 = 0.0, 0.1, 0.0
    frames = []
    for it in range(1, max_iter + 1):
        robot.actualitzar_posicio(trans, rot1, rot2)
        zs = [robot.range_bearing(lx, ly) for lx, ly in lands]
        mu, sigma = predict(robot, mu, sigma, trans, rot1, rot2, R)
        mu, sigma = correct(mu, sigma, zs, lands)
        actualitzar_mapa(grid, mu[0, 0], mu[1, 0], mu[2, 0], zs)
        act = (math.floor(mu[0, 0] / RES) + O, math.floor(mu[1, 0] / RES) + O)
        cami = a_star(grid, act, goal_c)
        frames.append(dict(it=it, real=(robot.x, robot.y), mu=(mu[0, 0], mu[1, 0]),
                           ell=el_lipse(mu, sigma), grid=grid.copy(), cami=cami))
        if len(cami) > 1:
            nx, ny = (cami[-2][0] - O) * RES, (cami[-2][1] - O) * RES
            dx, dy = nx - mu[0, 0], ny - mu[1, 0]
            trans = math.hypot(dx, dy)
            rot1, rot2 = angle_wrap(math.atan2(dy, dx) - mu[2, 0]), 0.0
        else:
            break                     # 1 node = arribat; 0 = sense ruta (ja no es penja)
    return frames, lands


def dibuixa(frames, lands, out, fps, durada):
    os.makedirs(out, exist_ok=True)
    plt.style.use('dark_background')
    n_png = int(round(fps * durada))
    ext = [(0 - O) * RES, (N - O) * RES, (0 - O) * RES, (N - O) * RES]
    fig = plt.figure(figsize=(19.2, 10.8), dpi=100, facecolor='black')
    ax = fig.add_axes([0, 0, 1, 1])
    hx, hy, ex, ey = [], [], [], []
    last = -1
    for k in range(n_png):
        i = min(int(k * len(frames) / n_png), len(frames) - 1)
        f = frames[i]
        if i != last:
            for j in range(last + 1, i + 1):
                hx.append(frames[j]['real'][0]); hy.append(frames[j]['real'][1])
                ex.append(frames[j]['mu'][0]); ey.append(frames[j]['mu'][1])
            last = i
        ax.clear()
        ax.set_facecolor('black')
        p = l2p(f['grid'])
        ax.imshow(p, origin='lower', extent=ext, cmap='gray_r', vmin=0, vmax=1, alpha=0.85,
                  interpolation='nearest')
        for gx in range(-8, 17):
            ax.axvline(gx, color='#303030', lw=0.6, zorder=1)
            ax.axhline(gx, color='#303030', lw=0.6, zorder=1)
        if f['cami']:
            ax.plot([(c[0] - O) * RES for c in f['cami']], [(c[1] - O) * RES for c in f['cami']],
                    color='#00e5ff', lw=2.5, ls=':', zorder=3)
        ax.plot(hx, hy, color='#2ecc40', lw=3, zorder=4)
        ax.plot(ex, ey, color='#ff8c00', lw=2.5, ls='--', zorder=5)
        ax.plot(f['ell'][0], f['ell'][1], color='#ff8c00', lw=2, zorder=5)
        ax.plot(*f['real'], 'o', color='#2ecc40', ms=11, zorder=6)
        for lx, ly in lands:
            ax.plot(lx, ly, '*', color='#ff2d2d', ms=22, zorder=6)
        ax.plot(*E.OBJECTIU, 'X', color='#ffdc00', ms=20, zorder=6)
        ax.set_xlim(*E.XLIM)
        ax.set_ylim(*E.YLIM)
        ax.set_aspect('equal')
        ax.axis('off')
        fig.savefig(os.path.join(out, f'{k:04d}.png'), dpi=100, facecolor='black')
    plt.close(fig)
    return n_png


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.expanduser('~/atlas_media_export/G5_matplotlib_prototip'))
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--durada', type=float, default=15.0)
    a = ap.parse_args()
    frames, lands = simula()
    f = frames[-1]
    err = [math.dist(x['real'], x['mu']) for x in frames]
    info = dict(iteracions=len(frames), arribat=len(f['cami']) == 1,
                final_real=[round(v, 3) for v in f['real']], final_est=[round(v, 3) for v in f['mu']],
                err_rms_m=round(float(np.sqrt(np.mean(np.square(err)))), 4), err_max_m=round(max(err), 4),
                err_max_des_iter5_m=round(max(err[4:]), 4),
                png=dibuixa(frames, lands, a.out, a.fps, a.durada), fps=a.fps, durada_s=a.durada,
                iter_per_segon=round(len(frames) / a.durada, 2))
    json.dump(info, open(os.path.join(os.path.dirname(a.out), 'g5_info.json'), 'w'), indent=2)
    print(info)


if __name__ == '__main__':
    main()
