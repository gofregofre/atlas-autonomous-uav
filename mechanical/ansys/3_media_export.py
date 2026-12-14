# -*- coding: utf-8 -*-
# =====================================================================================
# ATLAS - Lil-Hopper - Presentacio web - Ansys Mechanical 2025 R1 (Automation > Scripting)
# Exporta fotogrames de "turntable" del brac (malla h=2.5/1.5/1.0, deformacio total i
# von Mises) amb fons blanc i sense llegenda, per fer l'efecte de scroll de la web.
#
# Compatible IronPython 2.7: sense f-strings.
# US: DESPRES d'haver executat 2_mechanical_brac.py (o el journal 1_workbench_setup.wbjn)
#     a la mateixa sessio de Mechanical: Automation > Scripting > obrir aquest fitxer >
#     canviar OUT_DIR (lletra del USB) > Run.
# Cada pas va dins d'un try/except: si una cosa falla, s'apunta a log_media.txt i continua.
# Sortida:
#   OUT_DIR/turn_h2.50_malla/0000.png ... 0047.png
#   OUT_DIR/turn_h1.50_malla/...
#   OUT_DIR/turn_h1.00_malla/ , turn_h1.00_deformacio/ , turn_h1.00_vonmises/
#   OUT_DIR/llegenda_*.png (una imatge AMB llegenda de cada resultat, per referencia)
#   OUT_DIR/animacio_deformacio.mp4 (o .avi) si l'API ho permet
#   OUT_DIR/media_meta.csv (escala de deformacio, min/max, nodes, metode de camera)
#   OUT_DIR/log_media.txt
# =====================================================================================
import os
import math
import datetime

# ------------------------------- parametres ------------------------------------------
OUT_DIR = r"E:\MEDIA_UNI\ansys"      # <-- CANVIA LA LLETRA DEL USB (E:, F:, D: ...)
N_FRAMES = 48                        # 360 / 48 = 7.5 graus per fotograma
WIDTH, HEIGHT = 1920, 1080
DEF_SCALE = 100.0                    # escala visual de la deformacio (s'etiqueta a la web)
MESH_ONLY_H = [2.5, 1.5]             # nomes malla (no cal resoldre)
FINE_H = 1.0                         # malla + resolucio + resultats
# Geometria del brac (log de 2_: y de -62.5 a ~86.5 mm, x centrat a 0, z de 0 a 5 mm)
FOCAL_MM = (0.0, 12.0, 2.5)
SCENE_WIDTH_MM = 185.0               # amplada visible fixa (enquadrament identic a tots els frames)
TILT = 0.30                          # inclinacio de la camera al llarg de l'eix del brac (3/4)

if not os.path.isdir(OUT_DIR):
    os.makedirs(OUT_DIR)

LOG = []
META = []


def log(msg):
    line = "[%s] %s" % (datetime.datetime.now().strftime("%H:%M:%S"), msg)
    LOG.append(line)
    print(line)
    try:
        f = open(os.path.join(OUT_DIR, "log_media.txt"), "w")
        f.write("\n".join(LOG))
        f.close()
    except Exception:
        pass


def meta(key, value):
    META.append((key, str(value)))
    try:
        f = open(os.path.join(OUT_DIR, "media_meta.csv"), "w")
        f.write("clau,valor\n")
        for k, v in META:
            f.write("%s,%s\n" % (k, v.replace(",", ";")))
        f.close()
    except Exception:
        pass


def step(name, fn):
    """Executa fn() i, si falla, ho apunta i continua. Retorna True si ha anat be."""
    try:
        fn()
        log("OK  " + name)
        return True
    except Exception as e:
        log("FALLA " + name + " -> " + str(e))
        return False


log("Inici export de media. OUT_DIR = " + OUT_DIR)

# ------------------------------- model -----------------------------------------------
model = ExtAPI.DataModel.Project.Model
analysis = model.Analyses[0]
sol = analysis.Solution
mesh = model.Mesh

# resultats propis (no toquem els del script 2_)
R = {}


def _make_results():
    for c in list(sol.Children):
        try:
            if c.Name in ("MEDIA_deformacio", "MEDIA_vonmises"):
                c.Delete()
        except Exception:
            pass
    R["deformacio"] = sol.AddTotalDeformation()
    R["deformacio"].Name = "MEDIA_deformacio"
    R["vonmises"] = sol.AddEquivalentStress()
    R["vonmises"].Name = "MEDIA_vonmises"


step("crear resultats MEDIA_*", _make_results)

# ------------------------------- opcions de visualitzacio ----------------------------
def _view_opts():
    vo = Graphics.ViewOptions
    for attr in ("ShowLegend", "ShowRuler", "ShowTriad"):
        try:
            setattr(vo, attr, False)
        except Exception as e:
            log("   avis: %s no desactivat (%s)" % (attr, e))


step("amagar llegenda/regle/triedre", _view_opts)


def _def_scale():
    rp = Graphics.ViewOptions.ResultPreference
    try:
        rp.DeformationScaling = getattr(DeformationScaling, "True")  # "True" es paraula reservada a Py3
    except Exception:
        pass
    rp.DeformationScaleMultiplier = DEF_SCALE
    meta("escala_deformacio", DEF_SCALE)


if not step("escala de deformacio x%.0f" % DEF_SCALE, _def_scale):
    meta("escala_deformacio", "AUTO (no s'ha pogut fixar)")

SETTINGS = {}


def _img_settings():
    s = GraphicsImageExportSettings()
    s.CurrentGraphicsDisplay = False
    s.Resolution = GraphicsResolutionType.EnhancedResolution
    s.Capture = GraphicsCaptureType.ImageOnly
    s.Background = GraphicsBackgroundType.White
    s.Width = WIDTH
    s.Height = HEIGHT
    SETTINGS["img"] = s
    s2 = GraphicsImageExportSettings()
    s2.CurrentGraphicsDisplay = False
    s2.Resolution = GraphicsResolutionType.EnhancedResolution
    s2.Capture = GraphicsCaptureType.ImageAndLegend
    s2.Background = GraphicsBackgroundType.White
    s2.Width = WIDTH
    s2.Height = HEIGHT
    SETTINGS["legend"] = s2


if not step("settings d'export 1920x1080 fons blanc", _img_settings):
    log("   -> s'exportara amb la configuracio per defecte (fons de pantalla, mida de la finestra)")


def export_png(path, legend=False):
    s = SETTINGS.get("legend" if legend else "img")
    if s is not None:
        Graphics.ExportImage(path, GraphicsImageExportFormat.PNG, s)
    else:
        Graphics.ExportImage(path, GraphicsImageExportFormat.PNG)


# ------------------------------- camera ----------------------------------------------
CAM = {"mode": "vectors"}


def set_camera(theta_deg):
    """Orbita al voltant de l'eix del brac (Y global). El brac surt horitzontal a la imatge."""
    t = math.radians(theta_deg)
    d = (math.sin(t), TILT, math.cos(t))
    n = math.sqrt(d[0] ** 2 + d[1] ** 2 + d[2] ** 2)
    d = (d[0] / n, d[1] / n, d[2] / n)
    up = (d[2], 0.0, -d[0])            # Y x d : perpendicular a l'eix -> brac horitzontal
    nu = math.sqrt(up[0] ** 2 + up[2] ** 2)
    up = (up[0] / nu, 0.0, up[2] / nu)
    cam = Graphics.Camera
    cam.FocalPoint = Point(FOCAL_MM, "mm")
    cam.ViewVector = Vector3D(d[0], d[1], d[2])
    cam.UpVector = Vector3D(up[0], up[1], up[2])
    try:
        cam.SceneWidth = Quantity(SCENE_WIDTH_MM, "mm")
    except Exception:
        pass


def turntable(folder):
    path = os.path.join(OUT_DIR, folder)
    if not os.path.isdir(path):
        os.makedirs(path)
    ok = 0
    if CAM["mode"] == "rotate":
        Graphics.Camera.SetSpecificViewOrientation(ViewOrientationType.Front)
        Graphics.Camera.Rotate(90.0, CameraAxisType.ScreenZ)
        Graphics.Camera.Rotate(-20.0, CameraAxisType.ScreenX)
        Graphics.Camera.SetFit()
    for i in range(N_FRAMES):
        try:
            if CAM["mode"] == "vectors":
                set_camera(360.0 * i / N_FRAMES)
            elif i > 0:
                Graphics.Camera.Rotate(360.0 / N_FRAMES, CameraAxisType.GlobalY)
            export_png(os.path.join(path, "%04d.png" % i))
            ok += 1
        except Exception as e:
            log("   frame %d de %s fallat: %s" % (i, folder, e))
    log("   %s: %d/%d fotogrames" % (folder, ok, N_FRAMES))
    meta("frames_" + folder, ok)
    return ok


def _probe_camera():
    """Prova la camera per vectors amb 1 imatge; si falla, passa a Rotate."""
    mesh.Activate()
    probe = os.path.join(OUT_DIR, "_prova_camera.png")
    try:
        set_camera(0.0)
        export_png(probe)
        if not (os.path.exists(probe) and os.path.getsize(probe) > 0):
            raise Exception("la imatge de prova no s'ha creat")
    except Exception as e:
        log("   camera per vectors no funciona (%s) -> mode Rotate" % e)
        CAM["mode"] = "rotate"
    meta("metode_camera", CAM["mode"])


step("prova de camera", _probe_camera)

# ------------------------------- malles gruixudes (nomes malla) ----------------------
for h in MESH_ONLY_H:
    def _mesh_h(h=h):
        mesh.ElementSize = Quantity(h, "mm")
        mesh.GenerateMesh()
        meta("nodes_h%.2f" % h, mesh.Nodes)
        mesh.Activate()
        turntable("turn_h%.2f_malla" % h)
    step("turntable malla h=%.2f" % h, _mesh_h)

# ------------------------------- malla fina + resultats ------------------------------
def _fine():
    mesh.ElementSize = Quantity(FINE_H, "mm")
    mesh.GenerateMesh()
    meta("nodes_h%.2f" % FINE_H, mesh.Nodes)
    analysis.Solve(True)
    mesh.Activate()
    turntable("turn_h%.2f_malla" % FINE_H)


step("malla fina h=%.2f + resolucio" % FINE_H, _fine)

for key in ("deformacio", "vonmises"):
    def _res(key=key):
        res = R[key]
        try:
            sol.EvaluateAllResults()
        except Exception:
            pass
        res.Activate()
        try:
            unit = "mm" if key == "deformacio" else "MPa"
            meta("%s_min_%s" % (key, unit), res.Minimum.ConvertUnit(unit).Value)
            meta("%s_max_%s" % (key, unit), res.Maximum.ConvertUnit(unit).Value)
        except Exception as e:
            log("   min/max de %s no llegits (%s)" % (key, e))
        turntable("turn_h%.2f_%s" % (FINE_H, key))
        if CAM["mode"] == "vectors":
            set_camera(90.0)
        export_png(os.path.join(OUT_DIR, "llegenda_%s.png" % key), legend=True)
    step("turntable %s" % key, _res)

# ------------------------------- animacio nativa (opcional) --------------------------
def _anim():
    res = R["deformacio"]
    res.Activate()
    if CAM["mode"] == "vectors":
        set_camera(90.0)
    try:
        Graphics.ResultAnimationOptions.NumberOfFrames = 30
        Graphics.ResultAnimationOptions.Duration = Quantity(2.0, "s")
    except Exception as e:
        log("   opcions d'animacio no aplicades (%s)" % e)
    done = False
    for fmt, ext in (("MP4", "mp4"), ("AVI", "avi"), ("WMV", "wmv")):
        try:
            res.ExportAnimation(os.path.join(OUT_DIR, "animacio_deformacio." + ext),
                                getattr(GraphicsAnimationExportFormat, fmt))
            meta("animacio", "animacio_deformacio." + ext)
            done = True
            break
        except Exception as e:
            log("   animacio %s no exportada (%s)" % (fmt, e))
    if not done:
        raise Exception("cap format d'animacio ha funcionat (fes el pla B manual)")


step("animacio nativa de la deformacio", _anim)

log("FET. Comprova les carpetes turn_* i copia TOT OUT_DIR al USB.")
