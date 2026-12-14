# -*- coding: utf-8 -*-
# =====================================================================================
# ATLAS - Lil-Hopper - Tasca 4.2 - Ansys Mechanical 2025 R1 (Automation > Scripting)
# Static Structural del brac de CF: material, encastament, forca d'empenta, 3 malles
# (convergencia), resolucio, resultats (Von Mises, deformacio total, sigma_y en un path),
# reaccions de control, imatges i export a CSV/TXT.
#
# Compatible IronPython 2.7 (motor de scripting de Mechanical): sense f-strings.
# Us: Mechanical obert amb el brac importat -> Automation > Scripting > enganxar -> Run.
#     (El journal 1_workbench_setup.wbjn ja ho fa sol; aquest fitxer es el pla B1.)
# Seleccio de cares: 1) Named Selections "FIX"/"LOAD" si existeixen; 2) si no, per geometria
#   FIX  = cara plana a l'extrem de y minima (y=-62.5 mm, unio amb el frame)
#   LOAD = cares cilindriques del forat central del seient del motor (D7.5 a y=+62.5 mm)
# Si no troba exactament el que espera, s'atura amb un missatge clar.
# =====================================================================================
import os
import datetime

# ------------------------------- parametres (veure LEDGER.md) ------------------------
MATERIAL = "CF_3K_T300"        # creat pel journal (Engineering Data). Si no hi es -> error clar
F_DISSENY_N = 3.567            # = FS(2.0) x F100 (1.784 N). Font: calc/results/analytic.json
MALLES_MM = [2.5, 1.5, 1.0]    # estudi de convergencia (de gruixuda a fina)
PATH_Y_MM = (-62.0, 50.0)      # path de mostreig al llarg de l'eix (y), a x=0
try:
    OUT_DIR                     # definit pel journal si s'executa des de Workbench
except NameError:
    OUT_DIR = os.path.join(os.environ.get("USERPROFILE", "C:\\"), "Documents", "ATLAS_resultats")
if not os.path.isdir(OUT_DIR):
    os.makedirs(OUT_DIR)

LOG = []


def log(msg):
    line = "[%s] %s" % (datetime.datetime.now().strftime("%H:%M:%S"), msg)
    LOG.append(line)
    print(line)


def fail(msg):
    log("ERROR: " + msg)
    _write_log()
    raise Exception("ATLAS script aturat: " + msg)


def _write_log():
    f = open(os.path.join(OUT_DIR, "log.txt"), "w")
    f.write("\n".join(LOG))
    f.close()


def qval(q, unit):
    """Quantity -> float en la unitat demanada (si la conversio falla, retorna valor i unitat crus)."""
    try:
        return q.ConvertUnit(unit).Value, unit
    except Exception:
        return q.Value, str(q.Unit)


# ------------------------------- model -----------------------------------------------
model = ExtAPI.DataModel.Project.Model
if model.Analyses.Count == 0:
    fail("no hi ha cap analisi. Crea un sistema Static Structural (o executa el journal).")
analysis = model.Analyses[0]
bodies = model.Geometry.GetChildren(DataModelObjectCategory.Body, True)
if len(bodies) != 1:
    fail("s'esperava 1 solid i n'hi ha %d (importa nomes inputs/brac.STEP)." % len(bodies))
body = bodies[0]

# material
try:
    body.Material = MATERIAL
    log("Material assignat: %s" % body.Material)
except Exception as e:
    fail("no s'ha pogut assignar el material '%s' (%s). Crea'l a Engineering Data (veure GUIA)." % (MATERIAL, e))
if str(body.Material) != MATERIAL:
    fail("material '%s' no existeix a Engineering Data (assignat: %s)." % (MATERIAL, body.Material))

# ------------------------------- geometria: unitats i seleccio -----------------------
geo = body.GetGeoBody()
faces = list(geo.Faces)
cents = [list(f.Centroid) for f in faces]
span_y = max(c[1] for c in cents) - min(c[1] for c in cents)
# brac real: ~150 mm. Si span < 1 -> coordenades en m; si > 1 -> mm
S = 0.001 if span_y < 1.0 else 1.0
log("Cares: %d - extensio en y = %.4f (unitat interna %s)" % (len(faces), span_y, "m" if S == 0.001 else "mm"))
if not (0.12 < span_y / (S * 1000.0) < 0.18):
    fail("el solid no sembla el brac (llargada %.1f mm, s'esperaven ~150 mm)." % (span_y / S))


def is_type(f, name):
    return name in str(f.SurfaceType)


def ns_by_name(name):
    if model.NamedSelections is None:
        return None
    for n in model.NamedSelections.Children:
        if n.Name.upper() == name:
            return n
    return None


def make_ns(name, face_list):
    sel = ExtAPI.SelectionManager.CreateSelectionInfo(SelectionTypeEnum.GeometryEntities)
    sel.Ids = [f.Id for f in face_list]
    ns = model.AddNamedSelection()
    ns.Name = name
    ns.Location = sel
    return ns


ns_fix = ns_by_name("FIX")
if ns_fix is None:
    ymin = min(c[1] for c in cents)
    fix_faces = [f for f, c in zip(faces, cents) if is_type(f, "Plane") and abs(c[1] - ymin) < 0.5 * S]
    if len(fix_faces) != 1:
        fail("FIX: s'esperava 1 cara plana a y=min, trobades %d. Crea la Named Selection 'FIX' a ma." % len(fix_faces))
    ns_fix = make_ns("FIX", fix_faces)
    log("FIX creada per geometria (cara a y = %.2f mm, area %.1f mm2)"
        % (ymin / S, fix_faces[0].Area / (S * S)))

ns_load = ns_by_name("LOAD")
if ns_load is None:
    load_faces = [f for f, c in zip(faces, cents)
                  if is_type(f, "Cylinder") and abs(c[0]) < 0.5 * S and c[1] > 40.0 * S
                  and f.Area / (S * S) < 130.0]
    if len(load_faces) not in (1, 2):
        fail("LOAD: s'esperaven 1-2 cares cilindriques del forat del motor, trobades %d. "
             "Crea la Named Selection 'LOAD' a ma (cara/es interiors del forat central del seient)." % len(load_faces))
    ns_load = make_ns("LOAD", load_faces)
    yl = sum(f.Centroid[1] for f in load_faces) / len(load_faces) / S
    log("LOAD creada per geometria (%d cares, centre a y = %.2f mm)" % (len(load_faces), yl))

# ------------------------------- condicions de contorn -------------------------------
for c in list(analysis.Children):
    if c.GetType().Name in ("FixedSupport", "Force"):
        c.Delete()
fixed = analysis.AddFixedSupport()
fixed.Location = ns_fix
force = analysis.AddForce()
force.Location = ns_load
force.DefineBy = LoadDefineBy.Components
try:
    force.ZComponent.Output.DiscreteValues = [Quantity(F_DISSENY_N, "N")]
except Exception:
    force.ZComponent.Output.DiscreteValues = [Quantity(0.0, "N"), Quantity(F_DISSENY_N, "N")]
log("Encastament a FIX; forca Fz = +%.3f N (empenta, cap amunt) a LOAD" % F_DISSENY_N)

# ------------------------------- resultats -------------------------------------------
sol = analysis.Solution
for c in list(sol.Children):
    try:
        c.Delete()
    except Exception:
        pass
r_eqv = sol.AddEquivalentStress()
r_tot = sol.AddTotalDeformation()
r_uz = sol.AddDirectionalDeformation()
r_uz.NormalOrientation = NormalOrientationType.ZAxis

# path al llarg de l'eix del brac, a la cara inferior (z=0, fibra a traccio) i x=0
r_sy = None
r_eqv_path = None
try:
    cg = model.AddConstructionGeometry()
    path = cg.AddPath()
    path.Name = "PATH_EIX_Z0"
    path.StartXCoordinate = Quantity(0.0, "mm")
    path.StartYCoordinate = Quantity(PATH_Y_MM[0], "mm")
    path.StartZCoordinate = Quantity(0.0, "mm")
    path.EndXCoordinate = Quantity(0.0, "mm")
    path.EndYCoordinate = Quantity(PATH_Y_MM[1], "mm")
    path.EndZCoordinate = Quantity(0.0, "mm")
    path.NumberOfSamplingPoints = 113
    r_sy = sol.AddNormalStress()
    r_sy.NormalOrientation = NormalOrientationType.YAxis
    r_sy.ScopingMethod = GeometryDefineByType.Path
    r_sy.Location = path
    r_sy.Name = "SigmaY_path"
    r_eqv_path = sol.AddEquivalentStress()
    r_eqv_path.ScopingMethod = GeometryDefineByType.Path
    r_eqv_path.Location = path
    r_eqv_path.Name = "VonMises_path"
    log("Path creat (x=0, z=0, y de %.1f a %.1f mm)" % PATH_Y_MM)
except Exception as e:
    log("AVIS: no s'ha pogut crear el path (%s). Es continua sense." % e)

r_react = None
r_mom = None
try:
    r_react = sol.AddForceReaction()
    r_react.BoundaryConditionSelection = fixed
    r_mom = sol.AddMomentReaction()
    r_mom.BoundaryConditionSelection = fixed
except Exception as e:
    log("AVIS: sense sondes de reaccio (%s)" % e)

# ------------------------------- bucle de convergencia -------------------------------
mesh = model.Mesh
try:
    mesh.ElementOrder = ElementOrder.Quadratic
except Exception:
    pass

rows = []
header = ["h_mm", "nodes", "elements", "vm_max_MPa", "def_total_max_mm", "uz_max_mm",
          "Fz_reaccio_N", "M_reaccio_Nmm", "temps_s"]
for h in MALLES_MM:
    t0 = datetime.datetime.now()
    mesh.ElementSize = Quantity(h, "mm")
    mesh.GenerateMesh()
    n_nodes, n_el = mesh.Nodes, mesh.Elements
    log("Malla h=%.2f mm -> %d nodes, %d elements. Resolent..." % (h, n_nodes, n_el))
    analysis.Solve(True)
    if str(sol.Status) != "Done" and "Done" not in str(sol.ObjectState):
        log("AVIS: estat de la solucio = %s / %s" % (sol.Status, sol.ObjectState))
    vm, _ = qval(r_eqv.Maximum, "MPa")
    dt, _ = qval(r_tot.Maximum, "mm")
    uz, _ = qval(r_uz.Maximum, "mm")
    fz, mr = "", ""
    try:
        fz = qval(r_react.ZAxis, "N")[0]
        mr = qval(r_mom.Total, "N mm")[0]
    except Exception:
        pass
    dt_s = (datetime.datetime.now() - t0).total_seconds()
    rows.append([h, n_nodes, n_el, vm, dt, uz, fz, mr, dt_s])
    log("   VM max = %.3f MPa - def. total max = %.5f mm - Fz reaccio = %s N - M = %s N-mm"
        % (vm, dt, fz, mr))
    for res, nom in ((r_sy, "sigmaY_path"), (r_eqv_path, "vonmises_path")):
        if res is not None:
            try:
                res.ExportToTextFile(os.path.join(OUT_DIR, "%s_h%.2f.txt" % (nom, h)))
            except Exception as e:
                log("AVIS: export %s fallit (%s)" % (nom, e))
    # imatges (nomes per a la malla mes fina, pero s'actualitzen a cada pas)
    try:
        for res, nom in ((r_eqv, "vonmises"), (r_tot, "deformacio_total")):
            res.Activate()
            Graphics.Camera.SetFit()
            Graphics.ExportImage(os.path.join(OUT_DIR, "%s_h%.2f.png" % (nom, h)), GraphicsImageExportFormat.PNG)
        mesh.Activate()
        Graphics.ExportImage(os.path.join(OUT_DIR, "malla_h%.2f.png" % h), GraphicsImageExportFormat.PNG)
    except Exception as e:
        log("AVIS: imatges no exportades (%s)" % e)

# ------------------------------- sortida ---------------------------------------------
f = open(os.path.join(OUT_DIR, "convergencia.csv"), "w")
f.write(",".join(header) + "\n")
for r in rows:
    f.write(",".join([str(x) for x in r]) + "\n")
f.close()

log("RESUM (F = %.3f N, material %s)" % (F_DISSENY_N, MATERIAL))
for r in rows:
    log("  h=%.2f  nodes=%d  VMmax=%.3f MPa  def=%.5f mm" % (r[0], r[1], r[3], r[4]))
if len(rows) >= 2:
    d_def = abs(rows[-1][4] - rows[-2][4]) / max(abs(rows[-1][4]), 1e-30) * 100
    d_vm = abs(rows[-1][3] - rows[-2][3]) / max(abs(rows[-1][3]), 1e-30) * 100
    log("  Canvi entre les 2 malles mes fines: deformacio %.2f %% - VM maxim %.2f %%" % (d_def, d_vm))
    log("  (Si el VM maxim no convergeix pero la deformacio si -> singularitat a l'encastament: es esperat)")
log("Fitxers desats a: " + OUT_DIR)
_write_log()
