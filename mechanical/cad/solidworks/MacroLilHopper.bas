' ======================================================================================
' Macro SolidWorks - Conjunt 4.1 "capa d'autonomia" Lil-Hopper (GENERADA per cad/solidworks/gen_macro.py: no l'editis a ma)
' Construeix cada peca amb ARBRE DE FUNCIONS: per a cada capa, un croquis amb nom ("Croquis <capa>") + una extrusio
' amb nom (<capa>), sobre el primer pla de referencia (Pla Alcat / Front Plane). Cotes als croquis si COTES = True.
' La crida FeatureExtrusion2 correspon a la signatura estandard de SolidWorks (23 arguments).
' US: Fitxer > Nou > Peca (buida) -> Eines > Macro > Executa -> LilHopper.swp -> si surt una llista, tria "main"
'     -> escriu 1 (coberta), 2 (placa inf.) o 3 (mast). Al final surt un missatge amb el volum i la Z: comprova que diu OK.
' Coordenades LOCALS (z >= 0). Al STEP d'acoblament: deck +5, underplate +8.5, mast -4.5 (mm) respecte de l'origen.
' L'avellanat DIN 7991 M3 dels 4 forats de subjeccio de la coberta es fa despres amb l'Assistent de forats.
' Nomes "main" es pot executar: la resta de procediments son Private i reben el document com a parametre.
' ======================================================================================
Option Explicit

' Cotes als croquis (diametres, amples, radis). Si en posar-les surten finestres o errors, posa False: la geometria no canvia.
Const COTES As Boolean = True
' True = sense gestor d'errors: VBA s'atura a la linia exacta que falla (per depurar).
Const DEPURA As Boolean = False
Const PREF_COTA_EN_CREAR As Long = 10   ' swInputDimValOnCreate: no demanar el valor en crear cada cota
Dim gPas As String

Sub main()
    Dim swApp As Object, p As Object
    Dim n As String, ok As Boolean, vExp As Double, zTop As Double, nom As String, oldDim As Boolean
    If Not DEPURA Then On Error GoTo Fallo
    gPas = "inici"
    Set swApp = Application.SldWorks
    Set p = swApp.ActiveDoc
    If p Is Nothing Then
        MsgBox "No hi ha cap document obert. Fes Fitxer > Nou > Peca i torna a executar la macro (procediment 'main')."
        Exit Sub
    End If
    If p.GetType <> 1 Then
        MsgBox "El document actiu no es una PECA. Fes Fitxer > Nou > Peca i torna a executar la macro."
        Exit Sub
    End If
    n = Trim(InputBox("Quina peca? 1 = coberta, 2 = placa inferior, 3 = mast LiDAR" & vbCrLf & "(fes servir una peca nova i buida per a cada una)", "Lil-Hopper 4.1", "2"))
    If n = "" Then Exit Sub
    oldDim = swApp.GetUserPreferenceToggle(PREF_COTA_EN_CREAR)
    swApp.SetUserPreferenceToggle PREF_COTA_EN_CREAR, False
    Select Case n
        Case "1": nom = "coberta": ok = BuildDeck(p): vExp = 17401.6: zTop = 7.800
        Case "2": nom = "placa inferior": ok = BuildUnderplate(p): vExp = 10590.0: zTop = 3.500
        Case "3": nom = "mast LiDAR": ok = BuildMast(p): vExp = 13326.7: zTop = 22.500
        Case Else
            MsgBox "Cal escriure 1, 2 o 3."
    End Select
    swApp.SetUserPreferenceToggle PREF_COTA_EN_CREAR, oldDim
    p.ClearSelection2 True
    p.EditRebuild3
    p.ViewZoomtofit2
    If ok Then Informe p, nom, vExp, zTop
    Exit Sub
Fallo:
    MsgBox "ERROR " & Err.Number & ": " & Err.Description & vbCrLf & "Pas: " & gPas & vbCrLf & _
           "Revisa el pas indicat i l'arbre de funcions. (Posa DEPURA = True per veure la linia exacta.)"
    On Error Resume Next
    swApp.SetUserPreferenceToggle PREF_COTA_EN_CREAR, oldDim
End Sub

' ---------- croquis ----------
Private Function SelectFrontPlane(p As Object) As Boolean
    ' el 1r RefPlane de l'arbre es el Pla Alcat a la plantilla estandard (independent de l'idioma)
    Dim f As Object
    Set f = p.FirstFeature
    Do While Not f Is Nothing
        If f.GetTypeName2 = "RefPlane" Then
            SelectFrontPlane = f.Select2(False, 0)
            Exit Function
        End If
        Set f = f.GetNextFeature
    Loop
End Function

Private Function BeginSketch(p As Object, ByVal capa As String) As Boolean
    gPas = capa & ": seleccionar el Pla Alcat"
    p.ClearSelection2 True
    If Not SelectFrontPlane(p) Then
        MsgBox "No trobo el Pla Alcat (primer pla de referencia de l'arbre). Capa: " & capa
        Exit Function
    End If
    gPas = capa & ": obrir el croquis"
    p.SketchManager.InsertSketch True
    If p.SketchManager.ActiveSketch Is Nothing Then
        MsgBox "No s'ha pogut obrir el croquis de la capa " & capa & "."
        Exit Function
    End If
    p.SketchManager.AddToDB = True   ' sense relacions ni enganxades automatiques mentre es dibuixa
    gPas = capa & ": dibuixar contorns"
    BeginSketch = True
End Function

Private Function LastSketch(p As Object) As Object
    ' l'ultim croquis de l'arbre = el que s'acaba de tancar (encara no absorbit per cap extrusio)
    Dim f As Object
    Set f = p.FirstFeature
    Do While Not f Is Nothing
        If f.GetTypeName2 = "ProfileFeature" Then Set LastSketch = f
        Set f = f.GetNextFeature
    Loop
End Function

' ---------- cotes (opcionals; no canvien la geometria: el valor es el que ja te) ----------
Private Sub DimOne(p As Object, s As Object, ByVal x As Double, ByVal y As Double)
    Dim d As Object
    If Not COTES Then Exit Sub
    If s Is Nothing Then Exit Sub
    p.ClearSelection2 True
    If s.Select4(False, Nothing) Then Set d = p.AddDimension2(x, y, 0#)
    p.ClearSelection2 True
End Sub

Private Sub DimPair(p As Object, a As Object, b As Object, ByVal x As Double, ByVal y As Double)
    ' distancia entre dues linies paral.leles
    Dim d As Object
    If Not COTES Then Exit Sub
    If a Is Nothing Or b Is Nothing Then Exit Sub
    p.ClearSelection2 True
    If a.Select4(False, Nothing) Then
        If b.Select4(True, Nothing) Then Set d = p.AddDimension2(x, y, 0#)
    End If
    p.ClearSelection2 True
End Sub

' ---------- contorns (metres, sobre el pla del croquis = XY del model) ----------
Private Sub Circ(p As Object, ByVal cx As Double, ByVal cy As Double, ByVal d As Double)
    Dim s As Object
    Set s = p.SketchManager.CreateCircle(cx, cy, 0#, cx + d / 2, cy, 0#)
    DimOne p, s, cx + 0.7 * d, cy + 0.7 * d
End Sub

Private Sub CRect(p As Object, ByVal cx As Double, ByVal cy As Double, ByVal w As Double, ByVal h As Double)
    ' 4 linies: inferior, dreta, superior, esquerra
    Dim x1 As Double, x2 As Double, y1 As Double, y2 As Double, lb As Object, lr As Object, lt As Object, ll As Object
    x1 = cx - w / 2: x2 = cx + w / 2: y1 = cy - h / 2: y2 = cy + h / 2
    Set lb = p.SketchManager.CreateLine(x1, y1, 0#, x2, y1, 0#)
    Set lr = p.SketchManager.CreateLine(x2, y1, 0#, x2, y2, 0#)
    Set lt = p.SketchManager.CreateLine(x2, y2, 0#, x1, y2, 0#)
    Set ll = p.SketchManager.CreateLine(x1, y2, 0#, x1, y1, 0#)
    DimOne p, lb, cx, y1 - 0.003
    DimOne p, lr, x2 + 0.003, cy
End Sub

Private Sub Hexa(p As Object, ByVal cx As Double, ByVal cy As Double, ByVal af As Double)
    ' hexagon de mida entre cares 'af', vertex cap a +x (com CadQuery polygon): vertexs (+-r, 0) i (+-r/2, +-af/2)
    Dim r As Double, hr As Double, ha As Double, e0 As Object, e1 As Object, e2 As Object, e3 As Object, e4 As Object, e5 As Object
    r = af / Sqr(3#): hr = r / 2: ha = af / 2
    Set e0 = p.SketchManager.CreateLine(cx + r, cy, 0#, cx + hr, cy + ha, 0#)
    Set e1 = p.SketchManager.CreateLine(cx + hr, cy + ha, 0#, cx - hr, cy + ha, 0#)
    Set e2 = p.SketchManager.CreateLine(cx - hr, cy + ha, 0#, cx - r, cy, 0#)
    Set e3 = p.SketchManager.CreateLine(cx - r, cy, 0#, cx - hr, cy - ha, 0#)
    Set e4 = p.SketchManager.CreateLine(cx - hr, cy - ha, 0#, cx + hr, cy - ha, 0#)
    Set e5 = p.SketchManager.CreateLine(cx + hr, cy - ha, 0#, cx + r, cy, 0#)
    DimPair p, e1, e4, cx + r + 0.003, cy     ' entre cares (costats horitzontals)
End Sub

Private Sub RoundRect(p As Object, ByVal cx As Double, ByVal cy As Double, ByVal w As Double, ByVal h As Double, ByVal r As Double)
    Dim hx As Double, hy As Double, lb As Object, lr As Object, lt As Object, ll As Object, a As Object
    hx = w / 2: hy = h / 2
    Set lb = p.SketchManager.CreateLine(cx - hx + r, cy - hy, 0#, cx + hx - r, cy - hy, 0#)
    Set a = p.SketchManager.CreateArc(cx + hx - r, cy - hy + r, 0#, cx + hx - r, cy - hy, 0#, cx + hx, cy - hy + r, 0#, 1)
    Set lr = p.SketchManager.CreateLine(cx + hx, cy - hy + r, 0#, cx + hx, cy + hy - r, 0#)
    Set a = p.SketchManager.CreateArc(cx + hx - r, cy + hy - r, 0#, cx + hx, cy + hy - r, 0#, cx + hx - r, cy + hy, 0#, 1)
    DimOne p, a, cx + hx + 0.004, cy + hy + 0.004    ' radi de cantonada
    Set lt = p.SketchManager.CreateLine(cx + hx - r, cy + hy, 0#, cx - hx + r, cy + hy, 0#)
    Set a = p.SketchManager.CreateArc(cx - hx + r, cy + hy - r, 0#, cx - hx + r, cy + hy, 0#, cx - hx, cy + hy - r, 0#, 1)
    Set ll = p.SketchManager.CreateLine(cx - hx, cy + hy - r, 0#, cx - hx, cy - hy + r, 0#)
    Set a = p.SketchManager.CreateArc(cx - hx + r, cy - hy + r, 0#, cx - hx, cy - hy + r, 0#, cx - hx + r, cy - hy, 0#, 1)
    DimPair p, ll, lr, cx, cy + hy + 0.006          ' ample total
    DimPair p, lb, lt, cx + hx + 0.006, cy          ' alt total
End Sub

' ---------- extrusio ----------
Private Function ExtrudeLayer(p As Object, ByVal nom As String, ByVal z0 As Double, ByVal depth As Double) As Boolean
    ' tanca el croquis, li posa nom, el selecciona i l'extrudeix 'depth' des de z0 (condicio inicial Desplacament si z0 > 0)
    Dim startCond As Long, startOff As Double, sk As Object, f As Object
    If z0 > 0.0000001 Then
        startCond = 3: startOff = z0
    Else
        startCond = 0: startOff = 0
    End If
    gPas = nom & ": tancar el croquis"
    p.SketchManager.AddToDB = False
    p.ClearSelection2 True
    p.SketchManager.InsertSketch True
    Set sk = LastSketch(p)
    If sk Is Nothing Then
        MsgBox "No trobo el croquis de la capa " & nom & " a l'arbre."
        Exit Function
    End If
    On Error Resume Next
    sk.Name = "Croquis " & nom
    On Error GoTo 0
    p.ClearSelection2 True
    sk.Select2 False, 0
    gPas = nom & ": extrusio"
    Set f = p.FeatureManager.FeatureExtrusion2(True, False, False, 0, 0, depth, 0.01, False, False, False, False, 1.74532925199433E-02, 1.74532925199433E-02, False, False, False, False, True, True, True, startCond, startOff, False)
    p.SelectionManager.EnableContourSelection = False
    If f Is Nothing Then
        MsgBox "Ha fallat l'extrusio '" & nom & "' (des de z = " & Format(z0 * 1000, "0.0") & " mm, " & Format(depth * 1000, "0.0") & " mm)." & vbCrLf & _
               "Probablement un contorn del croquis no es tanca. Envia una captura de l'arbre i del croquis."
        Exit Function
    End If
    On Error Resume Next
    f.Name = nom
    On Error GoTo 0
    ExtrudeLayer = True
End Function

' ---------- verificacio final ----------
Private Sub Informe(p As Object, ByVal nom As String, ByVal vExp As Double, ByVal zTop As Double)
    ' compara volum, Z i nombre de cossos amb els valors calculats amb CadQuery (calc/tests/test_sw_macro.py)
    Dim v As Double, nb As Long, zmin As Double, zmax As Double, mp As Object, b As Variant, bodies As Variant
    Dim ok As Boolean, msg As String
    v = -1: nb = -1: zmin = 999: zmax = -999
    On Error Resume Next
    Set mp = p.Extension.CreateMassProperty
    If Not mp Is Nothing Then v = mp.Volume * 1000000000#
    b = p.GetPartBox(True)
    If IsArray(b) Then
        zmin = 1000 * IIf(b(2) < b(5), b(2), b(5))
        zmax = 1000 * IIf(b(2) < b(5), b(5), b(2))
    End If
    bodies = p.GetBodies2(0, True)
    If IsArray(bodies) Then nb = UBound(bodies) - LBound(bodies) + 1
    On Error GoTo 0
    ok = (v > 0) And (Abs(v - vExp) <= 0.005 * vExp) And (Abs(zmin) < 0.05) And (Abs(zmax - zTop) < 0.05) And (nb = 1)
    msg = "Peca: " & nom & vbCrLf & _
          "Volum: " & Format(v, "0") & " mm3 (esperat " & Format(vExp, "0") & ")" & vbCrLf & _
          "Z: " & Format(zmin, "0.00") & " -> " & Format(zmax, "0.00") & " mm (esperat 0 -> " & Format(zTop, "0.00") & ")" & vbCrLf & _
          "Cossos solids: " & nb & " (esperat 1)" & vbCrLf & vbCrLf
    If ok Then
        msg = msg & "OK: coincideix amb el model CadQuery."
    ElseIf zmax < 0.05 And zmin < -0.05 Then
        msg = msg & "PECA INVERTIDA EN Z (el desplacament ha anat cap avall). Envia captura."
    ElseIf v < 0 Then
        msg = msg & "No he pogut mesurar: comprova-ho a Eines > Avalua > Propietats fisiques."
    Else
        msg = msg & "NO COINCIDEIX. Envia captura d'aquest missatge i de l'arbre."
    End If
    MsgBox msg, , "Lil-Hopper 4.1 - verificacio"
End Sub

' ---------- deck (coberta) ----------
Private Function BuildDeck(p As Object) As Boolean
    ' Capa: Espiga (z 0 -> 3.3 mm)
    If Not BeginSketch(p, "Espiga") Then Exit Function
    CRect p, 0.000000, 0.000000, 0.023200, 0.023200
    CRect p, 0.000000, 0.000000, 0.017000, 0.017000
    If Not ExtrudeLayer(p, "Espiga", 0.000000, 0.003300) Then Exit Function
    ' Capa: Base coberta (z 3.3 -> 5.8 mm)
    If Not BeginSketch(p, "Base coberta") Then Exit Function
    RoundRect p, 0.000000, 0.000000, 0.076000, 0.104000, 0.014000
    CRect p, 0.000000, 0.025000, 0.032000, 0.014000
    CRect p, 0.000000, -0.025000, 0.032000, 0.014000
    CRect p, 0.000000, 0.000000, 0.017000, 0.017000
    Circ p, 0.014000, 0.038000, 0.003200
    Circ p, -0.014000, 0.038000, 0.003200
    Circ p, 0.014000, -0.038000, 0.003200
    Circ p, -0.014000, -0.038000, 0.003200
    Hexa p, 0.031000, 0.032000, 0.005700
    Hexa p, -0.031000, 0.032000, 0.005700
    Hexa p, 0.031000, -0.032000, 0.005700
    Hexa p, -0.031000, -0.032000, 0.005700
    If Not ExtrudeLayer(p, "Base coberta", 0.003300, 0.002500) Then Exit Function
    ' Capa: Bosses mast (z 5.8 -> 7.8 mm)
    If Not BeginSketch(p, "Bosses mast") Then Exit Function
    Circ p, 0.031000, 0.032000, 0.010000
    Circ p, 0.031000, 0.032000, 0.003200
    Circ p, -0.031000, 0.032000, 0.010000
    Circ p, -0.031000, 0.032000, 0.003200
    Circ p, 0.031000, -0.032000, 0.010000
    Circ p, 0.031000, -0.032000, 0.003200
    Circ p, -0.031000, -0.032000, 0.010000
    Circ p, -0.031000, -0.032000, 0.003200
    If Not ExtrudeLayer(p, "Bosses mast", 0.005800, 0.002000) Then Exit Function
    BuildDeck = True
End Function

' ---------- underplate (placa inferior) ----------
Private Function BuildUnderplate(p As Object) As Boolean
    ' Capa: Nous M3 (z 0 -> 2.5 mm)
    If Not BeginSketch(p, "Nous M3") Then Exit Function
    RoundRect p, 0.000000, 0.000000, 0.044000, 0.100000, 0.006000
    CRect p, 0.000000, 0.000000, 0.017000, 0.017000
    CRect p, 0.000000, 0.021000, 0.026000, 0.018000
    CRect p, 0.000000, -0.021000, 0.026000, 0.018000
    CRect p, 0.018000, 0.020000, 0.001800, 0.004000
    CRect p, 0.018000, -0.020000, 0.001800, 0.004000
    CRect p, -0.018000, 0.020000, 0.001800, 0.004000
    CRect p, -0.018000, -0.020000, 0.001800, 0.004000
    Hexa p, 0.014000, 0.038000, 0.005700
    Hexa p, -0.014000, 0.038000, 0.005700
    Hexa p, 0.014000, -0.038000, 0.005700
    Hexa p, -0.014000, -0.038000, 0.005700
    If Not ExtrudeLayer(p, "Nous M3", 0.000000, 0.002500) Then Exit Function
    ' Capa: Forats M3 (z 2.5 -> 3.5 mm)
    If Not BeginSketch(p, "Forats M3") Then Exit Function
    RoundRect p, 0.000000, 0.000000, 0.044000, 0.100000, 0.006000
    CRect p, 0.000000, 0.000000, 0.017000, 0.017000
    CRect p, 0.000000, 0.021000, 0.026000, 0.018000
    CRect p, 0.000000, -0.021000, 0.026000, 0.018000
    CRect p, 0.018000, 0.020000, 0.001800, 0.004000
    CRect p, 0.018000, -0.020000, 0.001800, 0.004000
    CRect p, -0.018000, 0.020000, 0.001800, 0.004000
    CRect p, -0.018000, -0.020000, 0.001800, 0.004000
    Circ p, 0.014000, 0.038000, 0.003200
    Circ p, -0.014000, 0.038000, 0.003200
    Circ p, 0.014000, -0.038000, 0.003200
    Circ p, -0.014000, -0.038000, 0.003200
    If Not ExtrudeLayer(p, "Forats M3", 0.002500, 0.001000) Then Exit Function
    BuildUnderplate = True
End Function

' ---------- mast (mast LiDAR) ----------
Private Function BuildMast(p As Object) As Boolean
    ' Capa: Columnes (z 0 -> 20 mm)
    If Not BeginSketch(p, "Columnes") Then Exit Function
    Circ p, 0.031000, 0.032000, 0.007000
    Circ p, 0.031000, 0.032000, 0.003200
    Circ p, -0.031000, 0.032000, 0.007000
    Circ p, -0.031000, 0.032000, 0.003200
    Circ p, 0.031000, -0.032000, 0.007000
    Circ p, 0.031000, -0.032000, 0.003200
    Circ p, -0.031000, -0.032000, 0.007000
    Circ p, -0.031000, -0.032000, 0.003200
    If Not ExtrudeLayer(p, "Columnes", 0.000000, 0.020000) Then Exit Function
    ' Capa: Placa LD19 (z 20 -> 22.5 mm)
    If Not BeginSketch(p, "Placa LD19") Then Exit Function
    RoundRect p, 0.000000, 0.000000, 0.072000, 0.076000, 0.004000
    Circ p, 0.031000, 0.032000, 0.003200
    Circ p, -0.031000, 0.032000, 0.003200
    Circ p, 0.031000, -0.032000, 0.003200
    Circ p, -0.031000, -0.032000, 0.003200
    Circ p, -0.023400, 0.021280, 0.002400
    Circ p, 0.023400, 0.021280, 0.002400
    Circ p, 0.000000, -0.010640, 0.002400
    CRect p, 0.000000, 0.009500, 0.032000, 0.033000
    If Not ExtrudeLayer(p, "Placa LD19", 0.020000, 0.002500) Then Exit Function
    BuildMast = True
End Function
