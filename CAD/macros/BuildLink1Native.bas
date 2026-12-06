Attribute VB_Name = "BuildLink1Native"
' BuildLink1Native - SolidWorks VBA macro: builds link1_waist (rev C) as a
' native part, without the STEP import that SolidWorks 2026 misreads
' (filled clamp-ring bore, pocket void imported as a second body).
'
' Geometry: CAD/SOLIDWORKS_REBUILD_revC.md section 3 (mm, global zero pose,
' part origin = robot base origin, model Z = robot vertical axis). The same
' solid is built from boss extrusions, each MID-PLANE from an offset
' reference plane (so no extrude direction can go the wrong way) and each
' from ONE closed contour (nested profiles failed on SOLIDWORKS 2026):
'   1. turntable          circle r 88,                       z 62 -> 80
'   2. pedestal walls     four rectangles around the pocket
'                         (-50..-40 | 40..50) x (5..105), (-40..40) x (5..15 | 95..105),
'                                                            z 80 -> 200
'   3. pedestal top       rect (-50,5)-(50,105),              z 200 -> 222
'      (2 + 3 = pedestal with the pocket cut; the pocket stays a closed void)
'   4. column             two half-annuli r 60 / r 50,       z 80 -> 210
'   5. clamp ring         two half-annuli r 88 / r 78 about the J2 axis
'                         (0, y, 300),                        y 5 -> 40
' Sketch points are converted from model to sketch coordinates with the
' sketch's own transform, so plane orientation conventions do not matter.
' After each feature the cumulative volume is checked against the Open
' CASCADE reference; at the end mass and CoM are checked (4.4393 kg,
' CoM (0, 22.91, 148.83) mm) and the part is saved as
' <output folder>\link1_waist.SLDPRT. Then run RebuildRevC to add CS_LINK
' and export the row.
'
' Run instructions: CAD/macros/README.md.

Option Explicit

Private Const PART_NAME As String = "link1_waist.SLDPRT"
Private Const MAT_DB As String = "SOLIDWORKS Materials"
Private Const MAT_NAME As String = "6061-T6 (SS)"
Private Const MM As Double = 0.001
Private Const TOL_CM3 As Double = 0.5

' API enum values (SolidWorks constant type library, referenced by default)
Private Const END_MIDPLANE As Long = swEndCondMidPlane
Private Const REFPLANE_DISTANCE As Long = swRefPlaneReferenceConstraint_Distance
Private Const REFPLANE_FLIP As Long = swRefPlaneReferenceConstraint_OptionFlip

Private swApp As Object
Private swModel As Object
Private mathUtil As Object
Private report As String

Sub main()
    Dim outDir As String, partPath As String, tmpl As String
    Dim planeZ As Object, planeY As Object, ok As Boolean
    Dim mass As Double, com As Variant, msg As String

    Set swApp = Application.SldWorks
    Set mathUtil = swApp.GetMathUtility

    outDir = Trim(InputBox("Output folder for " & PART_NAME & ":", "BuildLink1Native", DefaultOutDir()))
    If outDir = "" Then Exit Sub
    If Right(outDir, 1) = "\" Then outDir = Left(outDir, Len(outDir) - 1)
    EnsureFolder outDir
    partPath = outDir & "\" & PART_NAME

    If Dir(partPath) <> "" Then
        If MsgBox(partPath & " exists. Replace it with the native part?", _
                  vbYesNo + vbQuestion, "BuildLink1Native") <> vbYes Then Exit Sub
        If Not swApp.GetOpenDocumentByName(partPath) Is Nothing Then swApp.CloseDoc PART_NAME
        On Error Resume Next
        Kill partPath
        On Error GoTo 0
        If Dir(partPath) <> "" Then
            MsgBox "Could not delete " & partPath & ". Close it in SolidWorks and run again.", vbCritical
            Exit Sub
        End If
    End If

    tmpl = swApp.GetUserPreferenceStringValue(swDefaultTemplatePart)
    Set swModel = swApp.NewDocument(tmpl, 0, 0, 0)
    If swModel Is Nothing Then
        MsgBox "Could not create a new part from the default template:" & vbCrLf & tmpl & vbCrLf & _
               "Set Tools > Options > Default Templates > Parts.", vbCritical
        Exit Sub
    End If

    Set planeZ = BasePlane("Z")   ' Front Plane (normal +Z)
    Set planeY = BasePlane("Y")   ' Top Plane (normal +Y)
    If planeZ Is Nothing Or planeY Is Nothing Then
        MsgBox "Could not find the Front/Top planes of the new part.", vbCritical: Exit Sub
    End If

    swModel.SketchManager.AddToDB = True
    ok = True
    ' Every extrusion uses ONE closed contour (no nested profiles): on
    ' SOLIDWORKS 2026 the two-rectangle pedestal profile failed to extrude.
    ' Rectangles are drawn as four lines, rings as two half-annuli.
    ' 1. turntable, z 62..80
    If ok Then ok = ZBoss("1 turntable", planeZ, 71, 18, Array("C", 0, 0, 88), 437.91)
    ' 2. pedestal walls around the pocket, z 80..200 (four walls)
    If ok Then ok = ZBoss("2a wall -X", planeZ, 140, 120, Array("R", -50, 5, -40, 105), 557.91)
    If ok Then ok = ZBoss("2b wall +X", planeZ, 140, 120, Array("R", 40, 5, 50, 105), 677.91)
    If ok Then ok = ZBoss("2c wall front", planeZ, 140, 120, Array("R", -40, 5, 40, 15), 773.91)
    If ok Then ok = ZBoss("2d wall back", planeZ, 140, 120, Array("R", -40, 95, 40, 105), 869.91)
    ' 3. pedestal top, z 200..222 (closes the pocket)
    If ok Then ok = ZBoss("3 pedestal top", planeZ, 211, 22, Array("R", -50, 5, 50, 105), 1089.91)
    ' 4. column tube r 60/50, z 80..210, as two half-annuli (y >= 0, y <= 0)
    If ok Then ok = ZBoss("4a column +Y half", planeZ, 145, 130, Array("H", 60, 50, 1), -1)
    If ok Then ok = ZBoss("4b column -Y half", planeZ, 145, 130, Array("H", 60, 50, -1), 1480.88)
    ' 5. clamp ring r 88/78 about the J2 axis (0, y, 300), y 5..40, two halves
    If ok Then ok = YRing("5a clamp ring upper", planeY, 22.5, 35, 300, 88, 78, 1, -1)
    If ok Then ok = YRing("5b clamp ring lower", planeY, 22.5, 35, 300, 88, 78, -1, 1644.17)
    swModel.SketchManager.AddToDB = False
    If Not ok Then
        MsgBox "Stopped: a feature did not come out as expected." & vbCrLf & vbCrLf & report, vbCritical
        Exit Sub
    End If

    ' Material and final check
    swModel.SetMaterialPropertyName2 swModel.ConfigurationManager.ActiveConfiguration.Name, MAT_DB, MAT_NAME
    swModel.ForceRebuild3 False
    With swModel.Extension.CreateMassProperty2
        .UseSystemUnits = True
        mass = .Mass
        com = .CenterOfMass
    End With
    report = report & vbCrLf & "Mass " & Format(mass, "0.0000") & " kg (4.4393 expected); CoM (" & _
             Format(com(0) / MM, "0.00") & ", " & Format(com(1) / MM, "0.00") & ", " & _
             Format(com(2) / MM, "0.00") & ") mm, expected (0, 22.91, 148.83)"
    ok = Abs(mass - 4.4393) < 0.002 And Abs(com(0) / MM) < 0.05 And _
         Abs(com(1) / MM - 22.91) < 0.05 And Abs(com(2) / MM - 148.83) < 0.05
    If Not ok Then
        report = report & vbCrLf & "Material: check that it is " & MAT_NAME & " (2700 kg/m^3)."
    End If

    ' Save: judge by the file on disk (SaveAs can return False in SW 2026).
    Dim lErr As Long, lWarn As Long
    swModel.Extension.SaveAs partPath, swSaveAsCurrentVersion, _
        swSaveAsOptions_Silent, Nothing, lErr, lWarn
    If Dir(partPath) = "" Then
        report = report & vbCrLf & "NOT saved (errors " & lErr & ", warnings " & lWarn & _
                 "). Use File > Save As " & partPath
        ok = False
    Else
        report = report & vbCrLf & "Saved " & partPath
    End If

    msg = IIf(ok, "link1_waist built and checked.", "link1_waist built, but check the lines below.") & _
          vbCrLf & vbCrLf & report & vbCrLf & vbCrLf & _
          "Next: run RebuildRevC (it opens this part, adds CS_LINK and exports the row)."
    MsgBox msg, IIf(ok, vbInformation, vbExclamation), "BuildLink1Native"
End Sub

' Boss along Z: sketch on a plane parallel to the Front Plane at zMid (mm),
' mid-plane extrusion of depth (mm). shapes: "C", xc, yc, r | "R", x1, y1, x2, y2.
Private Function ZBoss(ByVal tag As String, base As Object, ByVal zMid As Double, _
                       ByVal depth As Double, shapes As Variant, ByVal volRef As Double) As Boolean
    Dim pl As Object, i As Integer, p1 As Variant, ro As Double, ri As Double, sd As Double
    Set pl = OffsetPlane(base, zMid, 2)
    If pl Is Nothing Then report = report & vbCrLf & tag & ": reference plane failed": Exit Function
    If Not OpenSketch(pl) Then report = report & vbCrLf & tag & ": sketch failed": Exit Function
    i = LBound(shapes)
    Do While i <= UBound(shapes)
        Select Case shapes(i)
        Case "C"                                  ' circle xc, yc, r
            p1 = ToSketch(shapes(i + 1), shapes(i + 2), zMid)
            swModel.SketchManager.CreateCircleByRadius p1(0), p1(1), 0#, shapes(i + 3) * MM
            i = i + 4
        Case "R"                                  ' rectangle x1, y1, x2, y2 as 4 lines
            LineM shapes(i + 1), shapes(i + 2), zMid, shapes(i + 3), shapes(i + 2), zMid
            LineM shapes(i + 3), shapes(i + 2), zMid, shapes(i + 3), shapes(i + 4), zMid
            LineM shapes(i + 3), shapes(i + 4), zMid, shapes(i + 1), shapes(i + 4), zMid
            LineM shapes(i + 1), shapes(i + 4), zMid, shapes(i + 1), shapes(i + 2), zMid
            i = i + 5
        Case "H"                                  ' half annulus ro, ri, side (+1: y >= 0)
            ro = shapes(i + 1): ri = shapes(i + 2): sd = shapes(i + 3)
            ArcM ro, 0, zMid, -ro, 0, zMid, 0, sd * ro, zMid
            LineM -ro, 0, zMid, -ri, 0, zMid
            ArcM -ri, 0, zMid, ri, 0, zMid, 0, sd * ri, zMid
            LineM ri, 0, zMid, ro, 0, zMid
            i = i + 4
        End Select
    Loop
    ZBoss = ExtrudeMid(tag, depth, volRef)
End Function

' Half of a tube along Y about the axis (0, y, zAxis): half-annulus ro/ri on a
' plane parallel to the Top Plane at yMid (side +1: z >= zAxis), mid-plane
' extrusion of depth.
Private Function YRing(ByVal tag As String, base As Object, ByVal yMid As Double, ByVal depth As Double, _
                       ByVal zAxis As Double, ByVal ro As Double, ByVal ri As Double, _
                       ByVal sd As Double, ByVal volRef As Double) As Boolean
    Dim pl As Object
    Set pl = OffsetPlane(base, yMid, 1)
    If pl Is Nothing Then report = report & vbCrLf & tag & ": reference plane failed": Exit Function
    If Not OpenSketch(pl) Then report = report & vbCrLf & tag & ": sketch failed": Exit Function
    ArcM ro, yMid, zAxis, -ro, yMid, zAxis, 0, yMid, zAxis + sd * ro
    LineM -ro, yMid, zAxis, -ri, yMid, zAxis
    ArcM -ri, yMid, zAxis, ri, yMid, zAxis, 0, yMid, zAxis + sd * ri
    LineM ri, yMid, zAxis, ro, yMid, zAxis
    YRing = ExtrudeMid(tag, depth, volRef)
End Function

' Sketch line between two model points (mm).
Private Sub LineM(ByVal x1 As Double, ByVal y1 As Double, ByVal z1 As Double, _
                  ByVal x2 As Double, ByVal y2 As Double, ByVal z2 As Double)
    Dim a As Variant, b As Variant
    a = ToSketchXYZ(x1, y1, z1): b = ToSketchXYZ(x2, y2, z2)
    swModel.SketchManager.CreateLine a(0), a(1), 0#, b(0), b(1), 0#
End Sub

' Sketch arc through start, end and a point on the arc (model points, mm).
' Three points fix the arc whatever the sketch orientation.
Private Sub ArcM(ByVal x1 As Double, ByVal y1 As Double, ByVal z1 As Double, _
                 ByVal x2 As Double, ByVal y2 As Double, ByVal z2 As Double, _
                 ByVal x3 As Double, ByVal y3 As Double, ByVal z3 As Double)
    Dim a As Variant, b As Variant, c As Variant
    a = ToSketchXYZ(x1, y1, z1): b = ToSketchXYZ(x2, y2, z2): c = ToSketchXYZ(x3, y3, z3)
    swModel.SketchManager.Create3PointArc a(0), a(1), 0#, b(0), b(1), 0#, c(0), c(1), 0#
End Sub

Private Function OpenSketch(pl As Object) As Boolean
    swModel.ClearSelection2 True
    If Not pl.Select2(False, 0) Then Exit Function
    swModel.SketchManager.InsertSketch True
    OpenSketch = Not swModel.SketchManager.ActiveSketch Is Nothing
End Function

Private Function ExtrudeMid(ByVal tag As String, ByVal depth As Double, ByVal volRef As Double) As Boolean
    Dim skFeat As Object, f As Object, v As Double
    swModel.SketchManager.InsertSketch True      ' close the sketch
    Set skFeat = swModel.FeatureByPositionReverse(0)
    swModel.ClearSelection2 True
    skFeat.Select2 False, 0
    On Error Resume Next
    Set f = swModel.FeatureManager.FeatureExtrusion2(True, False, False, END_MIDPLANE, 0, _
            depth * MM, 0#, False, False, False, False, 0#, 0#, False, False, False, False, _
            True, True, True, 0, 0#, False)
    If f Is Nothing Then
        Err.Clear
        skFeat.Select2 False, 0
        Set f = swModel.FeatureManager.FeatureExtrusion3(True, False, False, END_MIDPLANE, 0, _
                depth * MM, 0#, False, False, False, False, 0#, 0#, False, False, False, False, _
                True, True, True, 0, 0#, False)
    End If
    On Error GoTo 0
    swModel.ClearSelection2 True
    If f Is Nothing Then
        report = report & vbCrLf & tag & ": extrusion failed (sketch " & skFeat.Name & ")"
        Exit Function
    End If
    v = VolumeCm3()
    If volRef < 0 Then
        report = report & vbCrLf & tag & ": " & Format(v, "0.00") & " cm^3"
        ExtrudeMid = True
        Exit Function
    End If
    report = report & vbCrLf & tag & ": " & Format(v, "0.00") & " cm^3 (expected " & Format(volRef, "0.00") & ")"
    ExtrudeMid = Abs(v - volRef) <= TOL_CM3
End Function

Private Function VolumeCm3() As Double
    swModel.ForceRebuild3 False
    With swModel.Extension.CreateMassProperty2
        .UseSystemUnits = True
        VolumeCm3 = .Volume * 1000000#
    End With
End Function

' Plane parallel to base at signed distance d (mm) along axis k (1 = Y, 2 = Z).
' The offset side is checked and flipped if needed.
Private Function OffsetPlane(base As Object, ByVal d As Double, ByVal k As Integer) As Object
    Dim attempt As Integer, feat As Object, pos As Double, arr As Variant
    For attempt = 0 To 1
        swModel.ClearSelection2 True
        base.Select2 False, 0
        swModel.FeatureManager.InsertRefPlane REFPLANE_DISTANCE Or IIf(attempt = 1, REFPLANE_FLIP, 0), _
                                              Abs(d) * MM, 0, 0, 0, 0
        swModel.ClearSelection2 True
        Set feat = swModel.FeatureByPositionReverse(0)
        If Not feat Is Nothing Then
            If feat.GetTypeName2 = "RefPlane" Then
                ' ArrayData must go into a Variant first: indexing the late-bound
                ' property directly passes the index as an argument (error 450).
                arr = feat.GetSpecificFeature2.Transform.ArrayData
                pos = arr(9 + k)
                If Abs(pos - d * MM) < 0.000001 Then Set OffsetPlane = feat: Exit Function
                feat.Select2 False, 0
                swModel.EditDelete
            End If
        End If
    Next attempt
End Function

' First reference plane whose normal is the given model axis.
Private Function BasePlane(ByVal axis As String) As Object
    Dim f As Object, d As Variant, n As Integer
    Set f = swModel.FirstFeature
    Do While Not f Is Nothing And n < 3
        If f.GetTypeName2 = "RefPlane" Then
            n = n + 1
            d = f.GetSpecificFeature2.Transform.ArrayData
            ' Front: |d(8)| = 1. Top: |d(0)| = 1 and d(8) = 0. Right: d(0) = 0.
            If axis = "Z" And Abs(Abs(d(8)) - 1) < 0.000001 Then Set BasePlane = f: Exit Function
            If axis = "Y" And Abs(Abs(d(0)) - 1) < 0.000001 And Abs(d(8)) < 0.000001 Then
                Set BasePlane = f: Exit Function
            End If
        End If
        Set f = f.GetNextFeature
    Loop
End Function

Private Function ToSketch(ByVal xMm As Double, ByVal yMm As Double, ByVal zMm As Double) As Variant
    ToSketch = ToSketchXYZ(xMm, yMm, zMm)
End Function

' Model point (mm) -> active-sketch coordinates (m).
Private Function ToSketchXYZ(ByVal xMm As Double, ByVal yMm As Double, ByVal zMm As Double) As Variant
    Dim pt(2) As Double, mp As Object, xf As Object
    pt(0) = xMm * MM: pt(1) = yMm * MM: pt(2) = zMm * MM
    Set xf = swModel.SketchManager.ActiveSketch.ModelToSketchTransform
    Set mp = mathUtil.CreatePoint(pt)
    Set mp = mp.MultiplyTransform(xf)
    ToSketchXYZ = mp.ArrayData
End Function

Private Function DefaultOutDir() As String
    Dim p As String, k As Long
    p = swApp.GetCurrentMacroPathFolder
    If Right(p, 1) = "\" Then p = Left(p, Len(p) - 1)
    k = InStrRev(p, "\")
    If k > 1 Then DefaultOutDir = Left(p, k - 1) & "\solidworks\revC"   ' <repo>\CAD\solidworks\revC
End Function

Private Sub EnsureFolder(ByVal p As String)
    Dim k As Long
    If Len(p) <= 3 Then Exit Sub
    If Dir(p, vbDirectory) <> "" Then Exit Sub
    k = InStrRev(p, "\")
    If k > 1 Then EnsureFolder Left(p, k - 1)
    MkDir p
End Sub
