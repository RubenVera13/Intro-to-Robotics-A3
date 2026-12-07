Attribute VB_Name = "AssembleRevC"
' AssembleRevC - SolidWorks VBA macro: guide sections 6 and 7.2 of
' CAD/SOLIDWORKS_REBUILD_revC.md in one run, on the 15 parts written by
' RebuildRevC (all in the global zero-pose frame: part origin = robot base
' origin, model Z = robot vertical axis).
'
'  1. Parts: adds the reference planes PL_Z300 / PL_Z650 / PL_Z1000 (offset
'     from the plane normal to Z) and the joint axes A_J1 ... A_J7 as the
'     intersection of two planes, in the two parts of each joint. Every
'     axis is read back and checked. Parts that already have them are only
'     checked. The parts are saved.
'  2. Assembly robot_revC.SLDASM: inserts the 15 parts with their origins
'     on the assembly origin (base fixed), then per joint k:
'       Coincident A_Jk <-> A_Jk, Coincident of the plane normal to the
'       axis (fixes the axial position), Angle 0 deg between two planes
'       parallel to the axis (the joint, named "Jk angle").
'     Actuators and torch get three Coincident plane mates (= lock) to
'     their carrier link. Checks that every part is still at the identity
'     transform (zero pose) and that J2 = +30 deg moves the elbow to +X.
'  3. Poses (guide table 7.2): sets the angle mates, checks the achieved
'     joint angles from the part transforms (the sign of an angle mate is
'     ambiguous, so value and flip are searched until the achieved angle
'     is right), runs Interference Detection (coincidence not counted,
'     multibody interferences included) and measures the named minimum
'     clearance. PASS = interference as expected and clearance within
'     0.5 mm of the Open CASCADE value. Returns to the zero pose after
'     each pose.
'  4. Saves the assembly and writes assemble_log_revC.txt.
'
' The poses are applied one after another in the active configuration and
' undone afterwards, so no pose configurations are created; the log holds
' every result.
'
' Patterns that are known to work in SOLIDWORKS 2026 (34.5.2) are used:
' no chained ArrayData indexing, success of a save judged by the file
' time stamp, late binding throughout.
'
' Run instructions: CAD/macros/README.md.

Option Explicit

Private Const ASM_NAME As String = "robot_revC.SLDASM"
Private Const LOG_NAME As String = "assemble_log_revC.txt"
Private Const NPARTS As Integer = 15
Private Const MM As Double = 0.001
Private Const PI As Double = 3.14159265358979
Private Const TOL_POS As Double = 0.000001     ' m, reference geometry in a part
Private Const TOL_XF As Double = 0.00001       ' transform elements, zero-pose check
Private Const TOL_ANG As Double = 0.2          ' deg, achieved joint angle
Private Const TOL_CLEAR As Double = 0.5        ' mm, clearance

Private Type PoseSpec
    Name As String
    J(1 To 7) As Double        ' deg
    PairA As Integer           ' part index, 0 = no clearance to measure
    PairB As Integer
    Clear As Double            ' mm
    ExpectHit As Boolean       ' interference expected (coupled poses)
End Type

Private swApp As Object
Private swModel As Object       ' active document being edited
Private asm As Object           ' the assembly
Private mathUtil As Object
Private logFile As Integer

Private partName(1 To NPARTS) As String
Private partDoc(1 To NPARTS) As Object
Private comp(1 To NPARTS) As Object
Private planeX(1 To NPARTS) As String     ' name of the plane normal to X (Right)
Private planeY(1 To NPARTS) As String     ' ... normal to Y (Top)
Private planeZ(1 To NPARTS) As String     ' ... normal to Z (Front)

Private jAxis(1 To 7) As String           ' "X", "Y" or "Z"
Private jZ(1 To 7) As Double              ' mm, height of the joint point
Private angleFeat(1 To 7) As Object       ' angle mate features
Private angleFlip0(1 To 7) As Boolean     ' flip state that gives the zero pose

Private poses() As PoseSpec
Private nPoses As Integer

Sub main()
    Dim outDir As String, i As Integer, k As Integer, ok As Boolean
    Dim nPass As Integer, nCheck As Integer, msg As String, res As String

    Set swApp = Application.SldWorks
    Set mathUtil = swApp.GetMathUtility
    InitTables

    outDir = Trim(InputBox("Folder with the rev C .SLDPRT files from RebuildRevC " & _
                           "(the assembly and the log are written there too):", _
                           "AssembleRevC", DefaultOutDir()))
    Do While Len(outDir) > 3 And Right(outDir, 1) = "\"
        outDir = Left(outDir, Len(outDir) - 1)
    Loop
    If outDir = "" Then Exit Sub
    For i = 1 To NPARTS
        If Dir(outDir & "\" & partName(i) & ".SLDPRT") = "" Then
            MsgBox partName(i) & ".SLDPRT was not found in" & vbCrLf & outDir & _
                   vbCrLf & vbCrLf & "Run RebuildRevC first.", vbCritical, "AssembleRevC"
            Exit Sub
        End If
    Next i
    If Dir(outDir & "\" & ASM_NAME) <> "" Then
        If MsgBox(ASM_NAME & " already exists in this folder and will be replaced." & _
                  vbCrLf & vbCrLf & "Continue?", vbYesNo + vbExclamation, "AssembleRevC") <> vbYes Then Exit Sub
    End If
    swApp.CloseDoc ASM_NAME

    logFile = FreeFile
    Open outDir & "\" & LOG_NAME For Output As #logFile
    LogLine "AssembleRevC " & Format(Now, "yyyy-mm-dd hh:nn:ss")
    LogLine "Folder:     " & outDir
    LogLine "SolidWorks: " & swApp.RevisionNumber
    LogLine ""

    ' ---- 1. Parts: planes and axes ------------------------------------------
    LogLine "== 1. Reference planes and joint axes in the parts"
    ok = True
    For i = 1 To NPARTS
        If Not PreparePart(i, outDir) Then ok = False
    Next i
    If Not ok Then
        Finish outDir, "FAIL in step 1 (parts). Read the log."
        Exit Sub
    End If

    ' ---- 2. Assembly ---------------------------------------------------------
    LogLine ""
    LogLine "== 2. Assembly"
    If Not BuildAssembly() Then
        Finish outDir, "FAIL in step 2 (assembly). Read the log."
        Exit Sub
    End If
    SaveAssembly outDir

    ' ---- 3. Poses ------------------------------------------------------------
    LogLine ""
    LogLine "== 3. Poses: joint angles, Interference Detection, clearances"
    Dim results() As String
    ReDim results(1 To nPoses)
    For i = 1 To nPoses
        results(i) = RunPose(i)
        If Left(results(i), 4) = "PASS" Then nPass = nPass + 1 Else nCheck = nCheck + 1
        If Not ResetZero() Then
            LogLine "  FAIL: the assembly did not return to the zero pose; poses stopped here."
            For k = i + 1 To nPoses
                results(k) = "NOT RUN"
                nCheck = nCheck + 1
            Next k
            Exit For
        End If
    Next i

    SaveAssembly outDir

    LogLine ""
    LogLine "Summary"
    For i = 1 To nPoses
        LogLine "  " & PadRight(poses(i).Name, 16) & results(i)
    Next i
    msg = "Assembly built (" & ASM_NAME & ")." & vbCrLf & _
          "Poses: PASS " & nPass & ", CHECK " & nCheck & " of " & nPoses & "."
    If nCheck > 0 Then msg = msg & vbCrLf & vbCrLf & "Read the log for the CHECK poses."
    Finish outDir, msg
End Sub

Private Sub Finish(ByVal outDir As String, ByVal msg As String)
    LogLine ""
    LogLine msg
    Close #logFile
    logFile = 0
    MsgBox msg & vbCrLf & vbCrLf & "Log: " & outDir & "\" & LOG_NAME, vbInformation, "AssembleRevC"
End Sub

' ==== 1. Parts ===================================================================

Private Function PreparePart(ByVal i As Integer, ByVal outDir As String) As Boolean
    Dim path As String, lErr As Long, lWarn As Long, k As Integer, changed As Boolean
    Dim issue As String

    path = outDir & "\" & partName(i) & ".SLDPRT"
    LogLine "-- " & partName(i)
    Set partDoc(i) = swApp.OpenDoc6(path, swDocPART, swOpenDocOptions_Silent, "", lErr, lWarn)
    If partDoc(i) Is Nothing Then
        LogLine "  FAIL: could not open " & path & " (error " & lErr & ")"
        Exit Function
    End If
    Set swModel = swApp.ActivateDoc3(partName(i) & ".SLDPRT", False, 0, lErr)
    If swModel Is Nothing Then Set swModel = partDoc(i)

    If Not FindBasePlanes(i) Then
        LogLine "  FAIL: the part has fewer than three reference planes"
        Exit Function
    End If
    LogLine "  planes: X-normal '" & planeX(i) & "', Y-normal '" & planeY(i) & _
            "', Z-normal '" & planeZ(i) & "'"

    PreparePart = True
    For k = 1 To 7
        If i = k Or i = k + 1 Then          ' parent (index k) or child (k + 1)
            issue = ""
            If Not EnsureAxis(i, k, changed, issue) Then
                LogLine "  FAIL: A_J" & k & ": " & issue
                PreparePart = False
            End If
        End If
    Next k
    If changed Then
        If Not SaveDoc(swModel, path) Then PreparePart = False
    End If
End Function

' Names of the three default planes. They are the first three RefPlane
' features in tree order: Front (XY, normal Z), Top (XZ, normal Y) and
' Right (YZ, normal X), whatever their names (language, renamed planes).
' Their transforms are written to the log for diagnosis.
Private Function FindBasePlanes(ByVal i As Integer) As Boolean
    Dim f As Object, n As Integer, d As Variant, nm(1 To 3) As String, s As String, j As Integer
    planeX(i) = "": planeY(i) = "": planeZ(i) = ""
    Set f = swModel.FirstFeature
    Do While Not f Is Nothing
        If f.GetTypeName2 = "RefPlane" Then
            n = n + 1
            nm(n) = f.Name
            s = ""
            On Error Resume Next
            d = Empty
            d = f.GetSpecificFeature2.Transform.ArrayData
            If IsArray(d) Then
                For j = 0 To 11
                    s = s & " " & Fmt(CDbl(d(j)), 3)
                Next j
            Else
                s = " (transform not readable)"
            End If
            On Error GoTo 0
            LogLine "  plane " & n & " '" & nm(n) & "' transform:" & s
            If n = 3 Then Exit Do
        End If
        Set f = f.GetNextFeature
    Loop
    If n < 3 Then
        LogLine "  only " & n & " reference plane(s) found in the tree"
        Exit Function
    End If
    planeZ(i) = nm(1): planeY(i) = nm(2): planeX(i) = nm(3)
    FindBasePlanes = True
End Function

Private Function PlaneOffset(f As Object) As Double
    Dim arr As Variant
    arr = f.GetSpecificFeature2.Transform.ArrayData
    PlaneOffset = arr(11)
End Function

' Creates A_Jk in the active part (or checks the existing one).
Private Function EnsureAxis(ByVal i As Integer, ByVal k As Integer, ByRef changed As Boolean, _
                            ByRef issue As String) As Boolean
    Dim axName As String, feat As Object, p1 As Object, p2 As Object, plZ As Object

    axName = "A_J" & k
    Set feat = swModel.FeatureByName(axName)
    If feat Is Nothing Then
        Select Case jAxis(k)
            Case "Z"                         ' X-normal plane x Y-normal plane
                Set p1 = swModel.FeatureByName(planeX(i))
                Set p2 = swModel.FeatureByName(planeY(i))
            Case "Y"                         ' X-normal plane x plane z = jZ
                Set plZ = EnsureZPlane(i, jZ(k), changed, issue)
                If plZ Is Nothing Then Exit Function
                Set p1 = swModel.FeatureByName(planeX(i))
                Set p2 = plZ
            Case "X"                         ' Y-normal plane x plane z = jZ
                Set plZ = EnsureZPlane(i, jZ(k), changed, issue)
                If plZ Is Nothing Then Exit Function
                Set p1 = swModel.FeatureByName(planeY(i))
                Set p2 = plZ
        End Select
        If p1 Is Nothing Or p2 Is Nothing Then issue = "reference planes not found": Exit Function
        swModel.ClearSelection2 True
        p1.Select2 False, 0
        p2.Select2 True, 0
        swModel.InsertAxis2 True
        swModel.ClearSelection2 True
        Set feat = swModel.FeatureByPositionReverse(0)
        If feat Is Nothing Then issue = "InsertAxis2 created nothing": Exit Function
        If feat.GetTypeName2 <> "RefAxis" Then issue = "InsertAxis2 failed (last feature is " & _
                                                       feat.GetTypeName2 & ")": Exit Function
        On Error Resume Next
        feat.Name = axName
        On Error GoTo 0
        If feat.Name <> axName Then issue = "the new axis could not be renamed to " & axName: Exit Function
        changed = True
        LogLine "  " & axName & " created (" & p1.Name & " x " & p2.Name & ")"
    Else
        LogLine "  " & axName & " already present, checking it"
    End If
    EnsureAxis = CheckAxis(feat, k, issue)
End Function

' Plane parallel to the Z-normal plane at height zMm (mm), named PL_Z<zMm>.
Private Function EnsureZPlane(ByVal i As Integer, ByVal zMm As Double, ByRef changed As Boolean, _
                              ByRef issue As String) As Object
    Dim plName As String, feat As Object, base As Object, attempt As Integer

    plName = "PL_Z" & CStr(CLng(zMm))
    Set feat = swModel.FeatureByName(plName)
    If Not feat Is Nothing Then
        If Abs(PlaneOffset(feat) - zMm * MM) < TOL_POS Then Set EnsureZPlane = feat: Exit Function
        issue = plName & " exists but is not at z = " & zMm & " mm"
        Exit Function
    End If
    Set base = swModel.FeatureByName(planeZ(i))
    For attempt = 0 To 1
        swModel.ClearSelection2 True
        base.Select2 False, 0
        swModel.FeatureManager.InsertRefPlane swRefPlaneReferenceConstraint_Distance Or _
            IIf(attempt = 1, swRefPlaneReferenceConstraint_OptionFlip, 0), zMm * MM, 0, 0, 0, 0
        swModel.ClearSelection2 True
        Set feat = swModel.FeatureByPositionReverse(0)
        If Not feat Is Nothing Then
            If feat.GetTypeName2 = "RefPlane" Then
                If Abs(PlaneOffset(feat) - zMm * MM) < TOL_POS Then
                    On Error Resume Next
                    feat.Name = plName
                    On Error GoTo 0
                    changed = True
                    LogLine "  " & feat.Name & " created at z = " & zMm & " mm"
                    Set EnsureZPlane = feat
                    Exit Function
                End If
                feat.Select2 False, 0
                swModel.EditDelete
            End If
        End If
    Next attempt
    issue = "the offset plane at z = " & zMm & " mm could not be created"
End Function

' The axis must have the joint direction and pass through (0, 0, jZ).
Private Function CheckAxis(feat As Object, ByVal k As Integer, ByRef issue As String) As Boolean
    Dim p As Variant, d(2) As Double, q(2) As Double, L As Double, c(2) As Double, dist As Double
    Dim e As Integer
    p = feat.GetSpecificFeature2.GetRefAxisParams
    d(0) = p(3) - p(0): d(1) = p(4) - p(1): d(2) = p(5) - p(2)
    L = Sqr(d(0) ^ 2 + d(1) ^ 2 + d(2) ^ 2)
    If L < 0.0000001 Then issue = "axis has zero length": Exit Function
    d(0) = d(0) / L: d(1) = d(1) / L: d(2) = d(2) / L
    e = IIf(jAxis(k) = "X", 0, IIf(jAxis(k) = "Y", 1, 2))
    If Abs(Abs(d(e)) - 1) > 0.000001 Then
        issue = "axis direction (" & Fmt(d(0), 4) & ", " & Fmt(d(1), 4) & ", " & Fmt(d(2), 4) & _
                ") is not along " & jAxis(k)
        Exit Function
    End If
    ' distance from (0, 0, jZ) to the line: |(q - p0) x d|
    q(0) = 0 - p(0): q(1) = 0 - p(1): q(2) = jZ(k) * MM - p(2)
    c(0) = q(1) * d(2) - q(2) * d(1)
    c(1) = q(2) * d(0) - q(0) * d(2)
    c(2) = q(0) * d(1) - q(1) * d(0)
    dist = Sqr(c(0) ^ 2 + c(1) ^ 2 + c(2) ^ 2)
    If dist > TOL_POS Then
        issue = "axis misses the joint point (0, 0, " & jZ(k) & ") mm by " & Fmt(dist / MM, 3) & " mm"
        Exit Function
    End If
    CheckAxis = True
End Function

' ==== 2. Assembly ================================================================

Private Function BuildAssembly() As Boolean
    Dim tmpl As String, i As Integer, k As Integer, lErr As Long, xf As Object
    Dim ok As Boolean, ang As Double

    tmpl = swApp.GetUserPreferenceStringValue(swDefaultTemplateAssembly)
    If tmpl = "" Or Dir(tmpl) = "" Then
        LogLine "  FAIL: no default assembly template (Tools > Options > Default Templates)"
        Exit Function
    End If
    Set asm = swApp.NewDocument(tmpl, 0, 0, 0)
    If asm Is Nothing Then LogLine "  FAIL: NewDocument returned Nothing (" & tmpl & ")": Exit Function
    Set swModel = asm
    LogLine "  new assembly from " & tmpl

    For i = 1 To NPARTS
        Set comp(i) = asm.AddComponent5(partDoc(i).GetPathName, _
                                        swAddComponentConfigOptions_CurrentSelectedConfig, _
                                        "", False, "", 0, 0, 0)
        If comp(i) Is Nothing Then
            LogLine "  FAIL: AddComponent5 returned Nothing for " & partName(i)
            Exit Function
        End If
    Next i
    LogLine "  " & NPARTS & " components inserted"

    ' Base fixed, all others floating, every origin on the assembly origin.
    Set xf = IdentityTransform()
    For i = 1 To NPARTS
        swModel.ClearSelection2 True
        comp(i).Select4 False, Nothing, False
        asm.UnfixComponent
        swModel.ClearSelection2 True
        On Error Resume Next
        Err.Clear
        Set comp(i).Transform2 = xf
        If Err.Number <> 0 Then Err.Clear: comp(i).Transform2 = xf
        If Err.Number <> 0 Then Err.Clear: comp(i).SetTransformAndSolve2 xf
        On Error GoTo 0
    Next i
    swModel.ClearSelection2 True
    comp(1).Select4 False, Nothing, False
    asm.FixComponent
    swModel.ClearSelection2 True
    swModel.ForceRebuild3 False
    If Not CheckZeroPose("after insertion") Then Exit Function

    ' Joint mates
    For k = 1 To 7
        If Not MateJoint(k) Then Exit Function
    Next k
    ' Actuators (index 10 .. 15 = J2 .. J7, carried by link k-1 = index k) and torch
    For k = 2 To 7
        If Not MateLock(8 + k, k) Then Exit Function
    Next k
    If Not MateLock(9, 8) Then Exit Function
    swModel.ForceRebuild3 False
    If Not CheckZeroPose("after the mates") Then Exit Function

    ' Direction check: J2 = +30 deg must move the elbow toward +X.
    If SetJoint(2, 30#) Then
        Dim pt As Variant
        ' The elbow point (0, 0, 650) of link3 in assembly coordinates:
        pt = PointInAssembly(comp(4), 0, 0, 650)
        LogLine "  J2 = +30 deg: elbow at x = " & Fmt(pt(0) / MM, 1) & " mm, z = " & _
                Fmt(pt(2) / MM, 1) & " mm (expected x = +175.0, z = 603.1)"
        If pt(0) < 0 Then LogLine "  CHECK: the elbow moved toward -X"
    Else
        LogLine "  CHECK: J2 = +30 deg could not be set"
    End If
    If Not ResetZero() Then Exit Function
    BuildAssembly = True
End Function

Private Function IdentityTransform() As Object
    Dim a(15) As Double
    a(0) = 1: a(4) = 1: a(8) = 1: a(12) = 1
    Set IdentityTransform = mathUtil.CreateTransform(VarArr(a))
End Function

Private Function CheckZeroPose(ByVal when As String) As Boolean
    Dim i As Integer, arr As Variant, j As Integer, worst As Double, d As Double, bad As String
    For i = 1 To NPARTS
        arr = comp(i).Transform2.ArrayData
        worst = 0
        For j = 0 To 8
            d = Abs(arr(j) - IIf(j = 0 Or j = 4 Or j = 8, 1, 0))
            If d > worst Then worst = d
        Next j
        For j = 9 To 11
            If Abs(arr(j)) > worst Then worst = Abs(arr(j))
        Next j
        If worst > TOL_XF Then bad = bad & " " & partName(i)
    Next i
    If bad = "" Then
        LogLine "  zero pose OK " & when & ": every part at the identity transform"
        CheckZeroPose = True
    Else
        LogLine "  FAIL " & when & ": not at the identity transform:" & bad
    End If
End Function

Private Function MateJoint(ByVal k As Integer) As Boolean
    Dim par As Integer, chi As Integer, axialP As String, axialC As String
    Dim angP As String, angC As String, f As Object

    par = k: chi = k + 1
    Select Case jAxis(k)
        Case "Z": axialP = planeZ(par): axialC = planeZ(chi): angP = planeX(par): angC = planeX(chi)
        Case "Y": axialP = planeY(par): axialC = planeY(chi): angP = planeZ(par): angC = planeZ(chi)
        Case "X": axialP = planeX(par): axialC = planeX(chi): angP = planeZ(par): angC = planeZ(chi)
    End Select

    If AddMate(swMateCOINCIDENT, par, "A_J" & k, chi, "A_J" & k, 0, "J" & k & " axis") Is Nothing Then Exit Function
    If AddMate(swMateCOINCIDENT, par, axialP, chi, axialC, 0, "J" & k & " axial") Is Nothing Then Exit Function
    Set f = AddMate(swMateANGLE, par, angP, chi, angC, 0, "J" & k & " angle")
    If f Is Nothing Then Exit Function
    Set angleFeat(k) = f
    angleFlip0(k) = MateFlipped(k)
    LogLine "  J" & k & ": " & partName(par) & " - " & partName(chi) & " (axis, axial plane, angle)"
    MateJoint = True
End Function

' Three coincident plane mates = the part is locked to its carrier.
Private Function MateLock(ByVal i As Integer, ByVal carrier As Integer) As Boolean
    If AddMate(swMateCOINCIDENT, carrier, planeX(carrier), i, planeX(i), 0, partName(i) & " X") Is Nothing Then Exit Function
    If AddMate(swMateCOINCIDENT, carrier, planeY(carrier), i, planeY(i), 0, partName(i) & " Y") Is Nothing Then Exit Function
    If AddMate(swMateCOINCIDENT, carrier, planeZ(carrier), i, planeZ(i), 0, partName(i) & " Z") Is Nothing Then Exit Function
    LogLine "  " & partName(i) & " locked to " & partName(carrier)
    MateLock = True
End Function

' Adds one mate between feature fa of component a and fb of component b and
' returns the new mate feature (renamed to mateName), or Nothing.
Private Function AddMate(ByVal mateType As Long, ByVal a As Integer, ByVal fa As String, _
                         ByVal b As Integer, ByVal fb As String, ByVal angleRad As Double, _
                         ByVal mateName As String) As Object
    Dim ea As Object, eb As Object, m As Object, lErr As Long, f As Object
    Set ea = comp(a).FeatureByName(fa)
    Set eb = comp(b).FeatureByName(fb)
    If ea Is Nothing Or eb Is Nothing Then
        LogLine "  FAIL: mate '" & mateName & "': feature '" & IIf(ea Is Nothing, fa & "' in " & partName(a), _
                fb & "' in " & partName(b)) & " not found"
        Exit Function
    End If
    swModel.ClearSelection2 True
    ea.Select2 False, 1
    eb.Select2 True, 1
    Set m = asm.AddMate5(mateType, swMateAlignCLOSEST, False, 0, 0, 0, 1, 1, _
                         angleRad, angleRad, angleRad, False, False, 0, lErr)
    swModel.ClearSelection2 True
    If m Is Nothing Then
        LogLine "  FAIL: mate '" & mateName & "' (" & partName(a) & ":" & fa & " - " & _
                partName(b) & ":" & fb & "): AddMate5 error " & lErr
        Exit Function
    End If
    Set f = LastMateFeature()
    If f Is Nothing Then LogLine "  FAIL: mate '" & mateName & "' added but not found in the tree": Exit Function
    On Error Resume Next
    f.Name = mateName
    On Error GoTo 0
    Set AddMate = f
End Function

Private Function LastMateFeature() As Object
    Dim f As Object, s As Object, last As Object
    Set f = swModel.FirstFeature
    Do While Not f Is Nothing
        If f.GetTypeName2 = "MateGroup" Then
            Set s = f.GetFirstSubFeature
            Do While Not s Is Nothing
                Set last = s
                Set s = s.GetNextSubFeature
            Loop
            Exit Do
        End If
        Set f = f.GetNextFeature
    Loop
    Set LastMateFeature = last
End Function

' ==== Joint angles ===============================================================

' Signed angle (deg) of joint k: child relative to parent, about the joint axis
' (right-hand rule), from the component transforms.
Private Function JointAngle(ByVal k As Integer) As Double
    Dim a(2) As Double, v As Object, arr As Variant
    Select Case jAxis(k)
        Case "X": a(1) = 1
        Case Else: a(0) = 1
    End Select
    Set v = mathUtil.CreateVector(VarArr(a))
    Set v = v.MultiplyTransform(comp(k + 1).Transform2)
    Set v = v.MultiplyTransform(comp(k).Transform2.Inverse)
    arr = v.ArrayData
    Select Case jAxis(k)
        Case "Z": JointAngle = Atan2(arr(1), arr(0)) * 180# / PI
        Case "Y": JointAngle = Atan2(-arr(2), arr(0)) * 180# / PI
        Case "X": JointAngle = Atan2(arr(2), arr(1)) * 180# / PI
    End Select
End Function

Private Function PointInAssembly(c As Object, ByVal xMm As Double, ByVal yMm As Double, _
                                 ByVal zMm As Double) As Variant
    Dim a(2) As Double, p As Object
    a(0) = xMm * MM: a(1) = yMm * MM: a(2) = zMm * MM
    Set p = mathUtil.CreatePoint(VarArr(a))
    Set p = p.MultiplyTransform(c.Transform2)
    PointInAssembly = p.ArrayData
End Function

' Sets joint k to deg. An angle mate between two planes is unsigned, so the
' value (|deg| or 180 - |deg|) and the mate flip are tried until the achieved
' signed angle is right.
Private Function SetJoint(ByVal k As Integer, ByVal deg As Double) As Boolean
    Dim c As Integer, v As Double, fl As Boolean, ach As Double
    For c = 0 To 3
        v = IIf(c Mod 2 = 0, Abs(deg), 180# - Abs(deg))
        fl = angleFlip0(k) Xor (c >= 2)
        If deg = 0 And c > 0 Then Exit For
        SetMateValue k, v, fl
        ach = JointAngle(k)
        If Abs(WrapDeg(ach - deg)) < TOL_ANG Then SetJoint = True: Exit Function
    Next c
    LogLine "    J" & k & " = " & Fmt(deg, 1) & " deg could not be reached (last achieved " & _
            Fmt(ach, 2) & " deg)"
End Function

Private Sub SetMateValue(ByVal k As Integer, ByVal valueDeg As Double, ByVal flipped As Boolean)
    Dim dimn As Object, m As Object, st As Long, vEmpty As Variant
    On Error Resume Next
    Set m = angleFeat(k).GetSpecificFeature2
    If m.Flipped <> flipped Then m.Flipped = flipped
    Err.Clear
    Set dimn = angleFeat(k).Parameter("D1")
    If dimn Is Nothing Then Set dimn = angleFeat(k).GetFirstDisplayDimension.GetDimension2(0)
    Err.Clear
    st = dimn.SetSystemValue3(valueDeg * PI / 180#, swSetValue_InThisConfiguration, vEmpty)
    If Err.Number <> 0 Then
        Err.Clear
        dimn.SystemValue = valueDeg * PI / 180#
    End If
    On Error GoTo 0
    swModel.ForceRebuild3 False
    swModel.EditRebuild3
End Sub

Private Function MateFlipped(ByVal k As Integer) As Boolean
    On Error Resume Next
    MateFlipped = angleFeat(k).GetSpecificFeature2.Flipped
End Function

Private Function ResetZero() As Boolean
    Dim k As Integer
    For k = 7 To 1 Step -1
        SetMateValue k, 0, angleFlip0(k)
    Next k
    ResetZero = CheckZeroPose("(reset)")
End Function

' ==== 3. Poses ===================================================================

Private Function RunPose(ByVal p As Integer) As String
    Dim k As Integer, ok As Boolean, hits As String, nHit As Integer, d As Double
    Dim res As String, issues As String

    LogLine "-- " & poses(p).Name
    ok = True
    For k = 1 To 7
        If poses(p).J(k) <> 0 Then
            If SetJoint(k, poses(p).J(k)) Then
                LogLine "    J" & k & " = " & Fmt(JointAngle(k), 2) & " deg (target " & Fmt(poses(p).J(k), 1) & ")"
            Else
                ok = False
            End If
        End If
    Next k
    If Not ok Then RunPose = "CHECK  pose could not be set": Exit Function

    nHit = Interferences(hits)
    If nHit < 0 Then
        issues = issues & "; Interference Detection failed"
    ElseIf poses(p).ExpectHit Then
        If nHit = 0 Then issues = issues & "; expected a collision but found none"
    ElseIf nHit > 0 Then
        issues = issues & "; " & nHit & " interference(s):" & hits
    End If

    res = IIf(poses(p).ExpectHit, IIf(nHit > 0, nHit & " interference(s), expected", ""), _
              IIf(nHit = 0, "no interference", ""))
    If poses(p).PairA > 0 Then
        d = MinDistanceMm(comp(poses(p).PairA), comp(poses(p).PairB))
        If d < 0 Then
            issues = issues & "; clearance " & partName(poses(p).PairA) & " - " & _
                     partName(poses(p).PairB) & " could not be measured"
        Else
            LogLine "    clearance " & partName(poses(p).PairA) & " - " & partName(poses(p).PairB) & _
                    " = " & Fmt(d, 2) & " mm (expected " & Fmt(poses(p).Clear, 1) & ")"
            res = res & ", clearance " & Fmt(d, 1) & " mm (expected " & Fmt(poses(p).Clear, 1) & ")"
            If Abs(d - poses(p).Clear) > TOL_CLEAR Then issues = issues & "; clearance off by " & _
                Fmt(d - poses(p).Clear, 1) & " mm"
        End If
    End If

    If issues = "" Then RunPose = "PASS   " & res Else RunPose = "CHECK  " & Mid(issues, 3)
    LogLine "    " & RunPose
End Function

' Number of interferences (-1 on failure); list of the pairs in hits.
Private Function Interferences(ByRef hits As String) As Integer
    Dim idm As Object, arr As Variant, i As Integer, cs As Variant, j As Integer, s As String
    Dim n As Long
    On Error Resume Next
    Set idm = asm.InterferenceDetectionManager
    If idm Is Nothing Then Interferences = -1: Exit Function
    idm.TreatCoincidenceAsInterference = False
    idm.TreatSubAssembliesAsComponents = True
    idm.IncludeMultibodyPartInterferences = True
    idm.MakeInterferingPartsTransparent = False
    idm.CreateFastenersFolder = False
    idm.IgnoreHiddenBodies = True
    idm.ShowIgnoredInterferences = False
    Err.Clear
    arr = idm.GetInterferences
    If Err.Number <> 0 Then
        LogLine "    GetInterferences error: " & Err.Description
        idm.Done
        Interferences = -1
        Exit Function
    End If
    n = idm.GetInterferenceCount
    If n > 0 And IsArray(arr) Then
        For i = LBound(arr) To UBound(arr)
            cs = arr(i).Components
            s = ""
            For j = LBound(cs) To UBound(cs)
                s = s & IIf(s = "", "", " & ") & cs(j).Name2
            Next j
            hits = hits & " [" & s & ", " & Fmt(arr(i).Volume * 1000000000#, 1) & " mm3]"
            LogLine "    interference: " & s & ", volume " & Fmt(arr(i).Volume * 1000000000#, 1) & " mm3"
        Next i
    End If
    idm.Done
    On Error GoTo 0
    If n = 0 Then LogLine "    no interference"
    Interferences = n
End Function

' Minimum distance (mm) between two components: face pairs with
' ClosestDistance; the Measure tool as a fallback. -1 if neither works.
Private Function MinDistanceMm(ca As Object, cb As Object) As Double
    Dim ba As Variant, bb As Variant, fa As Variant, fb As Variant, info As Variant
    Dim i As Integer, j As Integer, m As Long, n As Long, d As Double, best As Double
    Dim p1 As Variant, p2 As Variant, meas As Object

    best = -1
    On Error Resume Next
    ba = ca.GetBodies3(swSolidBody, info)
    bb = cb.GetBodies3(swSolidBody, info)
    If IsArray(ba) And IsArray(bb) Then
        For i = LBound(ba) To UBound(ba)
            fa = ba(i).GetFaces
            For j = LBound(bb) To UBound(bb)
                fb = bb(j).GetFaces
                For m = LBound(fa) To UBound(fa)
                    For n = LBound(fb) To UBound(fb)
                        Err.Clear
                        d = swModel.ClosestDistance(fa(m), fb(n), p1, p2)
                        If Err.Number = 0 And d >= 0 Then
                            If best < 0 Or d < best Then best = d
                        End If
                    Next n
                Next m
            Next j
        Next i
    End If
    If best < 0 Then
        Err.Clear
        Set meas = swModel.Extension.CreateMeasure
        swModel.ClearSelection2 True
        ca.Select4 False, Nothing, False
        cb.Select4 True, Nothing, False
        If meas.Calculate(Nothing) Then
            If meas.Distance >= 0 Then best = meas.Distance
        End If
        swModel.ClearSelection2 True
        If best >= 0 Then LogLine "    (clearance from the Measure tool)"
    End If
    On Error GoTo 0
    If best < 0 Then MinDistanceMm = -1 Else MinDistanceMm = best / MM
End Function

' ==== Saving, logging, helpers ===================================================

Private Sub SaveAssembly(ByVal outDir As String)
    Dim path As String, before As Date, lErr As Long, lWarn As Long, ok As Boolean
    path = outDir & "\" & ASM_NAME
    On Error Resume Next
    before = FileDateTime(path)
    On Error GoTo 0
    WaitIfFresh before
    ok = asm.Extension.SaveAs(path, swSaveAsCurrentVersion, swSaveAsOptions_Silent, Nothing, lErr, lWarn)
    If FileChanged(path, before) Then
        LogLine "  saved " & path
    Else
        LogLine "  NOT saved: " & path & " did not change (SaveAs returned " & ok & ", errors " & lErr & _
                ", warnings " & lWarn & ")"
    End If
End Sub

Private Function SaveDoc(doc As Object, ByVal path As String) As Boolean
    Dim before As Date, lErr As Long, lWarn As Long, ok As Boolean
    On Error Resume Next
    before = FileDateTime(path)
    On Error GoTo 0
    WaitIfFresh before
    ok = doc.Save3(swSaveAsOptions_Silent, lErr, lWarn)
    If Not FileChanged(path, before) Then
        ok = doc.Extension.SaveAs(path, swSaveAsCurrentVersion, swSaveAsOptions_Silent, Nothing, lErr, lWarn)
    End If
    If FileChanged(path, before) Then
        LogLine "  saved"
        SaveDoc = True
    Else
        LogLine "  FAIL: not saved (errors " & lErr & ", warnings " & lWarn & ")"
    End If
End Function

' FileDateTime has 1 s resolution: wait if the file was written in the last 2 s.
Private Sub WaitIfFresh(ByVal before As Date)
    Dim t As Single
    If DateDiff("s", before, Now) < 2 Then
        t = Timer
        Do While Abs(Timer - t) < 2.1
            DoEvents
        Loop
    End If
End Sub

Private Function FileChanged(ByVal path As String, ByVal before As Date) As Boolean
    On Error Resume Next
    FileChanged = (FileDateTime(path) <> before)
End Function

Private Sub LogLine(ByVal s As String)
    Debug.Print s
    If logFile <> 0 Then Print #logFile, s
End Sub

Private Function DefaultOutDir() As String
    Dim p As String, k As Long
    p = swApp.GetCurrentMacroPathFolder
    If Right(p, 1) = "\" Then p = Left(p, Len(p) - 1)
    k = InStrRev(p, "\")
    If k > 1 Then DefaultOutDir = Left(p, k - 1) & "\solidworks\revC"   ' <repo>\CAD\solidworks\revC
End Function

' MathUtility.Create* want a Variant holding a Double array.
Private Function VarArr(a() As Double) As Variant
    VarArr = a
End Function

Private Function Atan2(ByVal y As Double, ByVal x As Double) As Double
    If x > 0 Then
        Atan2 = Atn(y / x)
    ElseIf x < 0 Then
        Atan2 = Atn(y / x) + IIf(y >= 0, PI, -PI)
    Else
        Atan2 = IIf(y > 0, PI / 2, IIf(y < 0, -PI / 2, 0))
    End If
End Function

Private Function WrapDeg(ByVal a As Double) As Double
    Do While a > 180#: a = a - 360#: Loop
    Do While a <= -180#: a = a + 360#: Loop
    WrapDeg = a
End Function

Private Function Fmt(ByVal x As Double, ByVal decimals As Integer) As String
    Dim f As String
    f = "0"
    If decimals > 0 Then f = "0." & String(decimals, "0")
    Fmt = Replace(Format(x, f), ",", ".")
End Function

Private Function PadRight(ByVal s As String, ByVal n As Integer) As String
    If Len(s) >= n Then PadRight = s & " " Else PadRight = s & Space(n - Len(s))
End Function

' ==== Tables =====================================================================

Private Sub InitTables()
    Dim i As Integer
    partName(1) = "base"
    partName(2) = "link1_waist"
    partName(3) = "link2_shoulder"
    partName(4) = "link3_elbow"
    partName(5) = "link4_twist"
    partName(6) = "link5_wrist_in"
    partName(7) = "link6_wrist_out"
    partName(8) = "link7_tool"
    partName(9) = "torch"
    For i = 2 To 7
        partName(8 + i) = "actuator_J" & i        ' index 10 .. 15
    Next i

    ' Joint k connects part index k (parent) and k + 1 (child).
    jAxis(1) = "Z": jZ(1) = 0
    jAxis(2) = "Y": jZ(2) = 300
    jAxis(3) = "Y": jZ(3) = 650
    jAxis(4) = "Z": jZ(4) = 1000
    jAxis(5) = "Y": jZ(5) = 1000
    jAxis(6) = "X": jZ(6) = 1000
    jAxis(7) = "Z": jZ(7) = 1000

    ' Guide table 7.2 (clearances from CAD/reference_model/collision_check.py)
    nPoses = 0
    AddPose "Zero", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, False
    AddPose "J1_170", 170, 0, 0, 0, 0, 0, 0, 0, 0, 0, False
    AddPose "J1_-170", -170, 0, 0, 0, 0, 0, 0, 0, 0, 0, False
    AddPose "J2_-90", 0, -90, 0, 0, 0, 0, 0, 3, 2, 31.6, False
    AddPose "J2_110", 0, 110, 0, 0, 0, 0, 0, 3, 2, 31.6, False
    AddPose "J3_150", 0, 0, 150, 0, 0, 0, 0, 4, 11, 3.5, False
    AddPose "J4_180", 0, 0, 0, 180, 0, 0, 0, 0, 0, 0, False
    AddPose "J5_-40", 0, 0, 0, 0, -40, 0, 0, 14, 5, 1.7, False
    AddPose "J5_120", 0, 0, 0, 0, 120, 0, 0, 9, 5, 43.8, False
    AddPose "J6_60", 0, 0, 0, 0, 0, 60, 0, 8, 6, 5.6, False
    AddPose "J6_-60", 0, 0, 0, 0, 0, -60, 0, 8, 13, 2.1, False
    AddPose "J7_180", 0, 0, 0, 0, 0, 0, 180, 0, 0, 0, False
    ' Known coupled collisions (expected, not on the welding path)
    AddPose "J5_120_J6_-60", 0, 0, 0, 0, 120, -60, 0, 0, 0, 0, True
    AddPose "J2_110_J3_130", 0, 110, 130, 0, 0, 0, 0, 0, 0, 0, True
End Sub

Private Sub AddPose(ByVal nm As String, ByVal j1 As Double, ByVal j2 As Double, ByVal j3 As Double, _
                    ByVal j4 As Double, ByVal j5 As Double, ByVal j6 As Double, ByVal j7 As Double, _
                    ByVal pa As Integer, ByVal pb As Integer, ByVal clr As Double, ByVal hit As Boolean)
    nPoses = nPoses + 1
    ReDim Preserve poses(1 To nPoses)
    With poses(nPoses)
        .Name = nm
        .J(1) = j1: .J(2) = j2: .J(3) = j3: .J(4) = j4: .J(5) = j5: .J(6) = j6: .J(7) = j7
        .PairA = pa: .PairB = pb: .Clear = clr: .ExpectHit = hit
    End With
End Sub
