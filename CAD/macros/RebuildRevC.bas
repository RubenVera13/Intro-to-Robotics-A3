Attribute VB_Name = "RebuildRevC"
' RebuildRevC - SolidWorks VBA macro: Route A of CAD/SOLIDWORKS_REBUILD_revC.md
' (sections 1, 5 and 7.1) in one run.
'
' For each of the 15 rev C part files (base, link1..link7, torch,
' actuator_J2..actuator_J7) it:
'   1. imports <name>.step from the STEP folder as its own part, without
'      moving the body (global zero-pose coordinates, part origin = robot
'      base origin, model Z = robot vertical axis);
'   2. adds a 3D-sketch point at the CS_LINK origin and a coordinate system
'      CS_LINK on that point only (axes parallel to the part axes), then
'      checks its position and orientation;
'   3. links: assigns 6061-T6 (SS) and checks that the density is 2700 kg/m^3;
'      actuators and torch: Override Mass only (CoM and inertia left free);
'   4. saves <name>.SLDPRT in the output folder;
'   5. measures the mass properties relative to CS_LINK in kg, m, kg*m^2
'      (inertia about the CoM, aligned with CS_LINK, products exactly as
'      SolidWorks prints them) and compares every value with the reference
'      CAD/mass_properties.csv. The values are measured in the part frame and
'      the CoM is shifted by the CS_LINK origin (CS_LINK axes are checked to
'      be parallel to the part axes), because IMassProperty2.SetCoordinateSystem
'      fails in SOLIDWORKS 2026.
' At the end it writes mass_properties_sw_revC.csv (importer format,
' csv_units = 'si', csv_products = 'solidworks') and rebuild_log_revC.txt.
'
' The assembly (section 6) and Interference Detection (section 7.2) stay
' manual. Run instructions: CAD/macros/README.md.
'
' Re-running is safe: a part whose .SLDPRT already exists in the output
' folder is opened instead of re-imported (set OVERWRITE_PARTS = True to
' re-import), and an existing CS_LINK is checked, not duplicated.

Option Explicit

' ---- Settings ---------------------------------------------------------------
Private Const CS_NAME As String = "CS_LINK"
Private Const CS_POINT_SKETCH As String = "CS_LINK_origin"
Private Const MAT_DB As String = "SOLIDWORKS Materials"
Private Const MAT_NAME As String = "6061-T6 (SS)"
Private Const DENSITY_KG_M3 As Double = 2700#
Private Const OVERWRITE_PARTS As Boolean = False  ' True: re-import over existing .SLDPRT
Private Const CLOSE_PARTS As Boolean = True       ' close each part after it is done
Private Const CSV_NAME As String = "mass_properties_sw_revC.csv"
Private Const LOG_NAME As String = "rebuild_log_revC.txt"
Private Const NOTE_ASSEMBLY As String = "MANUAL for the assembly only"

' Comparison tolerances against the reference CSV.
Private Const TOL_MASS_REL As Double = 0.005      ' 0.5 % of the mass
Private Const TOL_COM_M As Double = 0.0005        ' 0.5 mm
Private Const TOL_MOMENT_REL As Double = 0.01     ' 1 % of each moment
Private Const TOL_PRODUCT_REL As Double = 0.01    ' 1 % of the largest moment
Private Const TOL_ABS_INERTIA As Double = 0.00000001 ' 1e-8 kg*m^2 floor

' swInConfigurationOpts_e.swThisConfiguration (used through late binding).
Private Const SW_THIS_CONFIGURATION As Long = 1

Private Const KIND_BASE As Integer = 0      ' import and save only
Private Const KIND_LINK As Integer = 1      ' 6061-T6
Private Const KIND_OVERRIDE As Integer = 2  ' Override Mass

Private Const NPARTS As Integer = 15

Private Type PartSpec
    Name As String
    Kind As Integer
    CsZ As Double            ' CS_LINK origin z [m]; x = y = 0
    CsvLink As String        ' "link" column of the CSV row
    Ref(0 To 9) As Double    ' reference: mass, com x y z, Ixx Iyy Izz Iyz Ixz Ixy (TENSOR sign)
End Type

Private Type PartResult
    Done As Boolean          ' row measured and written to the CSV
    Status As String         ' PASS, CHECK or FAIL
    Detail As String
    Vals(0 To 9) As Double   ' measured: mass, com x y z, Lxx Lyy Lzz Lyz Lxz Lxy (SOLIDWORKS sign)
End Type

Private swApp As SldWorks.SldWorks
Private specs(1 To NPARTS) As PartSpec
Private results(1 To NPARTS) As PartResult
Private logFile As Integer

Sub main()
    Dim stepDir As String, outDir As String, i As Integer
    Dim nPass As Integer, nCheck As Integer, nFail As Integer
    Dim movingMass As Double, msg As String

    Set swApp = Application.SldWorks
    InitSpecs

    If swApp.GetDocumentCount > 0 Then
        If MsgBox("Documents are open in SolidWorks. Parts with the same names " & _
                  "must be closed first." & vbCrLf & vbCrLf & "Continue anyway?", _
                  vbYesNo + vbExclamation, "RebuildRevC") <> vbYes Then Exit Sub
    End If

    stepDir = AskFolder("Folder with the rev C STEP files (base.step, link1_waist.step, ...):", _
                        DefaultStepDir())
    If stepDir = "" Then Exit Sub
    If Dir(stepDir & "\link1_waist.step") = "" Then
        MsgBox "link1_waist.step was not found in" & vbCrLf & stepDir, vbCritical, "RebuildRevC"
        Exit Sub
    End If
    outDir = AskFolder("Output folder for the .SLDPRT files, the CSV and the log " & _
                       "(created if missing):", DefaultOutDir(stepDir))
    If outDir = "" Then Exit Sub
    EnsureFolder outDir

    logFile = FreeFile
    Open outDir & "\" & LOG_NAME For Output As #logFile
    LogLine "RebuildRevC " & Format(Now, "yyyy-mm-dd hh:nn:ss")
    LogLine "STEP folder:   " & stepDir
    LogLine "Output folder: " & outDir
    LogLine "SolidWorks:    " & swApp.RevisionNumber
    LogLine ""

    For i = 1 To NPARTS
        ProcessPart i, stepDir, outDir
    Next i

    WriteCsv outDir & "\" & CSV_NAME

    LogLine ""
    LogLine "Summary"
    For i = 1 To NPARTS
        LogLine "  " & PadRight(specs(i).Name, 18) & PadRight(results(i).Status, 7) & results(i).Detail
        Select Case results(i).Status
            Case "PASS": nPass = nPass + 1
            Case "CHECK": nCheck = nCheck + 1
            Case Else: nFail = nFail + 1
        End Select
        If results(i).Done And specs(i).Kind <> KIND_BASE Then
            movingMass = movingMass + results(i).Vals(0)
        End If
    Next i
    LogLine "  Moving mass: " & Format(movingMass, "0.000") & " kg (reference 25.73 kg)"
    Close #logFile

    msg = "PASS " & nPass & ", CHECK " & nCheck & ", FAIL " & nFail & " of " & NPARTS & " parts." & _
          vbCrLf & "Moving mass " & Format(movingMass, "0.000") & " kg (reference 25.73 kg)." & _
          vbCrLf & vbCrLf & "CSV: " & outDir & "\" & CSV_NAME & _
          vbCrLf & "Log: " & outDir & "\" & LOG_NAME
    If nCheck + nFail > 0 Then msg = msg & vbCrLf & vbCrLf & "Read the log for the CHECK/FAIL parts."
    MsgBox msg, IIf(nCheck + nFail > 0, vbExclamation, vbInformation), "RebuildRevC"
End Sub

' ---- One part ---------------------------------------------------------------
Private Sub ProcessPart(ByVal i As Integer, ByVal stepDir As String, ByVal outDir As String)
    Dim swModel As SldWorks.ModelDoc2
    Dim xf As SldWorks.MathTransform
    Dim stepPath As String, partPath As String, title As String
    Dim lErr As Long, lWarn As Long, issue As String
    Dim meas() As Double, k As Integer, diff As String

    On Error GoTo Failed
    results(i).Status = "FAIL"
    stepPath = stepDir & "\" & specs(i).Name & ".step"
    partPath = outDir & "\" & specs(i).Name & ".SLDPRT"
    LogLine "== " & specs(i).Name

    If Not OVERWRITE_PARTS And Dir(partPath) <> "" Then
        Set swModel = swApp.OpenDoc6(partPath, swDocPART, swOpenDocOptions_Silent, "", lErr, lWarn)
        If swModel Is Nothing Then
            Fail i, "could not open existing " & partPath & " (error " & lErr & ")": Exit Sub
        End If
        title = swModel.GetTitle
        LogLine "  opened existing " & partPath
    Else
        Set swModel = ImportStep(stepPath, issue)
        If swModel Is Nothing Then Fail i, issue: Exit Sub
        title = swModel.GetTitle
        If Not swModel.Extension.SaveAs(partPath, swSaveAsCurrentVersion, _
                swSaveAsOptions_Silent, Nothing, lErr, lWarn) Then
            Fail i, "SaveAs " & partPath & " failed (error " & lErr & ")": GoTo Cleanup
        End If
        LogLine "  imported and saved as " & partPath
        title = swModel.GetTitle              ' the title changes with SaveAs
    End If

    If specs(i).Kind = KIND_BASE Then
        results(i).Status = "PASS"
        results(i).Detail = "imported (no CS_LINK, not in the CSV)"
        GoTo Cleanup
    End If

    ' CS_LINK
    Set xf = EnsureCsLink(swModel, specs(i).CsZ, issue)
    If xf Is Nothing Then Fail i, issue: GoTo Cleanup

    ' Material or mass override
    If specs(i).Kind = KIND_LINK Then
        issue = ApplyMaterial(swModel)
    Else
        issue = ApplyMassOverride(swModel, specs(i).Ref(0))
    End If
    swModel.ForceRebuild3 False
    If Not SavePart(swModel, partPath) Then
        issue = IIf(issue = "", "", issue & "; ") & _
                "MANUAL: the part could not be saved; save it by hand (File > Save)"
    End If

    ' Measure and compare
    ReDim meas(0 To 9)
    If Not Measure(swModel, xf, meas) Then
        Fail i, "mass properties relative to " & CS_NAME & " could not be computed": GoTo Cleanup
    End If
    If specs(i).Kind = KIND_OVERRIDE Then ScaleToMass meas, specs(i).Ref(0)
    For k = 0 To 9: results(i).Vals(k) = meas(k): Next k
    results(i).Done = True
    LogMeasured i
    diff = CompareWithReference(i)
    If diff = "" And Left(issue, Len(NOTE_ASSEMBLY)) = NOTE_ASSEMBLY And _
            InStr(issue, "could not be saved") = 0 Then
        ' Values are right; only the stored override in the part is missing.
        results(i).Status = "PASS"
        results(i).Detail = "matches the reference; " & issue
        LogLine "  PASS (" & issue & ")"
        GoTo Cleanup
    End If
    If issue <> "" Then diff = issue & IIf(diff = "", "", "; " & diff)
    If diff = "" Then
        results(i).Status = "PASS"
        results(i).Detail = "matches the reference"
    Else
        results(i).Status = "CHECK"
        results(i).Detail = diff
    End If
    LogLine "  " & results(i).Status & IIf(diff = "", "", ": " & diff)

Cleanup:
    On Error Resume Next
    If CLOSE_PARTS And title <> "" Then swApp.CloseDoc title
    Exit Sub

Failed:
    Fail i, "VBA error " & Err.Number & ": " & Err.Description
    Resume Cleanup
End Sub

Private Function ImportStep(ByVal stepPath As String, ByRef issue As String) As SldWorks.ModelDoc2
    Dim impData As Object, swModel As SldWorks.ModelDoc2
    Dim swPart As SldWorks.PartDoc, vBodies As Variant, lErr As Long

    If Dir(stepPath) = "" Then issue = "STEP file not found: " & stepPath: Exit Function
    Set impData = swApp.GetImportFileData(stepPath)
    Set swModel = swApp.LoadFile4(stepPath, "r", impData, lErr)
    If swModel Is Nothing Then
        issue = "import of " & stepPath & " failed (error " & lErr & ")": Exit Function
    End If
    If swModel.GetType <> swDocPART Then
        issue = stepPath & " opened as an assembly, not a part. Open the per-part STEP " & _
                "files, not Robot_7DOF_ZeroPose_revC.step."
        swApp.CloseDoc swModel.GetTitle
        Exit Function
    End If
    Set swPart = swModel
    vBodies = swPart.GetBodies2(swSolidBody, True)
    If IsEmpty(vBodies) Then
        issue = stepPath & " imported without a solid body"
        swApp.CloseDoc swModel.GetTitle
        Exit Function
    End If
    If UBound(vBodies) > 0 Then
        LogLine "  WARNING: " & (UBound(vBodies) + 1) & " solid bodies (one expected)"
    End If
    Set ImportStep = swModel
End Function

' Adds CS_LINK at (0, 0, z) if it does not exist yet, then checks it.
Private Function EnsureCsLink(swModel As SldWorks.ModelDoc2, ByVal z As Double, _
                              ByRef issue As String) As SldWorks.MathTransform
    Dim xf As SldWorks.MathTransform, d As Variant, k As Integer
    Dim skMgr As SldWorks.SketchManager, skPt As SldWorks.SketchPoint
    Dim skFeat As SldWorks.Feature, csFeat As SldWorks.Feature
    Dim selData As SldWorks.SelectData, selMgr As SldWorks.SelectionMgr
    Dim oldAddToDB As Boolean, selected As Boolean

    Set xf = swModel.Extension.GetCoordinateSystemTransformByName(CS_NAME)
    If xf Is Nothing Then
        swModel.ClearSelection2 True
        Set skMgr = swModel.SketchManager
        oldAddToDB = skMgr.AddToDB
        skMgr.AddToDB = True                  ' no snapping to the body
        skMgr.Insert3DSketch True             ' enter 3D sketch
        Set skPt = skMgr.CreatePoint(0#, 0#, z)
        skMgr.Insert3DSketch True             ' exit 3D sketch
        skMgr.AddToDB = oldAddToDB
        If skPt Is Nothing Then issue = "could not create the CS_LINK sketch point": Exit Function
        Set skFeat = swModel.FeatureByPositionReverse(0)
        If Not skFeat Is Nothing Then skFeat.Name = CS_POINT_SKETCH

        ' Select only the point (mark 1 = origin), no axis selections.
        swModel.ClearSelection2 True
        Set selMgr = swModel.SelectionManager
        Set selData = selMgr.CreateSelectData
        selData.Mark = 1
        selected = skPt.Select4(False, selData)
        If Not selected Then
            selected = swModel.Extension.SelectByID2("", "EXTSKETCHPOINT", 0#, 0#, z, _
                                                     False, 1, Nothing, 0)
        End If
        If Not selected Then issue = "could not select the CS_LINK sketch point": Exit Function

        Set csFeat = swModel.FeatureManager.InsertCoordinateSystem(False, False, False)
        swModel.ClearSelection2 True
        If csFeat Is Nothing Then issue = "InsertCoordinateSystem failed": Exit Function
        csFeat.Name = CS_NAME
        Set xf = swModel.Extension.GetCoordinateSystemTransformByName(CS_NAME)
        If xf Is Nothing Then issue = "CS_LINK was created but cannot be read back": Exit Function
        LogLine "  added " & CS_NAME & " at (0, 0, " & Format(z * 1000#, "0") & ") mm"
    Else
        LogLine "  " & CS_NAME & " already present, checking it"
    End If

    ' ArrayData: 0..8 rotation, 9..11 translation [m], 12 scale.
    d = xf.ArrayData
    For k = 0 To 8
        If Abs(d(k) - IIf(k = 0 Or k = 4 Or k = 8, 1#, 0#)) > 0.000001 Then
            issue = CS_NAME & " axes are not parallel to the part axes; delete it and re-run"
            Exit Function
        End If
    Next k
    If Abs(d(9)) > 0.0000001 Or Abs(d(10)) > 0.0000001 Or Abs(d(11) - z) > 0.0000001 Then
        issue = CS_NAME & " origin is at (" & Format(d(9) * 1000#, "0.000") & ", " & _
                Format(d(10) * 1000#, "0.000") & ", " & Format(d(11) * 1000#, "0.000") & _
                ") mm, expected (0, 0, " & Format(z * 1000#, "0") & "); delete it and re-run"
        Exit Function
    End If
    Set EnsureCsLink = xf
End Function

' Links: 6061-T6. Returns "" or a description of what to fix by hand.
Private Function ApplyMaterial(swModel As SldWorks.ModelDoc2) As String
    Dim swPart As SldWorks.PartDoc, cfg As String, db As String, got As String
    Dim mp As SldWorks.MassProperty2, rho As Double

    Set swPart = swModel
    cfg = swModel.ConfigurationManager.ActiveConfiguration.Name
    swPart.SetMaterialPropertyName2 cfg, MAT_DB, MAT_NAME
    swModel.ForceRebuild3 False
    got = swPart.GetMaterialPropertyName2(cfg, db)
    LogLine "  material: " & IIf(got = "", "(none)", got & " [" & db & "]")

    Set mp = swModel.Extension.CreateMassProperty2
    mp.UseSystemUnits = True
    If mp.Volume > 0 Then rho = mp.Mass / mp.Volume
    LogLine "  density: " & Format(rho, "0.0") & " kg/m^3"
    If Abs(rho - DENSITY_KG_M3) > 0.5 Then
        ApplyMaterial = "MANUAL: Edit Material > " & MAT_NAME & " (density is " & _
                        Format(rho, "0.0") & " kg/m^3; 2700 expected)"
    End If
End Function

' Actuators and torch: Override Mass only. Returns "" or what to fix by hand.
' The override API differs between SOLIDWORKS versions, so several calls are
' tried through late binding and the result is checked by measuring the mass:
'   A. IMassProperty2.GetOverrideOptions -> IMassPropertyOverrideOptions
'      (SOLIDWORKS 2020 and later);
'   B. the legacy IMassProperty (ModelDocExtension.CreateMassProperty).
' If neither takes effect, the exported row is still correct: Measure's
' caller scales mass and inertia to the datasheet mass, which is exactly what
' Override Mass does with CoM and inertia left free (uniform density).
Private Function ApplyMassOverride(swModel As SldWorks.ModelDoc2, ByVal massKg As Double) As String
    Dim mp2 As Object, opts As Object, mp1 As Object, m As Double, how As String

    m = MassNow(swModel)
    If Abs(m - massKg) <= 0.0001 * massKg Then
        LogLine "  mass override already in place (" & Format(m, "0.0000") & " kg)"
        Exit Function
    End If

    On Error Resume Next
    ' A. IMassPropertyOverrideOptions
    Set mp2 = swModel.Extension.CreateMassProperty2
    Set opts = Nothing
    Set opts = mp2.GetOverrideOptions
    If Err.Number = 0 And Not opts Is Nothing Then
        opts.OverrideMass = True
        Err.Clear
        opts.SetOverrideMassValue massKg
        If Err.Number <> 0 Then Err.Clear: opts.SetOverrideMassValue massKg, SW_THIS_CONFIGURATION, Empty
        Err.Clear
        opts.OverrideMass = True
        mp2.SetOverrideOptions opts           ' commit, where the API has it
        Err.Clear
        mp2.Recalculate
    End If
    Err.Clear
    On Error GoTo 0
    swModel.ForceRebuild3 False
    m = MassNow(swModel)
    how = "IMassPropertyOverrideOptions"

    ' B. legacy IMassProperty
    If Abs(m - massKg) > 0.0001 * massKg Then
        On Error Resume Next
        Set mp1 = Nothing
        Set mp1 = swModel.Extension.CreateMassProperty
        If Err.Number = 0 And Not mp1 Is Nothing Then
            mp1.OverrideMass = True
            Err.Clear
            mp1.SetOverrideMassValue massKg
            If Err.Number <> 0 Then Err.Clear: mp1.SetOverrideMassValue massKg, SW_THIS_CONFIGURATION, Empty
            Err.Clear
            mp1.OverrideMass = True
        End If
        Err.Clear
        On Error GoTo 0
        swModel.ForceRebuild3 False
        m = MassNow(swModel)
        how = "IMassProperty"
    End If

    If Abs(m - massKg) <= 0.0001 * massKg Then
        LogLine "  mass override " & Format(massKg, "0.000") & " kg applied (" & how & ")"
    Else
        LogLine "  mass override not applied through the API (part mass " & _
                Format(m, "0.0000") & " kg); exported row scaled to " & Format(massKg, "0.000") & " kg"
        ApplyMassOverride = NOTE_ASSEMBLY & " (the CSV row is already scaled): " & _
                            "Mass Properties > Override Mass Properties > Override mass = " & _
                            Format(massKg, "0.00") & " kg, CoM and inertia not overridden"
    End If
End Function

Private Function MassNow(swModel As SldWorks.ModelDoc2) As Double
    Dim mp As SldWorks.MassProperty2
    Set mp = swModel.Extension.CreateMassProperty2
    If mp Is Nothing Then Exit Function
    mp.UseSystemUnits = True
    MassNow = mp.Mass
End Function

' Uniform scaling to the target mass: CoM unchanged, inertia x (target/mass).
' Equivalent to Override Mass with CoM and inertia left free.
Private Sub ScaleToMass(v() As Double, ByVal massKg As Double)
    Dim f As Double, k As Integer
    If v(0) <= 0 Then Exit Sub
    If Abs(v(0) - massKg) <= 0.0001 * massKg Then Exit Sub
    f = massKg / v(0)
    v(0) = massKg
    For k = 4 To 9
        v(k) = v(k) * f
    Next k
End Sub

' Saves the part in place. Success is judged by the file on disk: in
' SOLIDWORKS 2026 Save3 returns False with error 0 although it does write
' the file (CS_LINK added in one run was present in the next).
Private Function SavePart(swModel As SldWorks.ModelDoc2, ByVal partPath As String) As Boolean
    Dim before As Date, lErr As Long, lWarn As Long, ok As Boolean, t As Single

    On Error Resume Next
    before = FileDateTime(partPath)
    On Error GoTo 0
    ' FileDateTime has 1 s resolution: if the file was written in the last
    ' 2 s (fresh import), wait so that a new write is visible.
    If DateDiff("s", before, Now) < 2 Then
        t = Timer
        Do While Abs(Timer - t) < 2.1
            DoEvents
        Loop
    End If
    If swModel.IsOpenedReadOnly Then
        LogLine "  WARNING: the part is open read-only (is it open elsewhere?)"
    End If
    ok = swModel.Save3(swSaveAsOptions_Silent, lErr, lWarn)
    If FileChanged(partPath, before) Then
        LogLine "  saved (file updated on disk" & IIf(ok, "", "; Save3 returned False, errors " & _
                lErr & ", warnings " & lWarn) & ")"
        SavePart = True
        Exit Function
    End If
    LogLine "  Save3 did not update the file (returned " & ok & ", errors " & lErr & _
            ", warnings " & lWarn & "); trying SaveAs"
    ok = swModel.Extension.SaveAs(partPath, swSaveAsCurrentVersion, _
                                  swSaveAsOptions_Silent, Nothing, lErr, lWarn)
    If FileChanged(partPath, before) Then
        LogLine "  saved with SaveAs (file updated on disk)"
        SavePart = True
    Else
        LogLine "  NOT saved: the file on disk did not change (SaveAs returned " & ok & _
                ", errors " & lErr & ", warnings " & lWarn & ")"
    End If
End Function

Private Function FileChanged(ByVal path As String, ByVal before As Date) As Boolean
    On Error Resume Next
    FileChanged = (FileDateTime(path) <> before)
End Function

' Mass properties relative to CS_LINK, SI units.
' IMassProperty2.SetCoordinateSystem fails in some SOLIDWORKS versions, so
' the values are measured in the part frame and shifted: EnsureCsLink has
' already checked that CS_LINK's axes are parallel to the part axes, so the
' inertia about the CoM aligned with CS_LINK equals the one aligned with the
' part axes, and only the CoM moves by the CS_LINK origin.
Private Function Measure(swModel As SldWorks.ModelDoc2, xf As SldWorks.MathTransform, _
                         v() As Double) As Boolean
    Dim mp As SldWorks.MassProperty2, mpLate As Object
    Dim vCom As Variant, vI As Variant, d As Variant

    Set mp = swModel.Extension.CreateMassProperty2
    If mp Is Nothing Then LogLine "  CreateMassProperty2 returned Nothing": Exit Function
    mp.UseSystemUnits = True                  ' kg, m, kg*m^2
    mp.IncludeHiddenBodiesOrComponents = False
    Set mpLate = mp
    On Error Resume Next
    mpLate.Recalculate
    On Error GoTo 0
    If mp.Mass <= 0 Then LogLine "  mass is zero (rebuild errors?)": Exit Function

    vCom = mp.CenterOfMass                    ' part frame
    ' 0 = about the CoM, aligned with the output (here: part) coordinate system.
    ' Order: Lxx Lxy Lxz Lyx Lyy Lyz Lzx Lzy Lzz (as SolidWorks prints them).
    vI = mp.GetMomentOfInertia(0)
    d = xf.ArrayData                          ' 9..11: CS_LINK origin [m]
    v(0) = mp.Mass
    v(1) = vCom(0) - d(9): v(2) = vCom(1) - d(10): v(3) = vCom(2) - d(11)
    v(4) = vI(0): v(5) = vI(4): v(6) = vI(8)  ' Lxx Lyy Lzz
    v(7) = vI(5): v(8) = vI(2): v(9) = vI(1)  ' Lyz Lxz Lxy
    Measure = True
End Function

' Returns "" if the row matches CAD/mass_properties.csv, otherwise what differs.
Private Function CompareWithReference(ByVal i As Integer) As String
    Dim r() As Double, v() As Double, k As Integer, s As String
    Dim names As Variant, maxMoment As Double, expected As Double, tol As Double

    names = Array("mass", "com_x", "com_y", "com_z", "Lxx", "Lyy", "Lzz", "Lyz", "Lxz", "Lxy")
    ReDim r(0 To 9): ReDim v(0 To 9)
    For k = 0 To 9
        r(k) = specs(i).Ref(k): v(k) = results(i).Vals(k)
    Next k

    If Abs(v(0) - r(0)) > TOL_MASS_REL * r(0) Then s = AddDiff(s, names(0), v(0), r(0))
    For k = 1 To 3
        If Abs(v(k) - r(k)) > TOL_COM_M Then s = AddDiff(s, names(k), v(k), r(k))
    Next k
    If Abs(v(3) - r(3) - specs(i).CsZ) < 0.002 And specs(i).CsZ > 0 Then
        s = s & " (CoM z is off by the CS_LINK height: values relative to the part origin?)"
    End If
    For k = 4 To 6
        If Abs(v(k) - r(k)) > TOL_MOMENT_REL * r(k) + TOL_ABS_INERTIA Then
            s = AddDiff(s, names(k), v(k), r(k))
        End If
        If r(k) > maxMoment Then maxMoment = r(k)
    Next k
    ' Reference products are tensor elements; SolidWorks prints the opposite sign.
    For k = 7 To 9
        expected = -r(k)
        tol = TOL_PRODUCT_REL * maxMoment + TOL_ABS_INERTIA
        If Abs(v(k) - expected) > tol Then
            If Abs(v(k) + expected) <= tol And Abs(expected) > tol Then
                s = AddDiff(s, names(k) & " (sign flipped)", v(k), expected)
            Else
                s = AddDiff(s, names(k), v(k), expected)
            End If
        End If
    Next k
    CompareWithReference = s
End Function

Private Function AddDiff(ByVal s As String, ByVal what As String, _
                         ByVal got As Double, ByVal ref As Double) As String
    AddDiff = IIf(s = "", "", s & "; ") & what & " = " & Sci(got) & " (reference " & Sci(ref) & ")"
End Function

' ---- Output -------------------------------------------------------------------
Private Sub WriteCsv(ByVal path As String)
    Dim f As Integer, i As Integer, k As Integer, rowText As String, note As String

    f = FreeFile
    Open path For Output As #f
    Print #f, "# SolidWorks rebuild of reference CAD revision C (Route A, STEP import)."
    Print #f, "# Written by CAD/macros/RebuildRevC.bas on " & Format(Now, "yyyy-mm-dd hh:nn") & _
              " with SolidWorks " & swApp.RevisionNumber & "."
    Print #f, "# Frame: CS_LINK of each link. Inertia about each row's own CoM, aligned with"
    Print #f, "# CS_LINK. Units: SI (csv_units = 'si'). Products of inertia AS SOLIDWORKS"
    Print #f, "# PRINTS THEM (+integral xy dm): import with csv_products = 'solidworks'."
    Print #f, "link,component,mass,com_x,com_y,com_z,Ixx,Iyy,Izz,Iyz,Ixz,Ixy,notes"
    For i = 1 To NPARTS
        If results(i).Done Then
            rowText = specs(i).CsvLink & "," & specs(i).Name
            For k = 0 To 9
                rowText = rowText & "," & Sci(results(i).Vals(k))
            Next k
            If specs(i).Kind = KIND_LINK Then
                note = "SW rev C import; " & MAT_NAME
            Else
                note = "SW rev C import; override mass " & Format(specs(i).Ref(0), "0.00") & " kg"
            End If
            If results(i).Status <> "PASS" Then note = note & "; CHECK against reference (see log)"
            Print #f, rowText & "," & note
        End If
    Next i
    Close #f
    LogLine "Wrote " & path
End Sub

Private Sub LogMeasured(ByVal i As Integer)
    Dim v() As Double, k As Integer
    ReDim v(0 To 9)
    For k = 0 To 9: v(k) = results(i).Vals(k): Next k
    LogLine "  mass " & Sci(v(0)) & " kg; CoM (" & Sci(v(1)) & ", " & Sci(v(2)) & ", " & _
            Sci(v(3)) & ") m"
    LogLine "  Lxx Lyy Lzz " & Sci(v(4)) & " " & Sci(v(5)) & " " & Sci(v(6)) & _
            "; Lyz Lxz Lxy " & Sci(v(7)) & " " & Sci(v(8)) & " " & Sci(v(9)) & " kg*m^2"
End Sub

Private Sub Fail(ByVal i As Integer, ByVal why As String)
    results(i).Status = "FAIL"
    results(i).Detail = why
    LogLine "  FAIL: " & why
End Sub

Private Sub LogLine(ByVal s As String)
    Debug.Print s
    If logFile <> 0 Then Print #logFile, s
End Sub

' ---- Folders ------------------------------------------------------------------
Private Function AskFolder(ByVal prompt As String, ByVal defaultValue As String) As String
    Dim s As String
    s = Trim(InputBox(prompt, "RebuildRevC", defaultValue))
    Do While Len(s) > 3 And Right(s, 1) = "\"
        s = Left(s, Len(s) - 1)
    Loop
    AskFolder = s
End Function

' <repo>\CAD\step\revC when the macro is saved in <repo>\CAD\macros.
Private Function DefaultStepDir() As String
    Dim cadDir As String
    cadDir = ParentFolder(StripSlash(swApp.GetCurrentMacroPathFolder))
    If cadDir <> "" Then
        If Dir(cadDir & "\step\revC\link1_waist.step") <> "" Then
            DefaultStepDir = cadDir & "\step\revC"
        End If
    End If
End Function

' <repo>\CAD\solidworks\revC next to <repo>\CAD\step\revC (not committed).
Private Function DefaultOutDir(ByVal stepDir As String) As String
    Dim p As String
    p = ParentFolder(ParentFolder(stepDir))
    If p = "" Then p = stepDir
    DefaultOutDir = p & "\solidworks\revC"
End Function

Private Function StripSlash(ByVal p As String) As String
    If Right(p, 1) = "\" Then p = Left(p, Len(p) - 1)
    StripSlash = p
End Function

Private Function ParentFolder(ByVal p As String) As String
    Dim k As Long
    k = InStrRev(p, "\")
    If k > 1 Then ParentFolder = Left(p, k - 1)
End Function

Private Sub EnsureFolder(ByVal p As String)
    Dim parent As String
    If Len(p) <= 3 Then Exit Sub              ' drive root
    If Dir(p, vbDirectory) <> "" Then Exit Sub
    parent = ParentFolder(p)
    If parent <> "" Then EnsureFolder parent
    MkDir p
End Sub

' ---- Formatting -----------------------------------------------------------------
Private Function Sci(ByVal x As Double) As String
    ' Locale-independent number (always a '.' decimal separator).
    Sci = Replace(Format(x, "0.000000000E+00"), ",", ".")
End Function

Private Function PadRight(ByVal s As String, ByVal n As Integer) As String
    If Len(s) >= n Then PadRight = s & " " Else PadRight = s & Space(n - Len(s))
End Function

' ---- Part table -------------------------------------------------------------------
' Reference values: CAD/mass_properties.csv (rev C, 2026-11-29), SI, products
' as TENSOR elements. CS_LINK origins: SOLIDWORKS_REBUILD_revC.md section 5.
Private Sub InitSpecs()
    SetSpec 1, "base", KIND_BASE, 0#, "", "0 0 0 0 0 0 0 0 0 0"
    SetSpec 2, "link1_waist", KIND_LINK, 0.3, "link1_waist", _
        "4.43925287 0 0.0229078457 -0.151166266 0.0344940378 0.0328044828 0.0169353413 -0.0030077251 0 0"
    SetSpec 3, "link2_shoulder", KIND_LINK, 0.3, "link2_shoulder", _
        "3.41890361 0 -0.0795658936 0.109704435 0.0582086143 0.0582486853 0.00721948744 0.00524731771 0 0"
    SetSpec 4, "link3_elbow", KIND_LINK, 0.65, "link3_elbow", _
        "2.29614425 0 0 0.0800527483 0.0197315955 0.0198650116 0.0027644975 0 0 0"
    SetSpec 5, "link4_twist", KIND_LINK, 1#, "link4_twist", _
        "0.875187377 0 0.00725604615 -0.0658306261 0.00425311005 0.00106024573 0.00358806135 -0.000322794808 0 0"
    SetSpec 6, "link5_wrist_in", KIND_LINK, 1#, "link5_wrist_in", _
        "0.234631915 0 0 0 0.000396455067 0.000306207286 0.000692486613 0 0 0"
    SetSpec 7, "link6_wrist_out", KIND_LINK, 1#, "link6_wrist_out", _
        "0.222355823 0 0 0 0.000145608028 0.000172171432 0.000194984808 0 0 0"
    SetSpec 8, "link7_tool", KIND_LINK, 1#, "link7_tool", _
        "0.129779193 0 0 0.0849705882 7.87020616e-05 7.87020616e-05 3.70252402e-05 0 0 0"
    SetSpec 9, "torch", KIND_OVERRIDE, 1#, "link7_tool", _
        "2.25 0 0 0.122349659 0.000385782354 0.000385782354 0.000255499064 0 0 0"
    SetSpec 10, "actuator_J2", KIND_OVERRIDE, 0.3, "link1_waist", _
        "4.8 0 0.055 0 0.0120475 0.014415 0.0120475 0 0 0"
    SetSpec 11, "actuator_J3", KIND_OVERRIDE, 0.3, "link2_shoulder", _
        "4.8 0 -0.0985 0.35 0.0120475 0.014415 0.0120475 0 0 0"
    SetSpec 12, "actuator_J4", KIND_OVERRIDE, 0.65, "link3_elbow", _
        "0.62 0 0 0.2175 0.000357791667 0.000357791667 0.000279 0 0 0"
    SetSpec 13, "actuator_J5", KIND_OVERRIDE, 1#, "link4_twist", _
        "0.62 0 0.1405 0 0.000357791667 0.000279 0.000357791667 0 0 0"
    SetSpec 14, "actuator_J6", KIND_OVERRIDE, 1#, "link5_wrist_in", _
        "0.62 -0.0935 0 0 0.000279 0.000357791667 0.000357791667 0 0 0"
    SetSpec 15, "actuator_J7", KIND_OVERRIDE, 1#, "link6_wrist_out", _
        "0.4 0 0 0 0.0001825 0.0001825 0.000125 0 0 0"
End Sub

Private Sub SetSpec(ByVal i As Integer, ByVal partName As String, ByVal kind As Integer, _
                    ByVal csZ As Double, ByVal csvLink As String, ByVal ref As String)
    Dim parts As Variant, k As Integer
    specs(i).Name = partName
    specs(i).Kind = kind
    specs(i).CsZ = csZ
    specs(i).CsvLink = csvLink
    parts = Split(ref, " ")
    For k = 0 To 9
        specs(i).Ref(k) = Val(parts(k))       ' Val always uses '.' as decimal separator
    Next k
End Sub
