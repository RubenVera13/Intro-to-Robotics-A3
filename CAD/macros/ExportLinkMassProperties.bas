Attribute VB_Name = "ExportLinkMassProperties"
' ExportLinkMassProperties - SolidWorks VBA macro (optional helper).
'
' Appends one row in the CAD/mass_properties.csv format for the active part
' or sub-assembly, measured in the coordinate system named CS_LINK, in SI
' units (kg, m, kg*m^2). Products of inertia are written exactly as
' SolidWorks reports them (+integral xy dm), which matches
' params.dynamics.cad.csv_products = 'solidworks' and csv_units = 'si'.
'
' Use: Tools > Macro > New, paste this module (or File > Import it in the
' VBA editor), save as ExportLinkMassProperties.swp, then run it with the
' link part open. It asks for the link name, a component name, and the CSV
' path.
'
' Verify once: run it on one part and compare every number with
' Tools > Evaluate > Mass Properties (output coordinate system CS_LINK,
' units kg and m). If they differ, trust the dialog and report the issue.

Option Explicit

Private Const CS_NAME As String = "CS_LINK"
Private Const HEADER As String = _
    "link,component,mass,com_x,com_y,com_z,Ixx,Iyy,Izz,Iyz,Ixz,Ixy,notes"

Sub main()
    Dim swApp As SldWorks.SldWorks
    Dim swModel As SldWorks.ModelDoc2
    Dim swXform As SldWorks.MathTransform
    Dim swMass As SldWorks.MassProperty2
    Dim vCom As Variant, vI As Variant
    Dim linkName As String, compName As String, csvPath As String
    Dim line As String, f As Integer, isNew As Boolean

    Set swApp = Application.SldWorks
    Set swModel = swApp.ActiveDoc
    If swModel Is Nothing Then
        MsgBox "Open the link part or sub-assembly first.": Exit Sub
    End If

    Set swXform = swModel.Extension.GetCoordinateSystemTransformByName(CS_NAME)
    If swXform Is Nothing Then
        MsgBox "No coordinate system named " & CS_NAME & " in this document.": Exit Sub
    End If

    linkName = InputBox("Link (link1_waist ... link7_tool):", "Link", "link1_waist")
    If linkName = "" Then Exit Sub
    compName = InputBox("Component name:", "Component", swModel.GetTitle)
    csvPath = InputBox("CSV file to append to:", "Output", _
        Left(swModel.GetPathName, InStrRev(swModel.GetPathName, "\")) & _
        "mass_properties.csv")
    If csvPath = "" Then Exit Sub

    Set swMass = swModel.Extension.CreateMassProperty2
    swMass.UseSystemUnits = True               ' kg, m, kg*m^2
    swMass.IncludeHiddenBodiesOrComponents = False
    If Not swMass.SetCoordinateSystem(swXform) Then
        MsgBox "Could not set the output coordinate system.": Exit Sub
    End If

    vCom = swMass.CenterOfMass
    ' 0 = swMassPropertyMomentAboutCenterOfMass: about the CoM, aligned with
    ' the output coordinate system. Order: Lxx Lxy Lxz Lyx Lyy Lyz Lzx Lzy Lzz.
    vI = swMass.GetMomentOfInertia(0)

    line = linkName & "," & compName & "," & N(swMass.Mass) & "," & _
        N(vCom(0)) & "," & N(vCom(1)) & "," & N(vCom(2)) & "," & _
        N(vI(0)) & "," & N(vI(4)) & "," & N(vI(8)) & "," & _
        N(vI(5)) & "," & N(vI(2)) & "," & N(vI(1)) & "," & _
        "SW macro " & Format(Now, "yyyy-mm-dd")

    isNew = (Dir(csvPath) = "")
    f = FreeFile
    Open csvPath For Append As #f
    If isNew Then Print #f, HEADER
    Print #f, line
    Close #f
    MsgBox "Appended to " & csvPath & vbCrLf & line
End Sub

Private Function N(ByVal x As Double) As String
    ' Locale-independent number (always a '.' decimal separator).
    N = Replace(Format(x, "0.000000000E+00"), ",", ".")
End Function
