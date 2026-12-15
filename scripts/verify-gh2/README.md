# Two-plugin Rhino 9 smoke test

Build both GH2 plugins in Release first. From the Motus.Grasshopper root on Windows with licensed Rhino 9 and Grasshopper 2 installed, run the compiled harness via the .NET host.

```powershell
$rhino = Join-Path $env:ProgramFiles "Rhino 9"
$env:PATH = "$rhino\System;$env:PATH"
dotnet build scripts/verify-gh2 -c Release "-p:Rhino9Dir=$rhino"
dotnet scripts/verify-gh2/bin/Release/net8.0-windows/VerifyGh2.dll "$rhino" bin/gh2/Release/net8.0 ../Motus.Bambino/bin/gh2/Release/net8.0
```

The first plugin directory takes precedence for shared assemblies. Use a candidate Motus build and a released-package Bambino build for the compatibility check. The harness creates an in-memory document and checks planning, preview data, waypoints, Bambino travel, invalid inputs and the migration review gate. It enables validation on a second solve and checks all three export payloads against the resulting verdict. It does not open a saved GH1 document or test viewport drawing.
