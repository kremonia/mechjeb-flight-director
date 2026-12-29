#!/usr/bin/env bash
# Build MechJebFlightDirector.dll against the vanilla KSP managed assemblies and installed MechJeb2.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
KSP="${KSP_DIR:-C:/Games/Kerbal Space Program - vanilla}"
MJ="${MJ_PLUGINS:-C:/Games/Kerbal Space Program/GameData/MechJeb2/Plugins}"
MANAGED="$KSP/KSP_x64_Data/Managed"
CSC="${CSC_DLL:-C:/Program Files/dotnet/sdk/10.0.404/Roslyn/bincore/csc.dll}"
mkdir -p "$ROOT/bin"
cd "$ROOT"
MSYS_NO_PATHCONV=1 dotnet "$CSC" /noconfig /target:library /nostdlib+ /langversion:8.0 /codepage:65001 \
  /platform:AnyCPU /optimize+ /debug- /deterministic+ /filealign:512 /warn:4 /out:bin/MechJebFlightDirector.dll \
  /reference:"$MANAGED/Assembly-CSharp.dll" \
  /reference:"$MANAGED/Assembly-CSharp-firstpass.dll" \
  /reference:"$MANAGED/mscorlib.dll" \
  /reference:"$MANAGED/System.dll" \
  /reference:"$MANAGED/System.Core.dll" \
  /reference:"$MANAGED/UnityEngine.CoreModule.dll" \
  /reference:"$MANAGED/UnityEngine.IMGUIModule.dll" \
  /reference:"$MANAGED/UnityEngine.InputLegacyModule.dll" \
  /reference:"$MANAGED/UnityEngine.PhysicsModule.dll" \
  /reference:"$MANAGED/UnityEngine.TextRenderingModule.dll" \
  /reference:"$MJ/MechJeb2.dll" \
  /reference:"$MJ/MechJebLib.dll" \
  /reference:"$MJ/MechJebLibBindings.dll" \
  /reference:"$MJ/alglib.dll" \
  $(find src -name '*.cs' -print | sort)
echo "Built $ROOT/bin/MechJebFlightDirector.dll"
