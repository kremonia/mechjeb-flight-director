# MechJeb Flight Director

MechJeb Flight Director is an add-on for **MechJeb2** for Kerbal Space Program 1.12.x. It adds two windows to MechJeb:

- **Flight Director** — a unified autopilot for VTOL, SSTO, plane and rotorcraft craft: take-off, hover, transition, cruise, NAV and landing, with per-craft settings and manual engine-role overrides.
- **Docking Alignment** — a docking aid with a live camera view from your docking port and DPAI-style alignment, position and velocity markers. It opens from MechJeb's Docking Autopilot panel.

> **Public beta (0.1.172).** Back up your save before using it in an existing career. Read [What works and what doesn't](#what-works-and-what-doesnt) below. Report bugs with `KSP.log`, the craft file and steps to reproduce.

## Requirements

- Kerbal Space Program **1.12.5** (1.12.x)
- **MechJeb2 2.15.2** (built and tested against this version)
- No extra parts on the craft
- No DPAI, no TCA dependency; this DLL does not require ModuleManager itself (install MechJeb2 as usual)

## Install

1. Install MechJeb2.
2. Copy the `GameData/MechJebFlightDirector` folder from the release zip into your KSP `GameData` folder.
3. Start KSP, open the MechJeb menu and choose **Flight Director** (available in flight and in the VAB/SPH). The **Docking Alignment** button appears under MechJeb's **Docking Autopilot** panel in flight.

## Flight Director

Open MechJeb → **Flight Director**. The window is compact: telemetry card, main action button, `Flight settings` and `Engines and class`.

### Flight flow

- `Autopilot On` arms the autopilot without taking off; `Take-off` starts the take-off.
- Ground take-off climbs vertically to **Take-off AGL**, then holds **Hover**. Runway take-off accelerates to **Lift-off speed (runway)**, rotates, climbs and then enters Hover (or Cruise for pure planes/rotorcraft).
- `Land` descends to touchdown and stops; stock gear is deployed. Gear is retracted automatically after take-off.
- `Hover` holds the current AGL; in Hover/Landing, manual translation uses the stock KSP Translation axes (X right / Y up / Z forward).
- `Cruise` accelerates to **Cruise speed**; `Go NAV` / `NAV Off` follows the stock KSP target/waypoint and automatically slows and transitions near the NAV point.
- `Heading` and `Pitch` buttons (`-5°`, `+5°`, `90°`, `0°`) adjust the target attitude.
- `Autopilot Off` stops the autopilot and restores engine states.

### Craft settings (VAB/SPH or flight)

Settings are saved with the craft:

- **Take-off AGL** (20–1000 m), **Transition speed** (30–500 m/s), **Lift-off speed (runway)** (20–200 m/s), **Cruise speed** (40–600 m/s)
- **NAV / translation speed** (5–100 m/s), **NAV min braking** (0.5–10 m/s²), **Hover at NAV point** (30–500 m), **Terrain clearance** (30–500 m)
- **Class**: `Auto`, `Rocket`, `Plane`, `SSTO`, `VTOL`
- **Engines and class**: click an engine row to cycle its role (`Auto`, `Lift`, `Cruise`, `Manual`), or use `Recompute roles from geometry`. Manual overrides are saved with the craft.

### Docking Alignment

In flight, open MechJeb's **Docking Autopilot** panel and press **Docking Alignment** underneath it.

- Select your own port and the target port with `<` / `>` (free, compatible ports are filtered; `Docked*` and `PreAttached` ports are excluded).
- Background: `View: Camera` shows a live view from your selected port along its docking axis; `View: Schematic` switches to a plain dark background. Markers stay the same in both modes.
- Markers: green CDI position lines, orange target-axis marker (ring and dot, or an edge arrow when outside ±20°), roll arc, two yellow transverse-velocity lines (±1.5 m/s, orange when clamped), orientation ticks and centre reticle.
- Readout strip: `DST`, signed `AXIAL` (± m/s; `+` closing, `−` separating), `X/Y` offset, `ROLL`, `YAW/PITCH`, `AXIS`.
- The window handles geometry and guidance display only; use manual translation or MechJeb's docking autopilot to actually dock.

### Diagnostics telemetry (off by default)

The CSV telemetry recorder is disabled by default. Enable **`Record telemetry (CSV diagnostics, global)`** in Flight Director → `Flight settings` only when collecting data for a bug report. The setting is global (stored in MechJeb's `mechjeb_settings_global.cfg`, not in the craft file). When enabled it writes `state.csv`, `engines.csv`, `rotors.csv` and `events.csv` under:

```
GameData/MechJebFlightDirector/telemetry/<YYYYMMDD_HHMMSS>_<craft>/
```

Turn it off again after collecting the data.

## What works and what doesn't

This is a public beta. Features are listed honestly by verification status for **0.1.172**:

### Verified in game

- **Docking Alignment window** — opens from MechJeb's Docking Autopilot panel; live camera, `View: Camera` / `View: Schematic`, CDI lines, axis marker, roll arc, two yellow velocity lines, readout strip, port cycling and status messages were used and verified in flight in 0.1.169–0.1.170. The 0.1.171 centre-alignment fix and the 0.1.172 telemetry toggle are built and unit/sim tested, but have not been re-flown in game yet.
- **Flight Director VTOL / rocket-class autopilot** — take-off, hover, landing, manual translation, Cruise and NAV were flown on VTOL test craft in earlier builds; the last in-game telemetry flight was 0.1.162. The 0.1.163–0.1.172 changes are covered by the `control_sim` harness (155 checks) and unit tests (`docking_geometry_test`: 39 checks), but the current build has not been fully re-flown.
- **UI and per-craft settings** — English interface, settings saved with the craft (VAB/SPH and flight), class override, engine role overrides, `Flight settings` folds.
- **Telemetry diagnostics** — implemented as opt-in and off by default (global checkbox in `Flight settings`); when enabled writes `state.csv`, `engines.csv`, `rotors.csv` and `events.csv`. Built and tested; not yet re-flown as 0.1.172.

### Experimental — may not work on every craft

- **Plane / SSTO runway take-off, transition and cruise** — implemented and checked in simulation, but earlier in-game builds exposed issues that were fixed; the current build has not been re-flown. Expect to tune `Lift-off speed (runway)`, `Transition speed` and engine roles, and support is experimental.
- **Breaking Ground rotorcraft** — supports the stock `ModuleRoboticServoRotor` collective (including the stock Quadtaxi KAL-coupled throttle case observed in telemetry), but in-game flight has not been re-verified on the current build. Other robotic parts (servos, hinges, pistons) and modded rotor/engine types are not controlled.
- **Automatic engine class/role detection** — works for standard layouts, but unusual or modded engine stacks may be misclassified. Use the `Class` override and click engine rows to set `Lift` / `Cruise` / `Manual`.
- **NAV / waypoint following and braking** — implemented with a speed profile, terrain guard and active braking; tuning is craft-dependent and not validated for every mass, thrust or control-authority combination.
- **Complex or unusual craft** — the logic is universal (no craft-specific constants), but may need manual class/role overrides or parameter tuning.

### Not supported / does not work

- **Reverse-thrust engines** are not handled.
- **Docking Alignment does not dock for you.** It is an alignment display and camera; the target vessel must be present/loaded and have free compatible docking ports. Use manual Translation or MechJeb's Docking Autopilot to dock. Roll is displayed but does not gate the `Aligned` verdict (KSP docking capture does not require roll alignment).
- **No orbit/ascent guidance, maneuver planner, autostage, warp control or interplanetary guidance** — use MechJeb's own modules for those.
- **Other versions / platforms untested** — only KSP 1.12.5, MechJeb2 2.15.2 and Windows were tested; other KSP/MechJeb2 versions, Linux/macOS, RSS/RO and modded engines are untested.
- **English UI only** — no language switching in this release.
- **No automatic cleanup of telemetry files** — if you enable recording, folders under `GameData/MechJebFlightDirector/telemetry/` accumulate until you delete them.

## Building from source

Requires a .NET SDK with Roslyn (`csc.dll`) and KSP 1.12.5 + MechJeb2 2.15.2 assemblies. Paths can be overridden with environment variables:

```bash
KSP_DIR="/path/to/Kerbal Space Program" \
MJ_PLUGINS="/path/to/Kerbal Space Program/GameData/MechJeb2/Plugins" \
CSC_DLL="/path/to/dotnet/sdk/.../Roslyn/bincore/csc.dll" \
./build.sh
```

Output: `bin/MechJebFlightDirector.dll`.

## Links

- Issues / feedback: https://github.com/kremonia/mechjeb-flight-director/issues
- Releases: https://github.com/kremonia/mechjeb-flight-director/releases

## License

GNU General Public License v3.0 (GPL-3.0) — see [LICENSE](LICENSE). Copyright (C) 2026 Alex (kremonia).

This add-on builds against and runs with MechJeb2, which is released under the GNU GPL version 3; MechJeb Flight Director is distributed under the same license. Source code is available in this repository.

MechJeb Flight Director is an independent add-on. MechJeb2 is developed by its own authors; the Docking Alignment layout is inspired by DPAI (no DPAI code or DLL is included or required).
