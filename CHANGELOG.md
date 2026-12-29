# Changelog

## 0.1.172 — first public beta

- CSV telemetry is now opt-in and off by default. Enable **Record telemetry (CSV diagnostics, global)** in Flight Director → `Flight settings` only for bug reports; the global setting is stored in `mechjeb_settings_global.cfg`.
- Docking Alignment: single 320×320 screen with `View: Camera` / `View: Schematic` background toggle, DPAI-style markers (CDI position lines, target-axis ring/arrow, roll arc, two yellow transverse-velocity lines), signed `AXIAL` closure speed and full readout strip.
- Docking Alignment camera/overlay centre fix: markers and reticle now align with the centre of the camera image; vertical ranges stop above the bottom readout strip.
- Full plugin UI translated to English; Docking Alignment opens from the button under MechJeb's Docking Autopilot panel.
- Flight Director autopilot for VTOL / SSTO / plane / rotorcraft: take-off, hover, transition, cruise, NAV and landing with per-craft settings and manual engine-role/class overrides.
- Breaking Ground rotor support and runway take-off support (experimental).
