using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using UnityEngine;

namespace MuMech
{
    public partial class MechJebModuleFlightDirector : DisplayModule
    {
        private readonly Dictionary<string, string> stepperEdits = new Dictionary<string, string>();

protected override void WindowGUI(int windowID)
        {
            EnsureStyles();

            if (IsEditorScene())
            {
                DrawEditorGUI();
                base.WindowGUI(windowID);
                return;
            }
            if (Vessel == null) return;
            if (engineList.Count == 0) ScanEngines(false);

            GUILayout.BeginVertical(GUILayout.Width(320));

            // Header: mode + class badge
            GUILayout.BeginHorizontal();
            GUILayout.Label(ModeName(mode), titleStyle, GUILayout.Width(145));
            GUILayout.FlexibleSpace();
            FlightDirectorClass cls = GetEffectiveClass();
            string clsText = ClassName(cls) + (ClassOverride == FlightDirectorClass.Auto ? " · auto" : " · manual");
            GUILayout.Label(clsText, smallStyle);
            GUILayout.EndHorizontal();

            // Compact telemetry card
            GUILayout.BeginVertical(GUI.skin.box);
            GUILayout.BeginHorizontal();
            GUILayout.Label(string.Format(CultureInfo.InvariantCulture, "AGL {0:F0} / {1:F0} m", lastAgl, Math.Max(aglTarget, terrainGuardAgl)), smallStyle);
            GUILayout.FlexibleSpace();
            GUILayout.Label(string.Format(CultureInfo.InvariantCulture, "VSI {0:+0.0;-0.0} m/s", lastVs), smallStyle);
            GUILayout.EndHorizontal();
            GUILayout.BeginHorizontal();
            GUILayout.Label(string.Format(CultureInfo.InvariantCulture, "V {0:F0} m/s", lastSpeed), smallStyle);
            GUILayout.FlexibleSpace();
            GUILayout.Label(string.Format(CultureInfo.InvariantCulture, "TWR {0:F2}/{1:F2}", lastTwr, lastOpTwr), smallStyle);
            GUILayout.FlexibleSpace();
            GUILayout.Label(string.Format(CultureInfo.InvariantCulture, "L {0}↑ C {1}→", CountRole(FlightDirectorEngineRole.Lift), CountRole(FlightDirectorEngineRole.Cruise)), smallStyle);
            GUILayout.EndHorizontal();
            GUILayout.EndVertical();

            GUILayout.Space(2);

            if (mode == FlightDirectorMode.Idle)
            {
                GUI.backgroundColor = new Color(0.55f, 0.82f, 0.55f);
                if (GUILayout.Button("Autopilot On", bigButtonStyle))
                    ArmAutopilot();
                GUI.backgroundColor = Color.white;
                GUILayout.Label("Turn on the autopilot, then press Take-off.", smallStyle);
            }
            else if (mode == FlightDirectorMode.Armed)
            {
                GUI.backgroundColor = new Color(0.55f, 0.82f, 0.55f);
                if (GUILayout.Button("Take-off", bigButtonStyle))
                    StartTakeoff();
                GUI.backgroundColor = Color.white;
                GUILayout.BeginHorizontal();
                if (GUILayout.Button("Autopilot Off"))
                    StopAll("Autopilot off");
                GUILayout.EndHorizontal();
            }
            else
            {
                bool landing = mode == FlightDirectorMode.Landing;
                GUI.backgroundColor = landing ? new Color(0.72f, 0.72f, 0.72f) : new Color(0.95f, 0.68f, 0.42f);
                GUI.enabled = !landing;
                if (GUILayout.Button(landing ? "Landing..." : "Land", bigButtonStyle))
                    StartLanding();
                GUI.enabled = true;
                GUI.backgroundColor = Color.white;

                GUILayout.BeginHorizontal();
                if (mode == FlightDirectorMode.Hover) GUI.backgroundColor = new Color(0.55f, 0.78f, 0.95f);
                if (GUILayout.Button((mode == FlightDirectorMode.Hover ? "● " : "") + "Hover")) StartHoverHere();
                GUI.backgroundColor = Color.white;
                if (mode == FlightDirectorMode.Cruise) GUI.backgroundColor = new Color(0.55f, 0.78f, 0.95f);
                if (GUILayout.Button((mode == FlightDirectorMode.Cruise ? "● " : "") + "Cruise")) StartCruise();
                GUI.backgroundColor = Color.white;
                GUILayout.EndHorizontal();

                string navLine = navTargetValid
                    ? string.Format(CultureInfo.InvariantCulture, "NAV: {0} · {1:F0} m · {2:F0}°", navTargetName, navDistance, navBearing)
                    : "NAV: no target (map / Waypoint → Navigate)";
                GUILayout.BeginHorizontal();
                GUILayout.Label(navLine, smallStyle, GUILayout.ExpandWidth(true));
                if (GUILayout.Button(navGuidance ? "NAV Off" : "Go NAV", GUILayout.Width(78)))
                    ToggleNavGuidance();
                GUILayout.EndHorizontal();
                if (mode == FlightDirectorMode.Hover || mode == FlightDirectorMode.Landing)
                    GUILayout.Label("Translation: X (right) / Y (up) / Z (forward)", smallStyle);

                if (GUILayout.Button("Autopilot Off"))
                    StopAll("Autopilot off");
            }

            if (mode != FlightDirectorMode.Idle && mode != FlightDirectorMode.Armed)
            {
                GUILayout.Space(2);
                SyncSmartAssToFields();
                GUILayout.BeginHorizontal();
                GUILayout.Label(string.Format(CultureInfo.InvariantCulture, "Heading {0:F0}°", headingTarget), smallStyle, GUILayout.Width(82));
                if (GUILayout.Button("-5°", GUILayout.Width(40))) AdjustHeading(-5.0);
                if (GUILayout.Button("+5°", GUILayout.Width(40))) AdjustHeading(5.0);
                if (GUILayout.Button("90°", GUILayout.Width(40))) SetSmartAssSurface(90.0, pitchTarget);
                GUILayout.EndHorizontal();
                GUILayout.BeginHorizontal();
                GUILayout.Label(string.Format(CultureInfo.InvariantCulture, "Pitch {0:F0}°", pitchTarget), smallStyle, GUILayout.Width(82));
                if (GUILayout.Button("-5°", GUILayout.Width(40))) AdjustPitch(-5.0);
                if (GUILayout.Button("+5°", GUILayout.Width(40))) AdjustPitch(5.0);
                if (GUILayout.Button("0°", GUILayout.Width(40))) SetSmartAssSurface(headingTarget, 0.0);
                GUILayout.EndHorizontal();
            }

            GUILayout.Space(2);
            Color oldContent = GUI.contentColor;
            if (statusMessage.StartsWith("Error") || statusMessage.Contains("No "))
                GUI.contentColor = new Color(1f, 0.62f, 0.45f);
            GUILayout.Label(statusMessage, statusStyle);
            GUI.contentColor = oldContent;

            GUILayout.Space(3);
            if (GUILayout.Button((showSettings ? "▾ " : "▸ ") + "Flight settings", foldStyle))
                showSettings = !showSettings;
            if (showSettings)
                DrawFlightSettingsBlock();

            if (GUILayout.Button((showEngineRoles ? "▾ " : "▸ ") + "Engines and class", foldStyle))
                showEngineRoles = !showEngineRoles;
            if (showEngineRoles)
                DrawEngineSettingsBlock();

            GUILayout.EndVertical();
            base.WindowGUI(windowID);
        }

        
private void DrawEditorGUI()
        {
            if (!editorSettingsInitialized)
            {
                editorSettingsInitialized = true;
                showSettings = true;
                showEngineRoles = true;
            }
            if (engineList.Count == 0 || Time.time - lastScanTime > 0.5f)
            {
                ScanEngines(false);
                lastScanTime = Time.time;
            }

            GUILayout.BeginVertical(GUILayout.Width(320));
            GUILayout.Label("Flight Director — craft settings", titleStyle);
            GUILayout.Label("Settings are saved with the craft (VAB/SPH).", smallStyle);
            GUILayout.Space(3);
            DrawFlightSettingsBlock();
            GUILayout.Space(3);
            DrawEngineSettingsBlock();
            GUILayout.EndVertical();
        }

        
private void DrawFlightSettingsBlock()
        {
            GUILayout.BeginVertical(GUI.skin.box);
            HoverAGL = DrawStepper("Take-off AGL", HoverAGL, 20.0, 1000.0, 25.0, "F0", "m");
            TransitionSpeed = DrawStepper("Transition speed", TransitionSpeed, 30.0, 500.0, 5.0, "F0", "m/s");
            RotationSpeed = DrawStepper("Lift-off speed (runway)", RotationSpeed, 20.0, 200.0, 5.0, "F0", "m/s");
            CruiseSpeed = DrawStepper("Cruise speed", CruiseSpeed, 40.0, 600.0, 5.0, "F0", "m/s");
            NavSpeed = DrawStepper("NAV / translation speed", NavSpeed, 5.0, 100.0, 5.0, "F0", "m/s");
            NavBrakeDecel = DrawStepper("NAV min braking", NavBrakeDecel, 0.5, 10.0, 0.5, "F1", "m/s²");
            NavHoverDist = DrawStepper("Hover at NAV point", NavHoverDist, 30.0, 500.0, 25.0, "F0", "m");
            TerrainClearance = DrawStepper("Terrain clearance", TerrainClearance, 30.0, 500.0, 10.0, "F0", "m");
            GUILayout.Label("Auto-pitch and Cruise altitude hold are always on", smallStyle);
            GUILayout.Space(2);
            bool recordTelemetry = GUILayout.Toggle(RecordTelemetry, " Record telemetry (CSV diagnostics, global)", smallStyle);
            if (recordTelemetry != RecordTelemetry)
            {
                RecordTelemetry = recordTelemetry;
                Dirty = true;
            }
            GUILayout.Label(RecordTelemetry
                ? "Recording to GameData/MechJebFlightDirector/telemetry"
                : "Off by default — enable only for bug reports", smallStyle);
            GUILayout.EndVertical();
        }

        
private void DrawEngineSettingsBlock()
        {
            GUILayout.BeginVertical(GUI.skin.box);
            GUILayout.BeginHorizontal();
            GUILayout.Label("Class: " + ClassName(ClassOverride), GUILayout.Width(155));
            if (GUILayout.Button("Change"))
            {
                ClassOverride = (FlightDirectorClass)(((int)ClassOverride + 1) % 5);
                ScanEngines(false);
            }
            GUILayout.EndHorizontal();

            if (GUILayout.Button("Recompute roles from geometry"))
            {
                roleOverrides.Clear();
                ScanEngines(true);
            }

            GUILayout.Label("Click a row to cycle its role:", smallStyle);
            engineScroll = GUILayout.BeginScrollView(engineScroll, GUILayout.Height(120));
            for (int i = 0; i < engineList.Count; i++)
            {
                FlightDirectorEngine fe = engineList[i];
                if (fe.part == null) continue;
                FlightDirectorEngineRole cur = roleOverrides.ContainsKey(fe.part.persistentId)
                    ? roleOverrides[fe.part.persistentId]
                    : FlightDirectorEngineRole.Auto;
                string label = fe.title + ": " + RoleName(cur);
                if (cur == FlightDirectorEngineRole.Auto)
                    label += " (" + RoleName(fe.suggestedRole) + ")";
                if (GUILayout.Button(label, GUILayout.Height(22)))
                {
                    FlightDirectorEngineRole next;
                    if (cur == FlightDirectorEngineRole.Auto) next = FlightDirectorEngineRole.Lift;
                    else if (cur == FlightDirectorEngineRole.Lift) next = FlightDirectorEngineRole.Cruise;
                    else if (cur == FlightDirectorEngineRole.Cruise) next = FlightDirectorEngineRole.Manual;
                    else next = FlightDirectorEngineRole.Auto;

                    if (next == FlightDirectorEngineRole.Auto)
                        roleOverrides.Remove(fe.part.persistentId);
                    else
                        roleOverrides[fe.part.persistentId] = next;
                    ScanEngines(false);
                }
            }
            GUILayout.EndScrollView();
            GUILayout.EndVertical();
        }

        
private double DrawStepper(string label, double value, double min, double max, double step, string format, string unit)
        {
            GUILayout.BeginHorizontal();
            GUILayout.Label(label, GUILayout.Width(152));
            if (GUILayout.Button("-", GUILayout.Width(24)))
            {
                value = Math.Max(min, CommitStepperEdit(label, value, min, max) - step);
                stepperEdits.Remove(label);
            }
            string controlName = "FDStepper_" + label;
            GUI.SetNextControlName(controlName);
            string editing;
            bool isEditing = stepperEdits.TryGetValue(label, out editing);
            string shown = isEditing ? editing : value.ToString(format, CultureInfo.InvariantCulture);
            string updated = GUILayout.TextField(shown, valueStyle, GUILayout.Width(62));
            if (updated != shown)
                stepperEdits[label] = updated;

            bool focused = GUI.GetNameOfFocusedControl() == controlName;
            bool submit = focused
                && Event.current.type == EventType.KeyDown
                && (Event.current.keyCode == KeyCode.Return || Event.current.keyCode == KeyCode.KeypadEnter);
            if (submit)
            {
                value = CommitStepperEdit(label, value, min, max);
                stepperEdits.Remove(label);
                GUI.FocusControl(null);
                Event.current.Use();
            }
            else if (!focused && stepperEdits.ContainsKey(label))
            {
                value = CommitStepperEdit(label, value, min, max);
                stepperEdits.Remove(label);
            }
            GUILayout.Label(unit, smallStyle);
            if (GUILayout.Button("+", GUILayout.Width(24)))
            {
                value = Math.Min(max, CommitStepperEdit(label, value, min, max) + step);
                stepperEdits.Remove(label);
            }
            GUILayout.EndHorizontal();
            return value;
        }

        
private double CommitStepperEdit(string label, double value, double min, double max)
        {
            string text;
            if (!stepperEdits.TryGetValue(label, out text)) return value;
            double parsed;
            if (double.TryParse(text.Trim().Replace(',', '.'), NumberStyles.Float, CultureInfo.InvariantCulture, out parsed))
                return Math.Max(min, Math.Min(max, parsed));
            return value;
        }

        
private void EnsureStyles()
        {
            if (bigButtonStyle != null) return;
            bigButtonStyle = new GUIStyle(GUI.skin.button)
            {
                fontSize = 14,
                fontStyle = FontStyle.Bold,
                fixedHeight = 32f
            };
            titleStyle = new GUIStyle(GUI.skin.label)
            {
                fontSize = 14,
                fontStyle = FontStyle.Bold
            };
            smallStyle = new GUIStyle(GUI.skin.label)
            {
                fontSize = 11
            };
            statusStyle = new GUIStyle(GUI.skin.label)
            {
                fontSize = 11,
                wordWrap = true
            };
            foldStyle = new GUIStyle(GUI.skin.button)
            {
                alignment = TextAnchor.MiddleLeft,
                fontStyle = FontStyle.Bold,
                fixedHeight = 22f
            };
            valueStyle = new GUIStyle(GUI.skin.label)
            {
                alignment = TextAnchor.MiddleCenter,
                fontSize = 11
            };
        }

        
private string StageLine()
        {
            bool canTrans = CanTransition();
            if (canTrans)
            {
                string s0 = mode == FlightDirectorMode.Takeoff ? "●" : "○";
                string s1 = mode == FlightDirectorMode.Transition ? "●" : "○";
                string s2 = mode == FlightDirectorMode.Cruise ? "●" : "○";
                return s0 + " Lift ─ " + s1 + " Transition ─ " + s2 + " Wing";
            }
            return ModeName(mode);
        }

        
private static string ModeName(FlightDirectorMode m)
        {
            switch (m)
            {
                case FlightDirectorMode.Idle: return "Ready";
                case FlightDirectorMode.Armed: return "Armed";
                case FlightDirectorMode.Takeoff: return "Takeoff";
                case FlightDirectorMode.Hover: return "Hover";
                case FlightDirectorMode.Transition: return "Transition";
                case FlightDirectorMode.Cruise: return "Cruise";
                case FlightDirectorMode.Landing: return "Landing";
                default: return m.ToString();
            }
        }

        
private static string ClassName(FlightDirectorClass c)
        {
            switch (c)
            {
                case FlightDirectorClass.Auto: return "Auto";
                case FlightDirectorClass.Rocket: return "Rocket";
                case FlightDirectorClass.Plane: return "Plane";
                case FlightDirectorClass.SSTO: return "SSTO";
                case FlightDirectorClass.VTOL: return "VTOL";
                default: return c.ToString();
            }
        }

        
private static string RoleName(FlightDirectorEngineRole r)
        {
            switch (r)
            {
                case FlightDirectorEngineRole.Auto: return "Auto";
                case FlightDirectorEngineRole.Lift: return "Lift";
                case FlightDirectorEngineRole.Cruise: return "Cruise";
                case FlightDirectorEngineRole.Manual: return "Manual";
                default: return r.ToString();
            }
        }
    

    }
}
