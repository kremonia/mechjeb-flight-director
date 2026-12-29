using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using KSP.IO;
using UnityEngine;
using MuMech.FlightDirector;
using MuMech.FlightDirector.Control;

namespace MuMech
{
    public enum FlightDirectorClass
    {
        Auto = 0,
        Rocket = 1,
        Plane = 2,
        SSTO = 3,
        VTOL = 4
    }

    public enum FlightDirectorMode
    {
        Idle = 0,
        Takeoff = 1,
        Hover = 2,
        Transition = 3,
        Cruise = 4,
        Landing = 5,
        Armed = 6
    }

    /// <summary>
    /// Flight Director: single-button VTOL / SSTO takeoff -> hover -> transition -> cruise.
    /// Runs inside MechJeb2 core (extends DisplayModule). Attitude is handled by SmartASS in SURFACE
    /// mode (heading/pitch editable here or in SmartASS), lift engines are balanced by a small QP
    /// allocator and act as an altitude assist; cruise engines are throttled by a speed loop.
    /// </summary>
    public partial class MechJebModuleFlightDirector : DisplayModule
    {
        public double HoverAGL = 150.0;
        public double TransitionSpeed = 90.0;
        public double RotationSpeed = 55.0;
        public FlightDirectorClass ClassOverride = FlightDirectorClass.Auto;
        public double NavHoverDist = 150.0;
        public double TerrainClearance = 80.0;
        public bool CruiseAltHold = true;

        private FlightDirectorMode mode = FlightDirectorMode.Idle;
        private readonly Dictionary<uint, FlightDirectorEngineRole> roleOverrides = new Dictionary<uint, FlightDirectorEngineRole>();
        private readonly Dictionary<uint, FlightDirectorEngineRole> suggestedRoles = new Dictionary<uint, FlightDirectorEngineRole>();
        private readonly Dictionary<ModuleEngines, float> savedLimits = new Dictionary<ModuleEngines, float>();
        private readonly Dictionary<ModuleEngines, bool> savedIgnited = new Dictionary<ModuleEngines, bool>();
        private double prevCruiseSpeed;
        private bool cruiseHasPrevSpeed;
        private double cruiseLimitState;
        private double liftOffTimer;
        private bool liftShutdownForCruise;
        private List<FlightDirectorEngine> engineList = new List<FlightDirectorEngine>();
        private readonly List<FlightDirectorEngine> liftBuffer = new List<FlightDirectorEngine>();
        private readonly List<Vector3d> forceBuffer = new List<Vector3d>();
        private readonly List<Vector3d> torqueBuffer = new List<Vector3d>();
        private readonly LiftAllocator.Workspace qpWorkspace = new LiftAllocator.Workspace();
        private double[] fractionBuffer = new double[0];
        private readonly HashSet<Part> ignitionSeenBuffer = new HashSet<Part>();

        private double vsIntegral;
        private double aglTarget = 150.0;
        private double lastAgl;
        private double lastVs;
        private double lastSpeed;
        private double lastTwr;
        private double lastOpTwr;
        private float noThrustStart = -1f;
        private bool warnedNoThrust;
        private QuaternionD fallbackHoldAttitude = QuaternionD.identity;
        private bool usedFallbackAttitude;
        private double headingTarget;
        private double pitchTarget;
        public double CruiseSpeed = 140.0;
        public double NavSpeed = 20.0;
        public double NavBrakeDecel = 2.0;
        private double cruiseIntegral;
        private bool navGuidance;
        private bool navTargetValid;
        private bool navArrived;
        private double navDistance;
        private double navBearing;
        private string navTargetName = "";
        private Vector3d navTargetWorldPos = Vector3d.zero;
        private float manualX;
        private float manualY;
        private float manualZ;
        private bool manualTiltActive;
        private double lastCruiseSpeedCmd = 140.0;
        private double navApproachSpeedCmd = 140.0;
        private bool navActiveBrake;
        private bool navRcsBrakeActive;
        private bool navRcsGroupWasOn;
        private float navRcsCmdX;
        private float navRcsCmdY;
        private float navRcsCmdZ;
        private double navRcsAvailNow;
        private double navRcsBonusNow;
        private double navRcsThrottleCmd;
        private bool navRcsGroupHeld;
        private bool navBrakeLatch;
        private double navBrakeEngageTimer;
        private double navBrakeReleaseTimer;
        private double navIdleDebug;
        private bool rotorCraftMode;
        private bool hasRotorDrive;
        private int rotorLiftCount;
        private int rotorCruiseCount;
        private bool runwayTakeoffArmed;
        private int runwayPhase;
        private double runwayHeadingDeg;
        private readonly NavIdleModel v2NavIdle = new NavIdleModel();
        private readonly FlightDirectorKernel v2Kernel = new FlightDirectorKernel();
        private readonly VesselDataCache v2VesselCache = new VesselDataCache();
        private bool v2Wired;
        private bool v2CraftDirty;
        private double navCruiseAsl;
        private double cruiseBrakePitchDeg;
        private double liftShutdownAge;
        private double cruiseLiftThrustFiltered;
        private bool hasCruiseLiftFiltered;
        private double navDragCdA = 1.25;
        private double navBrakeCapNow = 0.0;
        private double navLastBrakeTrim = 0.0;
        private bool navAirbrakesDeployed;
        private int navAirbrakeScannedId = 0;
        private readonly List<ModuleAeroSurface> navAirbrakes = new List<ModuleAeroSurface>();
        private readonly Dictionary<ModuleAeroSurface, bool> navAirbrakePrev = new Dictionary<ModuleAeroSurface, bool>();
        private double lastHoverAGLSetting = -1.0;
        private double hoverBrakePitch;
        private double hoverBrakeAccel;
        private bool brakeYawActive;
        private bool brakeYawLatched;
        private bool brakeAxisRoll;
        private double brakeYawTargetDeg;
        private bool hoverDirectAttitude;
        private bool landingHoldActive;
        private bool landingFreefall;
        private double hoverAppliedHeading;
        private double navHoverAsl;
        private const double LandingFreefallTiltDeg = 15.0;
        private double prevVsForAccel;
        private bool hasPrevVsForAccel;
        private double vertAccelFiltered;
        private double lastRawVertAccel;        // unfiltered dVvertical/dt of the last control tick
        private double lastClimbRateLimit;      // climb rate the wing's excess thrust sustains
        private double lastRotorCollectiveLaw;  // rotor vertical law output before allocation

        private double cruisePitchAssist;
        private double cruisePitchAssistIntegral;
        private double lastEffectiveCruisePitch;
        private double cruiseNavBankDeg;
        private bool takeoffGearRetracted;
        private double terrainAheadMaxAsl;
        private double terrainGuardAgl;
        private double terrainLookahead;
        private float lastTerrainScanTime = -100f;
        private float lastGroundFlagRepairTime = -100f;
        private readonly FlightDirectorAttitudeAuthority attitudeAuthority = new FlightDirectorAttitudeAuthority();

        private float lastScanTime = -100f;
        private float lastErrorLogTime = -100f;
        private string statusMessage = "Ready";

        private bool showSettings;
        private bool showEngineRoles;
        private bool editorSettingsInitialized;
        private Vector2 engineScroll;
        private GUIStyle bigButtonStyle;
        private GUIStyle titleStyle;
        private GUIStyle smallStyle;
        private GUIStyle statusStyle;
        private GUIStyle foldStyle;
        private GUIStyle valueStyle;

        // Telemetry (global setting in mechjeb_settings_global.cfg; off by default)
        [Persistent(pass = 4)]
        public bool RecordTelemetry;
        private readonly FlightDirectorTelemetry telemetry = new FlightDirectorTelemetry();
        private readonly List<KeyValuePair<string, string>> telemetryRowBuffer = new List<KeyValuePair<string, string>>();
        private readonly List<List<KeyValuePair<string, string>>> telemetryEngineRowsBuffer = new List<List<KeyValuePair<string, string>>>();
        private readonly List<List<KeyValuePair<string, string>>> telemetryRotorRowsBuffer = new List<List<KeyValuePair<string, string>>>();
        private int telemetryTick;
        private float lastCtrlPitch;
        private float lastCtrlRoll;
        private float lastCtrlYaw;
        private float lastMainThrottle;
        private double lastVsiCmd;
        private double lastACmd;
        private double lastTargetVerticalForce;
        private double lastCruiseLimit;
        private bool lastQpSolved;
        private bool lastQpFallback;
        private int lastQpEngines;
        private double lastQpMin;
        private double lastQpMax;
        private double lastQpMean;
        private Vector3d lastTargetForceWorld;
        private Vector3d lastModelForceWorld;
        private Vector3d lastModelTorqueWorld;

        public MechJebModuleFlightDirector(MechJebCore core) : base(core)
        {
            Priority = 900;
            Enabled = true;
            ShowInFlight = true;
            ShowInEditor = true;
            Hidden = false;
        }

        public override string GetName() => "Flight Director";
        public override string IconName() => "Flight_Director";
        public override bool IsActive() => mode != FlightDirectorMode.Idle;

        private GUILayoutOption[] windowOptionsCache;
        protected override GUILayoutOption[] WindowOptions()
        {
            if (windowOptionsCache == null)
                windowOptionsCache = new[] { GUILayout.Width(340) };
            return windowOptionsCache;
        }

        // ------------------------------------------------------------------
        // Lifecycle
        // ------------------------------------------------------------------
        protected override void OnModuleDisabled()
        {
            StopAll("Module disabled");
            telemetry.Dispose();
            base.OnModuleDisabled();
        }

        public override void OnDestroy()
        {
            telemetry.Dispose();
            base.OnDestroy();
        }

        public override void OnSave(ConfigNode local, ConfigNode type, ConfigNode global)
        {
            base.OnSave(local, type, global);
            if (local == null) return;
            local.SetValue("FD_HoverAGL", HoverAGL.ToString("R", CultureInfo.InvariantCulture), true);
            local.SetValue("FD_TransitionSpeed", TransitionSpeed.ToString("R", CultureInfo.InvariantCulture), true);
            local.SetValue("FD_RotationSpeed", RotationSpeed.ToString("R", CultureInfo.InvariantCulture), true);
            local.SetValue("FD_CruiseSpeed", CruiseSpeed.ToString("R", CultureInfo.InvariantCulture), true);
            local.SetValue("FD_NavSpeed", NavSpeed.ToString("R", CultureInfo.InvariantCulture), true);
            local.SetValue("FD_NavBrakeDecel", NavBrakeDecel.ToString("R", CultureInfo.InvariantCulture), true);
            local.SetValue("FD_NavHoverDist", NavHoverDist.ToString("R", CultureInfo.InvariantCulture), true);
            local.SetValue("FD_TerrainClearance", TerrainClearance.ToString("R", CultureInfo.InvariantCulture), true);
            local.SetValue("FD_CruiseAltHold", CruiseAltHold ? "1" : "0", true);
            local.SetValue("FD_ClassOverride", ((int)ClassOverride).ToString(CultureInfo.InvariantCulture), true);
            if (roleOverrides.Count > 0)
            {
                var sb = new StringBuilder();
                foreach (KeyValuePair<uint, FlightDirectorEngineRole> kv in roleOverrides)
                {
                    if (kv.Value == FlightDirectorEngineRole.Auto) continue;
                    if (sb.Length > 0) sb.Append(';');
                    sb.Append(kv.Key.ToString(CultureInfo.InvariantCulture));
                    sb.Append(':');
                    sb.Append(((int)kv.Value).ToString(CultureInfo.InvariantCulture));
                }
                local.SetValue("FD_RoleOverrides", sb.ToString(), true);
            }
        }

        public override void OnLoad(ConfigNode local, ConfigNode type, ConfigNode global)
        {
            base.OnLoad(local, type, global);
            // The editor settings page is a core part of Flight Director; older global
            // settings may still carry showInEditor=false from v1.13.
            ShowInEditor = true;
            if (local == null) return;

            double d;
            if (local.HasValue("FD_HoverAGL") &&
                double.TryParse(local.GetValue("FD_HoverAGL"), NumberStyles.Float, CultureInfo.InvariantCulture, out d))
                HoverAGL = Mathf.Clamp((float)d, 20f, 1000f);
            if (local.HasValue("FD_TransitionSpeed") &&
                double.TryParse(local.GetValue("FD_TransitionSpeed"), NumberStyles.Float, CultureInfo.InvariantCulture, out d))
                TransitionSpeed = Mathf.Clamp((float)d, 30f, 500f);
            if (local.HasValue("FD_RotationSpeed") &&
                double.TryParse(local.GetValue("FD_RotationSpeed"), NumberStyles.Float, CultureInfo.InvariantCulture, out d))
                RotationSpeed = Mathf.Clamp((float)d, 20f, 200f);
            if (local.HasValue("FD_CruiseSpeed") &&
                double.TryParse(local.GetValue("FD_CruiseSpeed"), NumberStyles.Float, CultureInfo.InvariantCulture, out d))
                CruiseSpeed = Mathf.Clamp((float)d, 40f, 600f);
            if (local.HasValue("FD_NavSpeed") &&
                double.TryParse(local.GetValue("FD_NavSpeed"), NumberStyles.Float, CultureInfo.InvariantCulture, out d))
                NavSpeed = Mathf.Clamp((float)d, 5f, 100f);
            if (local.HasValue("FD_NavBrakeDecel") &&
                double.TryParse(local.GetValue("FD_NavBrakeDecel"), NumberStyles.Float, CultureInfo.InvariantCulture, out d))
                NavBrakeDecel = Mathf.Clamp((float)d, 0.5f, 10f);
            if (local.HasValue("FD_NavHoverDist") &&
                double.TryParse(local.GetValue("FD_NavHoverDist"), NumberStyles.Float, CultureInfo.InvariantCulture, out d))
                NavHoverDist = Mathf.Clamp((float)d, 30f, 500f);
            if (local.HasValue("FD_TerrainClearance") &&
                double.TryParse(local.GetValue("FD_TerrainClearance"), NumberStyles.Float, CultureInfo.InvariantCulture, out d))
                TerrainClearance = Mathf.Clamp((float)d, 30f, 500f);
            // Cruise pitch altitude hold is always active (autopilot owns wing trim);
            // keep the field for telemetry/save compatibility regardless of old craft values.
            CruiseAltHold = true;
            int ci;
            if (local.HasValue("FD_ClassOverride") &&
                int.TryParse(local.GetValue("FD_ClassOverride"), NumberStyles.Integer, CultureInfo.InvariantCulture, out ci))
                ClassOverride = (FlightDirectorClass)Mathf.Clamp(ci, 0, 4);

            roleOverrides.Clear();
            if (local.HasValue("FD_RoleOverrides"))
            {
                string raw = local.GetValue("FD_RoleOverrides");
                string[] parts = raw.Split(new[] { ';' }, StringSplitOptions.RemoveEmptyEntries);
                foreach (string part in parts)
                {
                    string[] kv = part.Split(':');
                    if (kv.Length != 2) continue;
                    uint pid;
                    int role;
                    if (uint.TryParse(kv[0], NumberStyles.Integer, CultureInfo.InvariantCulture, out pid) &&
                        int.TryParse(kv[1], NumberStyles.Integer, CultureInfo.InvariantCulture, out role) &&
                        role > 0 && role <= 3)
                        roleOverrides[pid] = (FlightDirectorEngineRole)role;
                }
            }
        }

        private void WireV2Kernel()
        {
            if (v2Wired) return;
            v2Wired = true;
            v2VesselCache.CollectEngines = CollectV2Engines;
            v2Kernel.Register(v2VesselCache);
        }

        private void CollectV2Engines(List<EngineInfo> sink)
        {
            if (engineList == null) return;
            for (int i = 0; i < engineList.Count; i++)
            {
                FlightDirectorEngine fe = engineList[i];
                if (fe == null || fe.engine == null) continue;
                Part part = fe.engine.part;
                Vector3d pos = part != null && part.transform != null
                    ? (Vector3d)part.transform.position : Vector3d.zero;
                EngineRole role;
                switch (EffectiveRole(fe))
                {
                    case FlightDirectorEngineRole.Lift: role = EngineRole.Lift; break;
                    case FlightDirectorEngineRole.Cruise: role = EngineRole.Cruise; break;
                    case FlightDirectorEngineRole.Manual: role = EngineRole.Manual; break;
                    default: role = EngineRole.Auto; break;
                }
                string title = !string.IsNullOrEmpty(fe.title) ? fe.title
                    : (part != null && part.partInfo != null ? part.partInfo.title : "engine");
                double maxThrust = fe.effectiveMaxThrustKN > 1e-6 ? fe.effectiveMaxThrustKN : fe.maxThrustKN;
                sink.Add(new EngineInfo(part, fe.engine, fe.moduleIndex,
                    part != null ? part.persistentId : 0u,
                    title, maxThrust, pos, DefaultV2ThrustDir(fe), role));
            }
        }

        private static Vector3d DefaultV2ThrustDir(FlightDirectorEngine fe)
        {
            List<Transform> trs = fe.engine.thrustTransforms;
            if (trs == null || trs.Count == 0) return Vector3d.zero;
            List<float> mults = fe.engine.thrustTransformMultipliers;
            Vector3d sum = Vector3d.zero;
            for (int i = 0; i < trs.Count; i++)
            {
                Transform t = trs[i];
                if (t == null) continue;
                float m = (mults != null && i < mults.Count) ? mults[i] : 1f;
                sum += (Vector3d)(-t.up) * m;
            }
            return sum.sqrMagnitude > 1e-9 ? sum.normalized : Vector3d.zero;
        }

        // ------------------------------------------------------------------
        // Flight control
        // ------------------------------------------------------------------
        public override void OnFixedUpdate()
        {
            if (!HighLogic.LoadedSceneIsFlight || Vessel == null || !Vessel.isActiveVessel)
                return;

            if (RecordTelemetry)
            {
                telemetry.EnsureStarted(Vessel);
            }
            else if (telemetry.IsOpen)
            {
                telemetry.Dispose();
            }

            if (Time.time - lastScanTime > 0.2f)
            {
                ScanEngines(false);
                lastScanTime = Time.time;
            }

            WireV2Kernel();
            if (v2CraftDirty)
            {
                v2CraftDirty = false;
                v2Kernel.MarkCraftDirty();
            }
            v2Kernel.Tick(new FrameContext(
                FlightDirectorScene.Flight,
                Time.fixedTime,
                Time.fixedDeltaTime,
                Planetarium.GetUniversalTime(),
                Time.frameCount,
                v2Kernel.CraftRevision,
                Vessel,
                GetPartsList()));

            RepairStaleLandedFlag();
            attitudeAuthority.Update(Vessel);
            UpdateObservedMaxThrust(Math.Max(Time.fixedDeltaTime, 0.0001));
            if (lastHoverAGLSetting < 0.0) lastHoverAGLSetting = HoverAGL;
            if (Math.Abs(HoverAGL - lastHoverAGLSetting) > 0.01)
            {
                lastHoverAGLSetting = HoverAGL;
                if (mode == FlightDirectorMode.Takeoff || mode == FlightDirectorMode.Transition ||
                    mode == FlightDirectorMode.Cruise)
                    aglTarget = Math.Max(5.0, HoverAGL);
            }

            if (mode == FlightDirectorMode.Idle || mode == FlightDirectorMode.Armed)
            {
                UpdateTelemetry();
                TelemetryTick();
                return;
            }

            try
            {
                UpdateVTOLControl();
                UpdateNavAirbrakes(navActiveBrake);
                if (mode == FlightDirectorMode.Takeoff || mode == FlightDirectorMode.Transition)
                    UpdateTransitionLogic();
                if (mode != FlightDirectorMode.Idle && mode != FlightDirectorMode.Armed)
                    UpdateEngineStates();
            }
            catch (Exception e)
            {
                if (Time.time > lastErrorLogTime + 2f)
                {
                    lastErrorLogTime = Time.time;
                    Debug.LogError("[FlightDirector] control exception: " + e);
                }
                statusMessage = "Error: " + e.Message;
                StopAll("Stopped due to an error");
            }
            TelemetryTick();
        }

        public override void Drive(FlightCtrlState s)
        {
            lastCtrlPitch = s.pitch;
            lastCtrlRoll = s.roll;
            lastCtrlYaw = s.yaw;
            if (mode == FlightDirectorMode.Idle || mode == FlightDirectorMode.Armed)
            {
                lastMainThrottle = s.mainThrottle;
                return;
            }
            // Scheme allocation output: 1 for engine-limiter schemes, the collective for
            // rotor schemes.
            if (scheme == ControlSchemeKind.RotorVtol)
            {
                if (rotorInputDrivenLift && (rotorSpooling || IsOnGround()))
                {
                    // Blades that answer the stick get no differential while the rotors spin
                    // up on the ground: MJ2 saturates every axis at low RPM and rocked the
                    // stock Quadtaxi (telemetry 20261219_012410: ctrl_pitch +-1, ctrl_roll 1).
                    s.roll = 0f;
                    s.yaw = 0f;
                    if (rotorCollective != RotorCollectiveActuator.BladeInput) s.pitch = 0f;
                }
                if (rotorCollective == RotorCollectiveActuator.BladeInput)
                {
                    // Only blades that are driven by the stick use it as the collective; the
                    // attitude controller's pitch output feeds the blade differential instead.
                    mixerPitchMoment = s.pitch;
                    s.pitch = (float)ClampD(rotorCollectiveCmd, -1.0, 1.0);
                }
            }
            float thrOut = (float)ClampD(mainThrottleCommand, 0.0, 1.0);
            s.mainThrottle = thrOut;
            lastMainThrottle = thrOut;
            if (navRcsBrakeActive)
            {
                s.X = navRcsCmdX;
                s.Y = navRcsCmdY;
                s.Z = navRcsCmdZ;
            }
        }

        // ------------------------------------------------------------------
        // State machine
        // ------------------------------------------------------------------
        private void ArmAutopilot()
        {
            if (mode != FlightDirectorMode.Idle || Vessel == null || !Vessel.isActiveVessel)
                return;

            ScanEngines(true);
            int armLift = CountRole(FlightDirectorEngineRole.Lift);
            int armCruise = CountRole(FlightDirectorEngineRole.Cruise);
            if (armLift == 0 && armCruise == 0 && rotorLiftCount == 0 && rotorCruiseCount == 0)
            {
                statusMessage = "No engines — assign roles in settings";
                return;
            }
            mode = FlightDirectorMode.Armed;
            string kind = scheme == ControlSchemeKind.VtolLift ? "VTOL"
                : scheme == ControlSchemeKind.WingJet ? "plane: runway roll"
                : scheme == ControlSchemeKind.WingRotor ? "rotor plane: runway roll"
                : scheme == ControlSchemeKind.RotorVtol ? "rotors (collective detected while spooling)"
                : "?";
            statusMessage = "Autopilot on (" + kind + ") — press Take-off";
            LogEvent("AutopilotOn", string.Format(CultureInfo.InvariantCulture,
                "class={0} agl={1:F1}", GetEffectiveClass(), lastAgl));
        }

        private void StartTakeoff()
        {
            ReleaseNavRcsBrake();
            if ((mode != FlightDirectorMode.Idle && mode != FlightDirectorMode.Armed) ||
                Vessel == null || !Vessel.isActiveVessel)
                return;

            ScanEngines(true);
            int liftCount = CountRole(FlightDirectorEngineRole.Lift);
            int cruiseCount = CountRole(FlightDirectorEngineRole.Cruise);
            if (scheme == ControlSchemeKind.None)
            {
                statusMessage = "No engines — assign roles in settings";
                return;
            }

            double aglNow = GetAGL();
            bool airborne = !IsOnGround() && aglNow > 10.0;
            userThrottleAtArm = Vessel.ctrlState != null ? Vessel.ctrlState.mainThrottle : 1.0;

            // ---- guidance contract is scheme-agnostic; the scheme decides how to take off ----
            bool runway = false;
            double twr = 0.0;
            if (scheme == ControlSchemeKind.VtolLift)
            {
                runway = RunwayTakeoffCandidate(liftCount, cruiseCount);
                if (!runway)
                {
                    twr = ComputeVerticalTWR();
                    if (twr < 1.02)
                    {
                        statusMessage = string.Format(CultureInfo.InvariantCulture,
                            "Insufficient thrust: vertical TWR {0:F2}", twr);
                        return;
                    }
                }
            }

            savedLimits.Clear();
            savedIgnited.Clear();
            for (int i = 0; i < engineList.Count; i++)
            {
                ModuleEngines me = engineList[i].engine;
                if (me == null) continue;
                if (!savedLimits.ContainsKey(me)) savedLimits[me] = me.thrustPercentage;
                if (!savedIgnited.ContainsKey(me)) savedIgnited[me] = me.EngineIgnited;
            }

            InitAttitudeHold();
            ResetAirplaneAutopilot();
            Core.Thrust.Tmode = MechJebModuleThrustController.TMode.OFF;
            takeoffGearRetracted = false;
            if (Vessel.ActionGroups != null)
            {
                try { Vessel.ActionGroups.SetGroup(KSPActionGroup.Brakes, false); }
                catch (Exception) { }
                if (airborne)
                {
                    try { Vessel.ActionGroups.SetGroup(KSPActionGroup.Gear, false); }
                    catch (Exception) { }
                    takeoffGearRetracted = true;
                }
            }

            ResetVerticalAccelTracking();
            vsIntegral = 0.0;
            cruiseIntegral = 0.0;
            cruiseLimitState = 0.0;
            cruiseHasPrevSpeed = false;
            liftOffTimer = 0.0;
            liftShutdownForCruise = false;
            noThrustStart = -1f;
            warnedNoThrust = false;
            navDragCdA = 1.25;
            navActiveBrake = false;
            navAirbrakeScannedId = 0;
            cruisePitchAssist = 0.0;
            cruisePitchAssistIntegral = 0.0;
            cruiseBrakePitchDeg = 0.0;
            navBrakeLatch = false;
            navBrakeEngageTimer = 0.0;
            navBrakeReleaseTimer = 0.0;
            hasCruiseLiftFiltered = false;
            liftShutdownAge = 0.0;
            navCruiseAsl = 0.0;
            terrainAheadMaxAsl = 0.0;
            terrainGuardAgl = aglTarget;
            terrainLookahead = 0.0;
            UpdateNavAirbrakes(false);
            ResetSchemeState();
            runwayTakeoffArmed = false;
            runwayPhase = 0;

            if (scheme == ControlSchemeKind.WingJet || scheme == ControlSchemeKind.WingRotor)
            {
                StartWingTakeoff(airborne);
                string wingMsg = string.Format(CultureInfo.InvariantCulture,
                    "scheme={0} aglTarget={1:F0} airborne={2} bladeDiff={3}",
                    scheme, aglTarget, airborne ? 1 : 0, rotorBladeMode ? 1 : 0);
                Debug.Log("[FlightDirector] Takeoff (wing): " + wingMsg);
                LogEvent(airborne ? "HoverAirborne" : "Takeoff", wingMsg);
                return;
            }
            if (scheme == ControlSchemeKind.RotorVtol)
            {
                StartRotorVtolTakeoff(airborne);
                string rotorMsg = string.Format(CultureInfo.InvariantCulture,
                    "scheme={0} aglTarget={1:F0} airborne={2} bladeDiff={3} rotors={4}",
                    scheme, aglTarget, airborne ? 1 : 0, rotorBladeMode ? 1 : 0, rotorUnits.Count);
                Debug.Log("[FlightDirector] Takeoff (rotor vtol): " + rotorMsg);
                LogEvent(airborne ? "HoverAirborne" : "Takeoff", rotorMsg);
                return;
            }

            // ---- legacy VTOL lift-engine scheme (Ranger) ----
            if (airborne)
            {
                aglTarget = Math.Max(10.0, aglNow);
                mode = FlightDirectorMode.Hover;
                statusMessage = string.Format(CultureInfo.InvariantCulture, "Hover (air start, {0:F0} m)", aglTarget);
            }
            else
            {
                aglTarget = HoverAGL;
                mode = FlightDirectorMode.Takeoff;
                statusMessage = "Takeoff...";
                if (runway)
                {
                    runwayTakeoffArmed = true;
                    runwayPhase = 1;
                    runwayHeadingDeg = Core != null && Core.VesselState != null
                        ? Core.VesselState.currentHeading : headingTarget;
                    headingTarget = NormalizeHeading(runwayHeadingDeg);
                    pitchTarget = 0.0;
                    PushTargetsToSmartAssFields();
                    ApplySmartAssTarget();
                    UpdateEngineStates();
                }
            }

            string takeoffMsg = string.Format(CultureInfo.InvariantCulture,
                "scheme={0} lift={1} cruise={2} twr={3:F2} aglTarget={4:F0} airborne={5} runway={6}",
                scheme, liftCount, cruiseCount, twr, aglTarget, airborne ? 1 : 0, runwayTakeoffArmed ? 1 : 0);
            Debug.Log("[FlightDirector] Takeoff: " + takeoffMsg);
            LogEvent(airborne ? "HoverAirborne" : "Takeoff", takeoffMsg);
        }

        private void InitAttitudeHold()
        {
            if (hoverDirectAttitude && Core != null && Core.Attitude != null)
                Core.Attitude.Users.Remove(this);
            hoverDirectAttitude = false;
            hoverBrakePitch = 0.0;
            MechJebModuleSmartASS smart = Core.GetComputerModule<MechJebModuleSmartASS>();
            if (smart != null)
            {
                usedFallbackAttitude = false;
                if (smart.target == MechJebModuleSmartASS.Target.SURFACE)
                {
                    smart.mode = MechJebModuleSmartASS.Mode.SURFACE;
                    // Without forceRol the SmartASS window calls SetAxisControl(..., forceRol=false)
                    // every OnGUI frame, which disables roll stabilization completely.
                    smart.forcePitch = true;
                    smart.forceYaw = true;
                    smart.forceRol = true;
                    smart.srfRol.Val = 0.0;
                    smart.Engage(false);
                    if (Core.Attitude != null)
                        Core.Attitude.SetAxisControl(true, true, true);
                    SyncSmartAssToFields();
                }
                else
                {
                    double hdg = Core.VesselState.currentHeading;
                    if (double.IsNaN(hdg) || double.IsInfinity(hdg)) hdg = 0.0;
                    double pit = Core.VesselState.currentPitch;
                    if (double.IsNaN(pit) || double.IsInfinity(pit)) pit = 0.0;
                    SetSmartAssSurface(hdg, pit);
                    ApplySmartAssTarget();
                }
                return;
            }

            // Fallback if SmartASS is somehow unavailable.
            Transform t = Vessel.GetTransform();
            fallbackHoldAttitude = Quaternion.LookRotation(t.up, -t.forward);
            usedFallbackAttitude = true;
            Core.Attitude.attitudeTo(fallbackHoldAttitude, AttitudeReference.INERTIAL, this);
        }

        private void SetSmartAssSurface(double heading, double pitch)
        {
            // Manual heading/pitch UI controls are target changes only: never re-engage
            // SmartASS, reset axis control or overwrite a direct-attitude loop.
            headingTarget = NormalizeHeading(heading);
            pitchTarget = ClampD(pitch, -90.0, 90.0);
            PushTargetsToSmartAssFields();
        }

        private void PushTargetsToSmartAssFields()
        {
            if (Core == null) return;
            MechJebModuleSmartASS smart = Core.GetComputerModule<MechJebModuleSmartASS>();
            if (smart == null) return;
            smart.srfHdg.Val = headingTarget;
            smart.srfPit.Val = pitchTarget;
        }

        private void ApplySmartAssTarget()
        {
            if (Core == null) return;
            MechJebModuleSmartASS smart = Core.GetComputerModule<MechJebModuleSmartASS>();
            if (smart == null) return;
            smart.mode = MechJebModuleSmartASS.Mode.SURFACE;
            smart.target = MechJebModuleSmartASS.Target.SURFACE;
            smart.forcePitch = true;
            smart.forceYaw = true;
            smart.forceRol = true;
            smart.srfHdg.Val = headingTarget;
            smart.srfPit.Val = pitchTarget;
            smart.srfRol.Val = 0.0;
            smart.Engage(false);
            if (Core.Attitude != null)
                Core.Attitude.SetAxisControl(true, true, true);
        }

        // Hover/Landing horizontal braking uses its own attitude target (Flight Director as the
        // Attitude user) so SmartASS user fields (srfHdg/srfPit) stay untouched and cannot be
        // corrupted by GUI synchronization or SmartASS window edits.
        private void ClearHoverBrake()
        {
            manualTiltActive = false;
            if (Math.Abs(hoverBrakePitch) < 1e-6 && !hoverDirectAttitude) return;
            hoverBrakePitch = 0.0;
            if (hoverDirectAttitude)
            {
                hoverDirectAttitude = false;
                if (Core != null && Core.Attitude != null)
                    Core.Attitude.Users.Remove(this);
            }
            ApplySmartAssTarget();
        }

        private void SyncSmartAssToFields()
        {
            if (Core == null) return;
            MechJebModuleSmartASS smart = Core.GetComputerModule<MechJebModuleSmartASS>();
            if (smart == null) return;
            smart.forcePitch = true;
            smart.forceYaw = true;
            smart.forceRol = true;
            if (smart.target != MechJebModuleSmartASS.Target.SURFACE) return;
            if (hoverDirectAttitude)
            {
                // Direct-attitude loops own headingTarget/pitchTarget; never pull stale
                // SmartASS fields back over the active target.
                smart.srfHdg.Val = headingTarget;
                smart.srfPit.Val = pitchTarget;
                return;
            }
            double h = smart.srfHdg.Val;
            double p = smart.srfPit.Val;
            if (!double.IsNaN(h) && !double.IsInfinity(h)) headingTarget = h;
            if (!double.IsNaN(p) && !double.IsInfinity(p)) pitchTarget = ClampD(p, -90.0, 90.0);
        }

        private void ResetVerticalAccelTracking()
        {
            prevVsForAccel = 0.0;
            hasPrevVsForAccel = false;
            vertAccelFiltered = 0.0;
        }

        private void AdjustHeading(double delta)
        {
            SetSmartAssSurface(headingTarget + delta, pitchTarget);
        }

        private void AdjustPitch(double delta)
        {
            SetSmartAssSurface(headingTarget, pitchTarget + delta);
        }

        private static double NormalizeHeading(double h)
        {
            h %= 360.0;
            if (h < 0.0) h += 360.0;
            return h;
        }

        private bool RunwayTakeoffCandidate(int liftCount, int cruiseCount)
        {
            if (Vessel == null || !IsOnGround()) return false;
            // Legacy scheme only (lift + cruise engines): a hybrid VTOL rolls when the class
            // is explicitly set to Plane. Pure planes and rotor planes use the wing scheme.
            if (cruiseCount == 0) return false;
            return ClassOverride == FlightDirectorClass.Plane;
        }

        private void UpdateRunwayTakeoff()
        {
            headingTarget = runwayHeadingDeg;
            PushTargetsToSmartAssFields();
            Vector3d worldUp = GetWorldUp();
            double hSpd = (Vessel.srf_velocity - worldUp * Vector3d.Dot(Vessel.srf_velocity, worldUp)).magnitude;
            if (runwayPhase == 1)
            {
                pitchTarget = 0.0;
                statusMessage = string.Format(CultureInfo.InvariantCulture,
                    "Roll {0:F0} m/s (lift-off at {1:F0})", hSpd, RotationSpeed);
                if (hSpd >= RotationSpeed)
                {
                    runwayPhase = 2;
                    pitchTarget = 10.0;
                    LogEvent("Takeoff", "rotate speed=" + hSpd.ToString("F1", CultureInfo.InvariantCulture));
                }
            }
            else if (runwayPhase == 2)
            {
                pitchTarget = 10.0;
                // Rotate with FD direct attitude: the SmartASS srfPit path did not pitch
                // the craft up during the 20261218_18* runway tests (heading tracked, but
                // pitch stayed ~0 and ctrl_pitch decayed on the ground), so rotation and
                // climb-out use the proven Core.Attitude.attitudeTo channel instead.
                ApplyHoverBrakeAttitude();
                statusMessage = string.Format(CultureInfo.InvariantCulture,
                    "Lift-off: pitch +10°, AGL {0:F0} / {1:F0} m", lastAgl, aglTarget);
                if (lastAgl >= aglTarget)
                {
                    runwayTakeoffArmed = false;
                    runwayPhase = 0;
                    int liftCount = CountRole(FlightDirectorEngineRole.Lift);
                    StartHoverHere(false);
                }
            }
        }

        private void UpdateTransitionLogic()
        {
            // Retract landing gear once safely airborne (stock Gear group; ENLandingLeg
            // follows it on the Ranger). StartLanding deploys it again. Scheme-agnostic.
            if (mode != FlightDirectorMode.Idle && !takeoffGearRetracted && lastAgl > 6.0 && !IsOnGround())
            {
                if (Vessel.ActionGroups != null)
                {
                    try { Vessel.ActionGroups.SetGroup(KSPActionGroup.Gear, false); }
                    catch (Exception) { }
                }
                takeoffGearRetracted = true;
            }
            if (scheme != ControlSchemeKind.VtolLift) return; // wing / rotor schemes run their own phase machine

            if (mode == FlightDirectorMode.Takeoff)
            {
                if (runwayTakeoffArmed)
                {
                    UpdateRunwayTakeoff();
                    return;
                }
                if (lastAgl >= aglTarget - 4.0 && Math.Abs(lastVs) < 2.5)
                {
                    // Take-off always finishes in Hover. Cruise is entered only by the
                    // Cruise button or Go NAV (which still auto-transitions for far targets).
                    mode = FlightDirectorMode.Hover;
                    aglTarget = Math.Max(5.0, HoverAGL);
                    statusMessage = "Hover — Hover / Cruise / NAV";
                    UpdateEngineStates();
                    Debug.Log("[FlightDirector] Hover reached");
                    LogEvent("Hover", string.Format(CultureInfo.InvariantCulture, "agl={0:F1}", lastAgl));
                }
            }
            else if (mode == FlightDirectorMode.Transition)
            {
                double speed = Vessel.srfSpeed;
                if (speed >= TransitionSpeed && lastAgl > 15.0)
                {
                    EnterCruise();
                }
                else if (lastAgl < aglTarget * 0.5 && speed < TransitionSpeed)
                {
                    mode = FlightDirectorMode.Hover;
                    ResetVerticalAccelTracking();
                    statusMessage = "Sink — returning to Hover";
                    UpdateEngineStates();
                    Debug.Log("[FlightDirector] Transition aborted (sink), back to hover");
                    LogEvent("AbortTransition", string.Format(CultureInfo.InvariantCulture, "agl={0:F1} speed={1:F1}", lastAgl, speed));
                }
            }
        }

        private void EnterCruise()
        {
            ReleaseNavRcsBrake();
            mode = FlightDirectorMode.Cruise;
            cruiseIntegral = 0.0;
            cruiseLimitState = 100.0;
            prevCruiseSpeed = Vessel.srfSpeed;
            cruiseHasPrevSpeed = true;
            liftOffTimer = 0.0;
            liftShutdownForCruise = false;
            cruisePitchAssist = 0.0;
            cruisePitchAssistIntegral = 0.0;
            lastEffectiveCruisePitch = pitchTarget;
            cruiseNavBankDeg = 0.0;
            cruiseBrakePitchDeg = 0.0;
            navBrakeLatch = false;
            navBrakeEngageTimer = 0.0;
            navBrakeReleaseTimer = 0.0;
            hasCruiseLiftFiltered = false;
            liftShutdownAge = 0.0;
            if (navGuidance && navTargetValid && Vessel != null && Vessel.mainBody != null)
                navCruiseAsl = Vessel.mainBody.GetAltitude(Vessel.CoMD);
            ResetVerticalAccelTracking();
            UpdateEngineStates();
            statusMessage = "Cruise: wing + lift assist";
            string cruiseMsg = string.Format(CultureInfo.InvariantCulture,
                "speed={0:F1} agl={1:F0} heading={2:F0}", Vessel.srfSpeed, lastAgl, headingTarget);
            Debug.Log("[FlightDirector] Cruise engaged: " + cruiseMsg);
            LogEvent("Cruise", cruiseMsg);
        }

        private void StartHoverHere(bool keepNavGuidance = false)
        {
            if (scheme == ControlSchemeKind.WingJet || scheme == ControlSchemeKind.WingRotor)
            {
                // A plane cannot hover: hold the current altitude instead.
                if (mode == FlightDirectorMode.Idle || mode == FlightDirectorMode.Armed) return;
                aglTarget = Math.Max(30.0, lastAgl);
                if (mode != FlightDirectorMode.Cruise)
                {
                    double aoa = Core != null && Core.VesselState != null ? Core.VesselState.AoA : 0.0;
                    if (double.IsNaN(aoa) || double.IsInfinity(aoa)) aoa = 0.0;
                    double pitchNow = Core != null && Core.VesselState != null ? Core.VesselState.currentPitch : 0.0;
                    if (double.IsNaN(pitchNow) || double.IsInfinity(pitchNow)) pitchNow = 0.0;
                    wing.StartAirborne(aoa, pitchNow, Vessel != null ? Vessel.srfSpeed : 0.0);
                    EnterWingCruise("level hold");
                }
                statusMessage = "Plane: holding altitude (hover unavailable)";
                return;
            }
            if (!keepNavGuidance)
                ReleaseNavRcsBrake();
            else
                SetNavRcsBrake(0.0, Vector3d.zero); // Hover+NAV manages its own RCS brake
            if (mode == FlightDirectorMode.Idle || mode == FlightDirectorMode.Armed || Vessel == null) return;
            double agl = GetAGL();
            aglTarget = Math.Max(5.0, agl);
            vsIntegral = 0.0;
            cruiseIntegral = 0.0;
            cruiseLimitState = 0.0;
            cruiseHasPrevSpeed = false;
            liftOffTimer = 0.0;
            liftShutdownForCruise = false;
            cruisePitchAssist = 0.0;
            cruisePitchAssistIntegral = 0.0;
            cruiseNavBankDeg = 0.0;
            cruiseBrakePitchDeg = 0.0;
            navBrakeLatch = false;
            navBrakeEngageTimer = 0.0;
            navBrakeReleaseTimer = 0.0;
            hasCruiseLiftFiltered = false;
            liftShutdownAge = 0.0;
            navCruiseAsl = 0.0;
            landingFreefall = false;
            hoverAppliedHeading = headingTarget;
            navHoverAsl = (keepNavGuidance && navGuidance && Vessel != null && Vessel.mainBody != null)
                ? Vessel.mainBody.GetAltitude(Vessel.CoMD) : 0.0;
            terrainGuardAgl = 0.0;
            noThrustStart = -1f;
            warnedNoThrust = false;
            bool hadNav = navGuidance;
            navArrived = false;
            if (!keepNavGuidance)
            {
                navGuidance = false;
                if (hadNav) LogEvent("NavOff", "hover");
            }
            brakeYawLatched = false;
            hoverBrakeAccel = 0.0;
            ResetVerticalAccelTracking();
            if (scheme == ControlSchemeKind.RotorVtol)
            {
                rotorVert.ResetAirborne(CollectiveNow(), RotorVtolPhase.Hover);
                hasPrevRotorVs = false;
            }
            mode = FlightDirectorMode.Hover;
            statusMessage = string.Format(CultureInfo.InvariantCulture, "Hover at {0:F0} m", aglTarget);
            Debug.Log("[FlightDirector] Hover here: " + statusMessage);
            LogEvent("HoverHere", string.Format(CultureInfo.InvariantCulture, "agl={0:F1} speed={1:F1}", agl, Vessel.srfSpeed));
        }

        private void StartCruise()
        {
            ReleaseNavRcsBrake();
            if (Vessel == null || mode == FlightDirectorMode.Idle || mode == FlightDirectorMode.Armed ||
                mode == FlightDirectorMode.Cruise || mode == FlightDirectorMode.Transition)
                return;
            if (IsOnGround())
            {
                statusMessage = "Press Take-off first — vessel is on the ground";
                return;
            }

            if (scheme == ControlSchemeKind.WingJet || scheme == ControlSchemeKind.WingRotor)
            {
                // A plane is always wing-borne: Cruise continues the current flight.
                if (mode == FlightDirectorMode.Takeoff)
                {
                    double aoa = Core != null && Core.VesselState != null ? Core.VesselState.AoA : 0.0;
                    if (double.IsNaN(aoa) || double.IsInfinity(aoa)) aoa = 0.0;
                    double pitchNow = Core != null && Core.VesselState != null ? Core.VesselState.currentPitch : 0.0;
                    if (double.IsNaN(pitchNow) || double.IsInfinity(pitchNow)) pitchNow = 0.0;
                    wing.StartAirborne(aoa, pitchNow, Vessel != null ? Vessel.srfSpeed : 0.0);
                    aglTarget = Math.Max(50.0, Math.Max(HoverAGL, Math.Min(lastAgl, 400.0)));
                }
                EnterWingCruise("manual");
                return;
            }
            if (scheme == ControlSchemeKind.RotorVtol)
            {
                if (mode == FlightDirectorMode.Takeoff)
                {
                    statusMessage = "Climb first — then Cruise / NAV";
                    return;
                }
                if (!(navGuidance && navTargetValid))
                {
                    statusMessage = "Rotor craft: Cruise only with NAV (Go NAV)";
                    return;
                }
                ResetAirplaneAutopilot();
                ClearHoverBrake();
                rotorVert.ResetAirborne(CollectiveNow(), RotorVtolPhase.Hover);
                mode = FlightDirectorMode.Cruise;
                aglTarget = Math.Max(5.0, lastAgl);
                if (Vessel != null && Vessel.mainBody != null)
                    navCruiseAsl = Vessel.mainBody.GetAltitude(Vessel.CoMD);
                LogEvent("Cruise", "rotor vtol nav");
                return;
            }

            FlightDirectorMode oldMode = mode;
            ResetAirplaneAutopilot();
            ClearHoverBrake();
            if (mode == FlightDirectorMode.Landing)
                aglTarget = Math.Max(lastAgl, 25.0);
            if (aglTarget < 25.0)
                aglTarget = 25.0;
            cruiseIntegral = 0.0;
            cruiseLimitState = 100.0;
            prevCruiseSpeed = Vessel.srfSpeed;
            cruiseHasPrevSpeed = true;
            liftOffTimer = 0.0;
            liftShutdownForCruise = false;
            cruisePitchAssist = 0.0;
            cruisePitchAssistIntegral = 0.0;
            cruiseNavBankDeg = 0.0;
            cruiseBrakePitchDeg = 0.0;
            navBrakeLatch = false;
            navBrakeEngageTimer = 0.0;
            navBrakeReleaseTimer = 0.0;
            hasCruiseLiftFiltered = false;
            liftShutdownAge = 0.0;
            navCruiseAsl = 0.0;
            ResetVerticalAccelTracking();
            mode = FlightDirectorMode.Transition;
            statusMessage = "Accelerating forward...";
            string msg = string.Format(CultureInfo.InvariantCulture,
                "manual from={0} agl={1:F1} speed={2:F1}", oldMode, lastAgl, Vessel.srfSpeed);
            Debug.Log("[FlightDirector] Cruise commanded: " + msg);
            LogEvent("EnterTransition", msg);
        }

        private void StartLiftOff()
        {
            if (Vessel == null) return;
            if (mode == FlightDirectorMode.Idle)
            {
                StartTakeoff();
                return;
            }

            double agl = GetAGL();
            if (IsOnGround())
            {
                ClearHoverBrake();
                aglTarget = HoverAGL;
                vsIntegral = 0.0;
                liftOffTimer = 0.0;
                liftShutdownForCruise = false;
                cruisePitchAssist = 0.0;
                cruisePitchAssistIntegral = 0.0;
                ResetVerticalAccelTracking();
                mode = FlightDirectorMode.Takeoff;
                statusMessage = "Takeoff...";
                Debug.Log("[FlightDirector] Lift-off from ground");
                LogEvent("LiftOff", string.Format(CultureInfo.InvariantCulture,
                    "agl={0:F1} target={1:F0}", agl, aglTarget));
                return;
            }

            ResetAirplaneAutopilot();
            aglTarget = Math.Max(agl, HoverAGL);
            vsIntegral = 0.0;
            cruiseIntegral = 0.0;
            cruiseLimitState = 0.0;
            cruiseHasPrevSpeed = false;
            liftOffTimer = 0.0;
            liftShutdownForCruise = false;
            cruisePitchAssist = 0.0;
            cruisePitchAssistIntegral = 0.0;
            ResetVerticalAccelTracking();
            mode = FlightDirectorMode.Hover;
            statusMessage = string.Format(CultureInfo.InvariantCulture, "Climbing to {0:F0} m", aglTarget);
            Debug.Log("[FlightDirector] Lift-off: " + statusMessage);
            LogEvent("LiftOff", string.Format(CultureInfo.InvariantCulture,
                "agl={0:F1} target={1:F0}", agl, aglTarget));
        }

        private void StartLanding()
        {
            if (mode == FlightDirectorMode.Idle || mode == FlightDirectorMode.Armed || mode == FlightDirectorMode.Landing)
                return;
            if (scheme == ControlSchemeKind.WingJet || scheme == ControlSchemeKind.WingRotor)
            {
                statusMessage = "Plane: runway landing is not supported yet";
                return;
            }
            // Landing starts from Hover/Low-speed translation only. Allowing it from Cruise
            // at 340 m/s drops the craft into free-fall at altitude with no safe recovery.
            if (Vessel != null)
            {
                Vector3d up = GetWorldUp();
                double hSpd = (Vessel.srf_velocity - up * Vector3d.Dot(Vessel.srf_velocity, up)).magnitude;
                double maxLandSpd = Math.Max(25.0, TransitionSpeed * 0.8);
                if ((mode == FlightDirectorMode.Cruise && scheme != ControlSchemeKind.RotorVtol) ||
                    mode == FlightDirectorMode.Transition || hSpd > maxLandSpd)
                {
                    statusMessage = string.Format(CultureInfo.InvariantCulture,
                        "Land unavailable at {0:F0} m/s — use Hover first", hSpd);
                    return;
                }
            }
            ReleaseNavRcsBrake();
            mode = FlightDirectorMode.Landing;
            // Hover+NAV already positioned the craft within ~1 m of the waypoint. Release
            // NAV precision hold for the descent: Landing stabilises horizontal velocity
            // directly and must not fight for the exact point near the ground.
            bool hadNav = navGuidance;
            navGuidance = false;
            navArrived = false;
            brakeYawLatched = false;
            hoverAppliedHeading = headingTarget;
            navHoverAsl = 0.0;
            navCruiseAsl = 0.0;
            aglTarget = 0.0;
            landingFreefall = true;
            if (scheme == ControlSchemeKind.RotorVtol)
            {
                rotorVert.ResetAirborne(CollectiveNow(), RotorVtolPhase.Descend);
                hasPrevRotorVs = false;
            }
            vsIntegral = 0.0;
            liftOffTimer = 0.0;
            liftShutdownForCruise = false;
            cruisePitchAssist = 0.0;
            cruisePitchAssistIntegral = 0.0;
            cruiseNavBankDeg = 0.0;
            ResetVerticalAccelTracking();
            // Deploy landing gear (stock Gear action group; ENLandingLeg Ranger listens to it).
            if (!IsOnGround() && Vessel.ActionGroups != null)
            {
                try { Vessel.ActionGroups.SetGroup(KSPActionGroup.Gear, true); }
                catch (Exception) { }
            }
            statusMessage = "Landing...";
            if (hadNav) LogEvent("NavOff", "landing");
            Debug.Log("[FlightDirector] Landing started");
            LogEvent("Landing", string.Format(CultureInfo.InvariantCulture, "agl={0:F1} vsi={1:F1}", lastAgl, lastVs));
        }

        private void StopAll(string message)
        {
            ReleaseNavRcsBrake();
            if (mode == FlightDirectorMode.Idle)
            {
                statusMessage = message;
                return;
            }
            if (mode == FlightDirectorMode.Armed)
            {
                LogEvent("AutopilotOff", message);
                mode = FlightDirectorMode.Idle;
                statusMessage = message;
                return;
            }

            FlightDirectorMode oldMode = mode;
            ResetAirplaneAutopilot();
            ClearHoverBrake();
            ResetVerticalAccelTracking();
            landingHoldActive = false;
            landingFreefall = false;
            navGuidance = false;
            navArrived = false;
            navActiveBrake = false;
            cruisePitchAssist = 0.0;
            cruisePitchAssistIntegral = 0.0;
            cruiseNavBankDeg = 0.0;
            takeoffGearRetracted = false;
            hoverAppliedHeading = headingTarget;
            navHoverAsl = 0.0;
            navCruiseAsl = 0.0;
            navBrakeLatch = false;
            navBrakeEngageTimer = 0.0;
            navBrakeReleaseTimer = 0.0;
            cruiseBrakePitchDeg = 0.0;
            cruiseLiftThrustFiltered = 0.0;
            hasCruiseLiftFiltered = false;
            terrainGuardAgl = 0.0;
            runwayTakeoffArmed = false;
            runwayPhase = 0;
            UpdateNavAirbrakes(false);
            RestoreBlades();
            ResetSchemeState();
            RestoreRotorMotors();

            if (usedFallbackAttitude && Core != null && Core.Attitude != null)
                Core.Attitude.Users.Remove(this);
            usedFallbackAttitude = false;

            // Touchdown may happen at 1-3 m/s vertical speed, before IsOnGround()'s
            // |vsi|<0.5 condition becomes true; any real ground contact at low AGL counts
            // as landed so the engines are shut down and the craft does not bounce away.
            bool landed = Vessel != null && (IsOnGround() || HasGroundContactWithin(4.0));
            bool keepEngines = !landed && InAtmosphere();
            if (keepEngines)
            {
                float thr = Mathf.Clamp01(lastMainThrottle);
                if (thr < 0.05f || hasRotorDrive) thr = 1f;
                if (Vessel != null && Vessel.ctrlState != null)
                    Vessel.ctrlState.mainThrottle = thr;
                if (HighLogic.LoadedSceneIsFlight && FlightInputHandler.state != null)
                    FlightInputHandler.state.mainThrottle = thr;
                savedLimits.Clear();
                savedIgnited.Clear();
            }
            else
            {
                RestoreSavedEngineState();
                if (Vessel != null && Vessel.ctrlState != null)
                    Vessel.ctrlState.mainThrottle = 0f;
                if (HighLogic.LoadedSceneIsFlight && FlightInputHandler.state != null)
                    FlightInputHandler.state.mainThrottle = 0f;
            }

            liftOffTimer = 0.0;
            liftShutdownForCruise = false;

            Debug.Log("[FlightDirector] Stop: " + message + (keepEngines ? " [engines kept, atmosphere]" : " [engines restored]"));
            telemetry.WriteEvent(oldMode.ToString(), keepEngines ? "StopKeepEngines" : "Stop", message);

            mode = FlightDirectorMode.Idle;
            vsIntegral = 0.0;
            noThrustStart = -1f;
            warnedNoThrust = false;
            statusMessage = keepEngines ? message + " (engines left on)" : message;
        }

        private void RestoreSavedEngineState()
        {
            foreach (KeyValuePair<ModuleEngines, float> kv in savedLimits)
            {
                try
                {
                    if (kv.Key != null)
                        kv.Key.thrustPercentage = kv.Value;
                }
                catch (Exception) { }
            }
            foreach (KeyValuePair<ModuleEngines, bool> kv in savedIgnited)
            {
                try
                {
                    if (kv.Key == null) continue;
                    if (kv.Value)
                    {
                        if (!kv.Key.EngineIgnited) kv.Key.Activate();
                    }
                    else
                    {
                        if (kv.Key.EngineIgnited) kv.Key.Shutdown();
                        kv.Key.thrustPercentage = 100f;
                    }
                }
                catch (Exception) { }
            }
            savedLimits.Clear();
            savedIgnited.Clear();
        }

        private bool InAtmosphere()
        {
            if (Vessel == null || Vessel.mainBody == null) return false;
            if (!Vessel.mainBody.atmosphere) return false;
            if (Vessel.altitude >= Vessel.mainBody.atmosphereDepth) return false;
            return Vessel.atmDensity > 1e-7;
        }

        private void ActivateEngine(ModuleEngines me)
        {
            if (me == null || me.EngineIgnited) return;
            try { me.Activate(); }
            catch (Exception e) { Debug.LogWarning("[FlightDirector] Activate engine failed: " + e.Message); }
        }

        private void ShutdownEngine(ModuleEngines me)
        {
            if (me == null || !me.EngineIgnited) return;
            try { me.Shutdown(); }
            catch (Exception e) { Debug.LogWarning("[FlightDirector] Shutdown engine failed: " + e.Message); }
        }

        private void SetEnginesIgnition(FlightDirectorEngineRole role, bool ignite)
        {
            HashSet<Part> handled = ignitionSeenBuffer;
            handled.Clear();
            for (int i = 0; i < engineList.Count; i++)
            {
                FlightDirectorEngine fe = engineList[i];
                if (fe == null || fe.part == null || fe.engine == null) continue;
                if (EffectiveRole(fe) != role) continue;
                if (!handled.Add(fe.part)) continue;

                MultiModeEngine mme = null;
                for (int mi = 0; mi < fe.part.Modules.Count; mi++)
                {
                    mme = fe.part.Modules[mi] as MultiModeEngine;
                    if (mme != null) break;
                }
                if (mme != null)
                {
                    try
                    {
                        if (ignite) mme.ActivateAction(null);
                        else mme.ShutdownAction(null);
                    }
                    catch (Exception e)
                    {
                        Debug.LogWarning("[FlightDirector] multimode engine ignition failed: " + e.Message);
                    }
                }
                else
                {
                    for (int j = 0; j < engineList.Count; j++)
                    {
                        FlightDirectorEngine e2 = engineList[j];
                        if (e2 == null || e2.engine == null || e2.part != fe.part) continue;
                        if (EffectiveRole(e2) != role) continue;
                        if (ignite) ActivateEngine(e2.engine); else ShutdownEngine(e2.engine);
                    }
                }
            }
            if (!ignite)
                ResetRoleLimiterToFull(role);
        }

        private void ResetRoleLimiterToFull(FlightDirectorEngineRole role)
        {
            for (int i = 0; i < engineList.Count; i++)
            {
                FlightDirectorEngine fe = engineList[i];
                if (fe == null || fe.engine == null) continue;
                if (EffectiveRole(fe) != role) continue;
                try { fe.engine.thrustPercentage = 100f; }
                catch (Exception) { }
            }
        }

        private void UpdateEngineStates()
        {
            if (mode == FlightDirectorMode.Idle) return;
            if (scheme == ControlSchemeKind.RotorVtol) return;          // rotor motors are managed by the scheme
            if (scheme == ControlSchemeKind.WingJet || scheme == ControlSchemeKind.WingRotor)
            {
                SetEnginesIgnition(FlightDirectorEngineRole.Cruise,
                    mode == FlightDirectorMode.Takeoff || mode == FlightDirectorMode.Cruise ||
                    mode == FlightDirectorMode.Transition);
                return;
            }
            bool wantLift;
            bool wantCruise;
            switch (mode)
            {
                case FlightDirectorMode.Takeoff:
                    wantLift = !runwayTakeoffArmed;
                    wantCruise = runwayTakeoffArmed;
                    break;
                case FlightDirectorMode.Hover:
                case FlightDirectorMode.Landing:
                    wantLift = true;
                    wantCruise = false;
                    break;
                case FlightDirectorMode.Transition:
                    wantLift = true;
                    wantCruise = true;
                    break;
                case FlightDirectorMode.Cruise:
                    wantCruise = true;
                    wantLift = !liftShutdownForCruise;
                    break;
                default:
                    return;
            }
            SetEnginesIgnition(FlightDirectorEngineRole.Lift, wantLift);
            SetEnginesIgnition(FlightDirectorEngineRole.Cruise, wantCruise);
        }

        private int CountEnginesIgnited(FlightDirectorEngineRole role)
        {
            int n = 0;
            for (int i = 0; i < engineList.Count; i++)
            {
                FlightDirectorEngine fe = engineList[i];
                if (fe.engine == null || EffectiveRole(fe) != role) continue;
                if (fe.engine.EngineIgnited) n++;
            }
            return n;
        }

        private void ResetAirplaneAutopilot()
        {
            if (Core == null) return;
            MechJebModuleAirplaneAutopilot plane = Core.GetComputerModule<MechJebModuleAirplaneAutopilot>();
            if (plane == null) return;
            plane.DisableSpeedHold();
            plane.DisableAltitudeHold();
            plane.DisableHeadingHold();
            plane.Enabled = false;
            if (Core.Thrust != null)
                Core.Thrust.Users.Remove(plane);
            if (Core.Attitude != null)
                Core.Attitude.Users.Remove(plane);
        }

        // ------------------------------------------------------------------
        // VTOL control
        // ------------------------------------------------------------------
        // Curved-trapezoid NAV approach envelope: speed that can still be braked to
        // vCap at dCap with the currently available decel (aero drag estimated online
        // + active thrust-vector braking with lift engines, limited by dynamic pressure).
        // At low speed in Hover/Landing, yaw the craft so the stronger tilt axis lies
        // perpendicular to the horizontal velocity (the required tilt axis for braking):
        //   - roll stronger: nose (roll axis) abeam the velocity (velocity +/- 90 deg);
        //   - pitch stronger: nose (pitch axis is right wing) along the velocity.
        // The actual braking direction remains exactly -vH; yaw only redistributes the
        // required tilt between roll and pitch so the faster axis carries it.
        // Terrain look-ahead: sample the surface along the velocity / NAV direction and
        // raise the effective AGL target so the autopilot climbs before reaching a ridge,
        // shoreline or island instead of reacting only to terrain directly below.
        // ------------------------------------------------------------------
        // Engine roles / classification
        // ------------------------------------------------------------------
        private static double ClampD(double v, double min, double max)
        {
            if (v < min) return min;
            if (v > max) return max;
            return v;
        }

        // ------------------------------------------------------------------
        // Geometry helpers
        // ------------------------------------------------------------------
        private Vector3d GetWorldUp()
        {
            if (Vessel == null || Vessel.mainBody == null) return Vector3d.up;
            Vector3d up = (Vector3d)Vessel.CoMD - (Vector3d)Vessel.mainBody.position;
            if (up.sqrMagnitude < 1e-9) return Vector3d.up;
            return up.normalized;
        }

        private double GetAGL()
        {
            if (Vessel == null || Vessel.mainBody == null) return 0.0;
            double asl = Vessel.mainBody.GetAltitude(Vessel.CoMD);
            double terrain = Vessel.terrainAltitude;
            if (Vessel.mainBody.ocean && terrain < 0.0) terrain = 0.0;
            double agl = asl - terrain;
            if (double.IsNaN(agl) || double.IsInfinity(agl)) return 0.0;
            return agl;
        }

        // KSP's Vessel.Landed flag can stay stuck true in flight when a collider that was
        // touching the ground is disabled (Ranger landing-leg wheel/foot colliders), leaving
        // a stale Part.currentCollisions entry. Never trust the flag high above the terrain,
        // and clear stale collision lists once safely airborne.
        private bool IsOnGround()
        {
            if (Vessel == null) return false;
            double agl = GetAGL();
            if (agl > 4.0) return false;
            double vsi = Vessel.verticalSpeed;
            double spd = Vessel.srfSpeed;
            bool contacts = false;
            try
            {
                List<Part> gc = Vessel.GroundContacts;
                contacts = gc != null && gc.Count > 0;
            }
            catch (Exception) { }
            // Any wheel/leg contact near the surface counts even while rolling/sliding:
            // the stale-flag problem only exists in flight above 4 m AGL.
            if (contacts && Math.Abs(vsi) < 0.5) return true;
            if (Vessel.LandedOrSplashed && Math.Abs(vsi) < 0.35 && (agl < 1.0 || spd < 2.0)) return true;
            if (agl < 1.0 && spd < 2.0 && Math.Abs(vsi) < 0.35) return true;
            return false;
        }

        private bool HasGroundContactWithin(double maxAgl)
        {
            if (Vessel == null) return false;
            if (GetAGL() > maxAgl) return false;
            try
            {
                List<Part> gc = Vessel.GroundContacts;
                return gc != null && gc.Count > 0;
            }
            catch (Exception) { return false; }
        }

        private void RepairStaleLandedFlag()
        {
            if (Vessel == null || Vessel.packed) return;
            if (!Vessel.LandedOrSplashed || Time.time - lastGroundFlagRepairTime < 0.5f) return;
            double agl = GetAGL();
            if (agl < 4.0) return;
            lastGroundFlagRepairTime = Time.time;

            bool wasLanded = Vessel.LandedOrSplashed;
            List<Part> parts = Vessel.parts;
            if (parts != null)
            {
                for (int i = 0; i < parts.Count; i++)
                {
                    Part p = parts[i];
                    if (p != null && (p.GroundContact || p.WaterContact))
                    {
                        try { p.ResetCollisions(); }
                        catch (Exception) { }
                    }
                }
            }
            try { Vessel.UpdateLandedSplashed(); }
            catch (Exception) { }
            if (wasLanded && !Vessel.LandedOrSplashed)
            {
                Debug.Log("[FlightDirector] cleared stale Vessel.Landed flag at AGL=" +
                          agl.ToString("F1", CultureInfo.InvariantCulture));
                LogEvent("LandedFlagRepair", string.Format(CultureInfo.InvariantCulture, "agl={0:F1}", agl));
            }
        }

        // ------------------------------------------------------------------
        // Telemetry
        // ------------------------------------------------------------------
        
        

        // ------------------------------------------------------------------
        // UI
        // ------------------------------------------------------------------
        }
}
