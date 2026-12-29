using System;
using System.Collections.Generic;
using System.Globalization;
using UnityEngine;
using Expansions.Serenity;
using MuMech.FlightDirector.Control;

namespace MuMech
{
    // ======================================================================
    // v2 layered control — scheme layer.
    //
    //   guidance (kinematics, scheme-agnostic)
    //     -> generic control laws (pure classes in Core/Control)
    //       -> scheme allocation here (actuators of the specific craft layout)
    //
    //   VtolLift  : lift-role ModuleEngines (Ranger) — legacy QP + tilt-thrust path, unchanged.
    //   WingJet   : wings + cruise engines (classic plane) — WingControl -> thrust limiters.
    //   WingRotor : wings + horizontal rotors (prop plane) — WingControl -> rotor collective.
    //   RotorVtol : vertical rotors (quad / helicopter) — RotorVerticalControl -> collective
    //               actuator detected at spool time (throttle-coupled / blade stick / blade deploy).
    // ======================================================================
    public partial class MechJebModuleFlightDirector
    {
        private sealed class RotorUnit
        {
            public Part part;
            public ModuleRoboticServoRotor rotor;
            public bool lift;
            public double armForward;   // fore/aft offset from CoM, normalised to [-1, 1]
            public double armRight;     // left/right offset from CoM, normalised to [-1, 1]
            public int bladeCount;
            public int inputDrivenBlades;
            public bool respondsPitch;
            public bool respondsRoll;
            public readonly List<ModuleControlSurface> blades = new List<ModuleControlSurface>(8);
            public Transform spin;      // the joint the motor turns (servoTransformName)
            private Quaternion prevSpin;
            private double spinTime = double.MinValue;
            public double Rpm;          // measured from the joint rotation, smoothed
            public bool RpmMeasured;

            /// <summary>
            /// RPM from the turn of the joint between two physics ticks. ModuleRoboticServoRotor.
            /// currentRPM is only refreshed with its UI (telemetry 20261219_012138: 0 for 50 s
            /// while the blades turned at full speed), so it is the fallback only.
            /// </summary>
            public void Sample()
            {
                if (rotor == null) return;
                if (spin == null)
                {
                    Rpm = rotor.currentRPM;
                    RpmMeasured = false;
                    return;
                }
                double now = Planetarium.GetUniversalTime();
                Quaternion cur = spin.localRotation;
                double dt = now - spinTime;
                if (dt > 0.004 && dt < 0.05)
                {
                    // Above half a turn per sample the angle is ambiguous (physics warp).
                    float ang = Quaternion.Angle(prevSpin, cur);
                    if (ang < 175f)
                    {
                        double inst = ang / 360.0 * 60.0 / dt;
                        Rpm += (inst - Rpm) * Math.Min(1.0, dt / 0.25);
                        RpmMeasured = true;
                    }
                }
                prevSpin = cur;
                spinTime = now;
            }
        }

        private sealed class BladeSavedState
        {
            public ModuleControlSurface cs;
            public double deployAngle;
            public bool modified;
        }

        private ControlSchemeKind scheme = ControlSchemeKind.None;
        private readonly WingControl wing = new WingControl();
        private readonly RotorVerticalControl rotorVert = new RotorVerticalControl();
        private double mainThrottleCommand = 1.0;
        private readonly List<RotorUnit> rotorUnits = new List<RotorUnit>(4);
        private readonly List<BladeSavedState> bladeSaved = new List<BladeSavedState>();
        private readonly Dictionary<ModuleRoboticServoRotor, bool> rotorEngageSaved =
            new Dictionary<ModuleRoboticServoRotor, bool>();
        private bool rotorInputDrivenLift;     // lift blades answer the pitch/roll stick
        private RotorCollectiveActuator rotorCollective = RotorCollectiveActuator.Unknown;
        private int rotorProbeStage;           // 0: throttle probe A, 1: probe B, 2: decided
        private double rotorProbeTime;
        private double rotorProbeMotorA, rotorProbeMotorB, rotorProbeDeployA, rotorProbeDeployB;
        private bool rotorBladeMode;           // legacy flag: collective through the stock stick channel
        private double rotorCollectiveCmd;     // collective for BladeInput / BladeDeploy actuators
        private float mixerPitchMoment;        // MJ2 pitch output captured in Drive(), feeds the blade differential
        private double bladeDiffDeg;
        private bool bladeDifferentialActive;
        private double rotorRpmRatio;
        private double rotorKtHat = 1.0;       // identified full-throttle axial acceleration (rotor planes)
        private double axialAccelF;
        private bool hasPrevAxialSpeed;
        private double prevAxialSpeed;
        private double rotorVsAccelF;
        private bool hasPrevRotorVs;
        private double prevRotorVs;
        private double wingVsAccelF;           // vertical acceleration for the wing pitch damping
        private double climbExcessF;           // slow filter of the full-throttle excess acceleration
        private bool rotorSpooling;
        private double rotorSpoolTime;
        private double rotorSpoolRpmRef;
        private double rotorSpoolSettleTime;
        private double userThrottleAtArm = 1.0;   // throttle the pilot had when FD took over
        private bool wingOnRunway;

        // Collective probe (brakes on, craft on the ground).
        private const double RotorProbeThrottleA = 0.10;
        private const double RotorProbeThrottleB = 0.25;

        // ------------------------------------------------------------------
        // Rotor / blade scan
        // ------------------------------------------------------------------
        private void ScanRotors(List<Part> parts, Vector3d worldUp)
        {
            hasRotorDrive = false;
            rotorLiftCount = 0;
            rotorCruiseCount = 0;
            rotorUnits.Clear();
            if (parts == null)
            {
                rotorCraftMode = false;
                return;
            }

            Vector3d com = HighLogic.LoadedSceneIsFlight && Vessel != null ? (Vector3d)Vessel.CoMD : Vector3d.zero;
            Transform vt = HighLogic.LoadedSceneIsFlight && Vessel != null ? Vessel.GetTransform() : null;
            for (int i = 0; i < parts.Count; i++)
            {
                Part part = parts[i];
                if (part == null || part.Modules == null) continue;
                for (int j = 0; j < part.Modules.Count; j++)
                {
                    ModuleRoboticServoRotor rotor = part.Modules[j] as ModuleRoboticServoRotor;
                    if (rotor == null) continue;
                    RotorUnit u = new RotorUnit();
                    u.part = part;
                    u.rotor = rotor;
                    u.spin = FindRotorSpin(part, rotor);
                    hasRotorDrive = true;
                    Vector3d axis = part.transform != null ? (Vector3d)part.transform.up : Vector3d.up;
                    u.lift = Math.Abs(Vector3d.Dot(axis, worldUp)) > 0.6;
                    if (u.lift) rotorLiftCount++; else rotorCruiseCount++;
                    rotorUnits.Add(u);
                }
            }

            // Blades: control-surface parts whose parent chain leads to a rotor part.
            for (int i = 0; i < parts.Count; i++)
            {
                Part part = parts[i];
                if (part == null || part.Modules == null) continue;
                for (int j = 0; j < part.Modules.Count; j++)
                {
                    ModuleControlSurface cs = part.Modules[j] as ModuleControlSurface;
                    if (cs == null) continue;
                    Part p = part.parent;
                    RotorUnit owner = null;
                    for (int depth = 0; p != null && depth < 4 && owner == null; depth++)
                    {
                        for (int k = 0; k < rotorUnits.Count; k++)
                            if (rotorUnits[k].part == p) { owner = rotorUnits[k]; break; }
                        if (owner == null) p = p.parent;
                    }
                    if (owner == null) continue;
                    owner.blades.Add(cs);
                    owner.bladeCount++;
                    bool driven = !cs.ignorePitch || !cs.ignoreYaw || !cs.ignoreRoll;
                    if (driven) owner.inputDrivenBlades++;
                    owner.respondsPitch |= !cs.ignorePitch;
                    owner.respondsRoll |= !cs.ignoreRoll;
                    bool known = false;
                    for (int k = 0; k < bladeSaved.Count; k++)
                        if (ReferenceEquals(bladeSaved[k].cs, cs)) { known = true; break; }
                    if (!known)
                        bladeSaved.Add(new BladeSavedState { cs = cs, deployAngle = cs.deployAngle });
                }
            }

            maxArmForward = 0.0;
            maxArmRight = 0.0;
            for (int i = 0; i < rotorUnits.Count; i++)
            {
                RotorUnit u = rotorUnits[i];
                if (u.part.transform == null || vt == null) continue;
                Vector3d rel = (Vector3d)u.part.transform.position - com;
                double fwd = Vector3d.Dot(rel, (Vector3d)vt.up);
                double rgt = Vector3d.Dot(rel, (Vector3d)vt.right);
                if (Math.Abs(fwd) > maxArmForward) maxArmForward = Math.Abs(fwd);
                if (Math.Abs(rgt) > maxArmRight) maxArmRight = Math.Abs(rgt);
                u.armForward = fwd;
                u.armRight = rgt;
            }
            for (int i = 0; i < rotorUnits.Count; i++)
            {
                RotorUnit u = rotorUnits[i];
                u.armForward = maxArmForward > 0.05 ? ClampD(u.armForward / maxArmForward, -1.0, 1.0) : 0.0;
                u.armRight = maxArmRight > 0.05 ? ClampD(u.armRight / maxArmRight, -1.0, 1.0) : 0.0;
            }

            rotorCraftMode = rotorLiftCount > 0 || rotorCruiseCount > 0;
            scheme = SchemeSelector.Select(CountRole(FlightDirectorEngineRole.Lift) > 0,
                CountRole(FlightDirectorEngineRole.Cruise) > 0, rotorLiftCount, rotorCruiseCount);
            rotorInputDrivenLift = scheme == ControlSchemeKind.RotorVtol && AnyInputDrivenLiftBlades();
        }

        private static Transform FindRotorSpin(Part part, ModuleRoboticServoRotor rotor)
        {
            if (part == null || part.transform == null) return null;
            Transform t = null;
            try
            {
                if (!string.IsNullOrEmpty(rotor.servoTransformName))
                    t = part.transform.Find(rotor.servoTransformName);
            }
            catch (Exception) { }
            if (t == null && part.transform.childCount > 0)
                t = part.transform.GetChild(0);
            return t;
        }

        private double maxArmForward;
        private double maxArmRight;

        private bool AnyInputDrivenLiftBlades()
        {
            for (int i = 0; i < rotorUnits.Count; i++)
                if (rotorUnits[i].lift && rotorUnits[i].inputDrivenBlades > 0) return true;
            return false;
        }

        private void SampleRotorRpm()
        {
            for (int i = 0; i < rotorUnits.Count; i++)
                rotorUnits[i].Sample();
        }

        private double MeanRotorRpmRatio(bool liftOnly)
        {
            double sum = 0.0;
            int n = 0;
            for (int i = 0; i < rotorUnits.Count; i++)
            {
                RotorUnit u = rotorUnits[i];
                if (liftOnly && !u.lift) continue;
                if (u.rotor == null) continue;
                float limit = u.rotor.rpmLimit;
                if (limit <= 1f) continue;
                sum += Math.Max(0.0, u.Rpm / limit);
                n++;
            }
            return n > 0 ? sum / n : 0.0;
        }

        private void SampleLiftRotorActuators(out double motorLimitPct, out double bladeDeployDeg)
        {
            double motor = 0.0, deploy = 0.0;
            int mn = 0, bn = 0;
            for (int i = 0; i < rotorUnits.Count; i++)
            {
                RotorUnit u = rotorUnits[i];
                if (!u.lift || u.rotor == null) continue;
                motor += u.rotor.servoMotorLimit;
                mn++;
                for (int k = 0; k < u.blades.Count; k++)
                {
                    if (u.blades[k] == null) continue;
                    deploy += u.blades[k].deployAngle;
                    bn++;
                }
            }
            motorLimitPct = mn > 0 ? motor / mn : 0.0;
            bladeDeployDeg = bn > 0 ? deploy / bn : 0.0;
        }

        // ------------------------------------------------------------------
        // Rotor motors
        // ------------------------------------------------------------------
        private void EnsureRotorMotors(bool on)
        {
            for (int i = 0; i < rotorUnits.Count; i++)
            {
                ModuleRoboticServoRotor r = rotorUnits[i].rotor;
                if (r == null || !r.servoIsMotorized) continue;
                bool was;
                if (!rotorEngageSaved.TryGetValue(r, out was))
                    rotorEngageSaved[r] = r.servoMotorIsEngaged;
                if (on != r.servoMotorIsEngaged)
                {
                    try
                    {
                        r.ToggleMotorPower();
                        Debug.Log("[FlightDirector] rotor motor " + (on ? "engaged" : "disengaged") +
                                  ": " + (rotorUnits[i].part.partInfo != null ? rotorUnits[i].part.partInfo.name : "?"));
                    }
                    catch (Exception e)
                    {
                        Debug.LogWarning("[FlightDirector] rotor motor toggle failed: " + e.Message);
                    }
                }
            }
        }

        private void RestoreRotorMotors()
        {
            foreach (KeyValuePair<ModuleRoboticServoRotor, bool> kv in rotorEngageSaved)
            {
                ModuleRoboticServoRotor r = kv.Key;
                if (r == null) continue;
                if (kv.Value != r.servoMotorIsEngaged)
                {
                    try { r.ToggleMotorPower(); } catch (Exception) { }
                }
            }
            rotorEngageSaved.Clear();
        }

        // ------------------------------------------------------------------
        // Blade actuators
        // ------------------------------------------------------------------
        // BladeDeploy: fixed-torque rotors whose blades ignore the stick. FD owns the blade
        // deploy angle and maps the collective [0..1] onto the stock limits.
        private void ApplyBladeDeploy(double collective)
        {
            double c = ClampD(collective, 0.0, 1.0);
            rotorCollectiveCmd = c;
            for (int i = 0; i < rotorUnits.Count; i++)
            {
                RotorUnit u = rotorUnits[i];
                if (!u.lift) continue;
                for (int k = 0; k < u.blades.Count; k++)
                {
                    ModuleControlSurface cs = u.blades[k];
                    BladeSavedState saved = null;
                    for (int s = 0; s < bladeSaved.Count; s++)
                        if (ReferenceEquals(bladeSaved[s].cs, cs)) { saved = bladeSaved[s]; break; }
                    if (saved == null) continue;
                    Vector2 lim = cs.deployAngleLimits;
                    double lo = saved.deployAngle - 5.0, hi = saved.deployAngle + 20.0;
                    if (lim != Vector2.zero && lim.y > lim.x) { lo = lim.x; hi = lim.y; }
                    double ang = lo + c * (hi - lo);
                    if (Math.Abs(ang - saved.deployAngle) < 1e-4 && !saved.modified) continue;
                    try
                    {
                        cs.deployAngle = (float)ang;
                        saved.modified = true;
                    }
                    catch (Exception) { }
                }
            }
        }

        // BladeInput: the stock stick channel is the collective (deployAngle is static), so
        // the attitude controller loses its pitch output. FD converts the captured pitch
        // moment into a fore/aft blade-pitch differential (more thrust ahead of the CoM
        // raises the nose).
        private void ApplyBladeDifferential(bool active, float moment)
        {
            if (rotorCollective != RotorCollectiveActuator.BladeInput) return;
            if (!active)
            {
                if (bladeDifferentialActive)
                {
                    for (int i = 0; i < bladeSaved.Count; i++)
                    {
                        BladeSavedState b = bladeSaved[i];
                        if (b.modified)
                        {
                            try { b.cs.deployAngle = (float)b.deployAngle; } catch (Exception) { }
                            b.modified = false;
                        }
                    }
                    bladeDifferentialActive = false;
                    bladeDiffDeg = 0.0;
                }
                return;
            }

            const double kDeg = 1.5;
            bladeDifferentialActive = true;
            double applied = 0.0;
            int count = 0;
            for (int i = 0; i < rotorUnits.Count; i++)
            {
                RotorUnit u = rotorUnits[i];
                if (!u.lift) continue;
                double d = kDeg * ClampD(moment, -1.0, 1.0) * u.armForward;
                for (int k = 0; k < u.blades.Count; k++)
                {
                    ModuleControlSurface cs = u.blades[k];
                    BladeSavedState saved = null;
                    for (int s = 0; s < bladeSaved.Count; s++)
                        if (ReferenceEquals(bladeSaved[s].cs, cs)) { saved = bladeSaved[s]; break; }
                    if (saved == null) continue;
                    double ang = saved.deployAngle + d;
                    Vector2 lim = cs.deployAngleLimits;
                    if (lim != Vector2.zero && lim.y > lim.x)
                        ang = ClampD(ang, lim.x, lim.y);
                    try
                    {
                        cs.deployAngle = (float)ang;
                        saved.modified = true;
                        applied += ang - saved.deployAngle;
                        count++;
                    }
                    catch (Exception) { }
                }
            }
            bladeDiffDeg = count > 0 ? applied / count : 0.0;
        }

        private void RestoreBlades()
        {
            for (int i = 0; i < bladeSaved.Count; i++)
            {
                BladeSavedState b = bladeSaved[i];
                if (!b.modified) continue;
                try { b.cs.deployAngle = (float)b.deployAngle; } catch (Exception) { }
                b.modified = false;
            }
            bladeDifferentialActive = false;
            bladeDiffDeg = 0.0;
        }

        // ------------------------------------------------------------------
        // Wing schemes (jet / prop plane)
        // ------------------------------------------------------------------
        private void ConfigureWing()
        {
            wing.RotationSpeedMS = Math.Max(20.0, RotationSpeed);
            wing.RotorAxial = scheme == ControlSchemeKind.WingRotor;
            wing.ThrottleSlewPerS = scheme == ControlSchemeKind.WingRotor ? 0.3 : 0.6;
            wing.BankCapDeg = attitudeAuthority.Valid
                ? ClampD(attitudeAuthority.BankCapDeg, 10.0, 35.0) : 30.0;
            wing.NavHoldRadiusM = Math.Max(80.0, NavHoverDist);
        }

        private void StartWingTakeoff(bool airborne)
        {
            ConfigureWing();
            ClearHoverBrake();
            if (scheme == ControlSchemeKind.WingRotor)
            {
                EnsureRotorMotors(true);
                rotorSpooling = !airborne;
                rotorSpoolTime = 0.0;
                rotorSpoolRpmRef = -1.0;
                rotorSpoolSettleTime = 0.0;
            }
            if (airborne)
            {
                double aoa = Core != null && Core.VesselState != null ? Core.VesselState.AoA : 0.0;
                if (double.IsNaN(aoa) || double.IsInfinity(aoa)) aoa = 0.0;
                double pitchNow = Core != null && Core.VesselState != null ? Core.VesselState.currentPitch : 0.0;
                if (double.IsNaN(pitchNow) || double.IsInfinity(pitchNow)) pitchNow = 0.0;
                wing.StartAirborne(aoa, pitchNow, Vessel != null ? Vessel.srfSpeed : 0.0);
                mode = FlightDirectorMode.Cruise;
                aglTarget = Math.Max(50.0, lastAgl);
                if (navGuidance && navTargetValid && Vessel != null && Vessel.mainBody != null)
                    navCruiseAsl = Vessel.mainBody.GetAltitude(Vessel.CoMD);
                wingOnRunway = false;
                statusMessage = "Plane: flight (altitude/speed/heading)";
            }
            else
            {
                double restPitch = Core != null && Core.VesselState != null ? Core.VesselState.currentPitch : 0.0;
                if (double.IsNaN(restPitch) || double.IsInfinity(restPitch)) restPitch = 0.0;
                wing.StartRoll(restPitch, headingTarget, mainThrottleCommand);
                mode = FlightDirectorMode.Takeoff;
                aglTarget = HoverAGL;
                wingOnRunway = true;
                statusMessage = rotorSpooling ? "Spooling rotors..." : "Runway roll";
                // Runway roll: SmartASS SURFACE hold at the resting pitch (no back-stick).
                pitchTarget = restPitch;
                ApplySmartAssTarget();
            }
            Debug.Log("[FlightDirector] Wing takeoff: scheme=" + scheme + " airborne=" + airborne +
                      " inputDrivenBlades=" + rotorInputDrivenLift);
        }

        private void EnterWingCruise(string why)
        {
            if (mode != FlightDirectorMode.Cruise)
            {
                mode = FlightDirectorMode.Cruise;
                aglTarget = Math.Max(30.0, Math.Max(aglTarget, Math.Min(lastAgl, 400.0)));
                if (navGuidance && navTargetValid && Vessel != null && Vessel.mainBody != null)
                    navCruiseAsl = Vessel.mainBody.GetAltitude(Vessel.CoMD);
                UpdateEngineStates();
                LogEvent("Cruise", "wing " + why);
            }
            wingOnRunway = false;
        }

        private void UpdateWingControl(double agl, double vs, Vector3d srfVel, Vector3d worldUp, double dt)
        {
            double g = FlightGlobals.getGeeForceAtPosition(Vessel.CoMD).magnitude;
            if (g < 1e-3) g = 9.81;
            double speed = Vessel.srfSpeed;
            double vUp = Vector3d.Dot(srfVel, worldUp);
            Vector3d vH = srfVel - worldUp * vUp;
            double hSpeed = vH.magnitude;
            SampleRotorRpm();
            rotorRpmRatio = MeanRotorRpmRatio(false);
            bool haveState = Core != null && Core.VesselState != null;
            double track = haveState && hSpeed > 2.0 ? Core.VesselState.HeadingFromDirection(vH) : headingTarget;
            double noseHeading = haveState ? Core.VesselState.currentHeading : headingTarget;
            if (double.IsNaN(noseHeading) || double.IsInfinity(noseHeading)) noseHeading = headingTarget;

            // axial acceleration (filtered) and the identified full-throttle acceleration
            double rawAxial = hasPrevAxialSpeed ? (speed - prevAxialSpeed) / dt : 0.0;
            hasPrevAxialSpeed = true;
            prevAxialSpeed = speed;
            axialAccelF += (rawAxial - axialAccelF) * Math.Min(1.0, dt / 0.4);
            // vertical acceleration for the pitch damping (slower filter: it steers a command)
            wingVsAccelF += (lastRawVertAccel - wingVsAccelF) * Math.Min(1.0, dt / 0.3);

            // Altitude guidance: take-off AGL, or the captured ASL while NAV steers (no
            // vertical pumping over hills); the terrain guard is a floor applied by WingControl.
            double aglCmd = aglTarget;
            if (navGuidance && navTargetValid && navCruiseAsl > 0.1 && Vessel.mainBody != null)
                aglCmd = agl + (navCruiseAsl - Vessel.mainBody.GetAltitude(Vessel.CoMD));

            double speedCmd = CruiseSpeed;
            if (navGuidance && navTargetValid && wing.Phase == WingPhase.Cruise)
            {
                // A plane cannot brake to a hover: fly the cruise speed, slowed only for big turns.
                double off = Math.Abs(MuMech.FlightDirector.Control.ControlMath.DeltaAngle(track, navBearing));
                if (off > 60.0)
                    speedCmd = Math.Min(speedCmd, Math.Max(TransitionSpeed, wing.RotationSpeedMS + 15.0));
            }

            UpdateNavIdleObservation(speed, vs, g, rawAxial, dt);
            double passive = NavIdleDecel(Math.Max(speed, 1.0));
            double throttleNow = ClampD(mainThrottleCommand, 0.0, 1.0);
            double axialFull;
            if (scheme == ControlSchemeKind.WingRotor)
            {
                // Identified while the roll or the flight runs at full throttle.
                if (throttleNow > 0.5 && speed > 5.0)
                {
                    double kObs = Math.Max(0.2, (axialAccelF + passive) / throttleNow);
                    rotorKtHat += (kObs - rotorKtHat) * Math.Min(1.0, dt / 8.0);
                    rotorKtHat = ClampD(rotorKtHat, 0.3, 10.0);
                }
                axialFull = rotorKtHat;
            }
            else
            {
                double tMax = SumEffectiveMaxThrust(FlightDirectorEngineRole.Cruise);
                axialFull = Math.Max(0.3, tMax / Math.Max(0.1, Vessel.totalMass));
            }

            if (rotorSpooling)
            {
                // Spin the rotors up with the brakes on, then start the roll. The RPM comes
                // from the joint rotation: the old 25 s timeout waited it out every time.
                rotorSpoolTime += dt;
                mainThrottleCommand = 1.0;
                wing.ThrottleState = 1.0;
                EnsureRotorMotors(true);
                SetBrakes(true);
                double rpm = MeanRotorRpmRatio(false);
                if (rpm >= 0.85 || RpmSettled(rpm, ref rotorSpoolRpmRef, ref rotorSpoolSettleTime, dt) || rotorSpoolTime >= 15.0)
                {
                    rotorSpooling = false;
                    SetBrakes(false);
                    wing.StartRoll(pitchTarget, headingTarget, 1.0);
                    statusMessage = rpm >= 0.85 ? "Runway roll" : "Roll (rotors not fully spooled)";
                    LogEvent("SpoolDone", "rpm=" + rpm.ToString("F2", CultureInfo.InvariantCulture) +
                              " t=" + rotorSpoolTime.ToString("F1", CultureInfo.InvariantCulture));
                }
                else
                {
                    statusMessage = string.Format(CultureInfo.InvariantCulture,
                        "Spooling rotors {0:F0}%", rpm * 100.0);
                }
                PushTargetsToSmartAssFields();
                lastAgl = agl; lastVs = vs; lastSpeed = speed; lastCruiseLimit = 100.0;
                return;
            }

            // Climb rate the thrust can sustain: half of the excess acceleration measured at
            // full throttle (plus what the current climb already spends).
            if (throttleNow >= 0.95)
            {
                double excess = axialAccelF * Math.Max(speed, 1.0) / g + vs;
                if (climbExcessF > 100.0) climbExcessF = excess;
                climbExcessF += (excess - climbExcessF) * Math.Min(1.0, dt / 2.0);
            }
            else
            {
                climbExcessF = 1e3;
            }
            double climbRateLimit = Math.Max(0.5, 0.5 * climbExcessF);
            lastClimbRateLimit = climbRateLimit;

            double aoa = haveState ? Core.VesselState.AoA : 0.0;
            if (double.IsNaN(aoa) || double.IsInfinity(aoa)) aoa = 0.0;
            WingControl.Output o = wing.Step(new WingControl.Input(dt, agl, aglCmd, terrainGuardAgl,
                speed, vs, track, speedCmd, headingTarget, navGuidance && navTargetValid, navBearing, navDistance,
                IsOnGround(), axialFull, passive, aoa, noseHeading, wingVsAccelF, climbRateLimit, axialAccelF));
            wingOnRunway = o.Phase == WingPhase.Roll || o.Phase == WingPhase.Rotate;

            // ---- allocation ----
            if (scheme == ControlSchemeKind.WingRotor) mainThrottleCommand = o.Throttle;
            else
            {
                mainThrottleCommand = 1.0;
                float lim = (float)ClampD(o.Throttle * 100.0, 0.0, 100.0);
                for (int i = 0; i < engineList.Count; i++)
                {
                    FlightDirectorEngine fe = engineList[i];
                    if (fe == null || fe.engine == null) continue;
                    FlightDirectorEngineRole role = EffectiveRole(fe);
                    if (role == FlightDirectorEngineRole.Cruise)
                        fe.engine.thrustPercentage = fe.engine.EngineIgnited ? lim : 100f;
                    else if (role != FlightDirectorEngineRole.Lift)
                        fe.engine.thrustPercentage = 0f;
                }
                lastCruiseLimit = lim;
                lastCruiseSpeedCmd = speedCmd;
            }

            if (o.GearRetract && !takeoffGearRetracted && Vessel.ActionGroups != null)
            {
                try { Vessel.ActionGroups.SetGroup(KSPActionGroup.Gear, false); } catch (Exception) { }
                takeoffGearRetracted = true;
            }

            if (o.Phase == WingPhase.Roll)
            {
                headingTarget = NormalizeHeading(wing.RunwayHeadingDeg);
                pitchTarget = o.PitchDeg;
                PushTargetsToSmartAssFields();   // SmartASS SURFACE holds the runway heading
            }
            else
            {
                pitchTarget = o.PitchDeg;
                ApplyDirectAttitude(o.HeadingDeg, o.PitchDeg, o.BankDeg);
            }

            if (wing.PhaseChanged)
            {
                if (o.Phase == WingPhase.Rotate)
                    LogEvent("Takeoff", "rotate speed=" + speed.ToString("F1", CultureInfo.InvariantCulture) +
                              " accel=" + axialFull.ToString("F2", CultureInfo.InvariantCulture));
                else if (o.Phase == WingPhase.Climb)
                    LogEvent("LiftOff", "agl=" + agl.ToString("F1", CultureInfo.InvariantCulture) +
                              " speed=" + wing.LiftoffSpeedMS.ToString("F1", CultureInfo.InvariantCulture) +
                              " pitch=" + wing.RotatePitchDeg.ToString("F1", CultureInfo.InvariantCulture) +
                              " bleeds=" + wing.RotateBleeds);
                else if (o.Phase == WingPhase.Cruise || o.Phase == WingPhase.NavHold)
                    EnterWingCruise(o.Phase.ToString());
            }
            if (o.Phase == WingPhase.Cruise && mode != FlightDirectorMode.Cruise) EnterWingCruise("phase");

            // Back on the runway after lift-off and rolling out: the take-off is over.
            if (!wingOnRunway && IsOnGround() && speed < 8.0)
            {
                SetBrakes(true);
                StopAll("Plane on the ground");
                return;
            }

            if (!string.IsNullOrEmpty(wing.Note)) statusMessage = wing.Note;
            else if (o.Phase == WingPhase.Roll)
                statusMessage = string.Format(CultureInfo.InvariantCulture, "Roll {0:F0} m/s (lift-off at {1:F0})", speed, wing.RotationSpeedMS);
            else if (o.Phase == WingPhase.Rotate)
                statusMessage = string.Format(CultureInfo.InvariantCulture,
                    "Lift-off: nose +{0:F0}°, {1:F0} m/s", wing.RotatePitchDeg, speed);
            else if (o.Phase == WingPhase.Climb)
                statusMessage = string.Format(CultureInfo.InvariantCulture, "Climb {0:F0} / {1:F0} m (lift-off {2:F0} m/s)",
                    agl, Math.Max(aglTarget, terrainGuardAgl), wing.LiftoffSpeedMS);
            else if (o.Phase == WingPhase.NavHold)
                statusMessage = "NAV: orbiting the point (plane cannot hover)";
            else
                statusMessage = string.Format(CultureInfo.InvariantCulture, "Flight: {0:F0} m/s, {1:F0} m", speed, agl);

            lastVsiCmd = vs;
            lastAgl = agl; lastVs = vs; lastSpeed = speed;
        }

        /// <summary>True once the RPM ratio stopped rising (KAL-throttled rotors settle below the limit).</summary>
        private static bool RpmSettled(double rpm, ref double reference, ref double settleTime, double dt)
        {
            if (reference < 0.0 || Math.Abs(rpm - reference) > 0.02)
            {
                reference = rpm;
                settleTime = 0.0;
                return false;
            }
            settleTime += dt;
            return settleTime >= 2.0;
        }

        // ------------------------------------------------------------------
        // Rotor VTOL (quad / helicopter)
        // ------------------------------------------------------------------
        private void StartRotorVtolTakeoff(bool airborne)
        {
            EnsureRotorMotors(true);
            hasPrevRotorVs = false;
            rotorVsAccelF = 0.0;
            rotorBladeMode = false;
            rotorCollectiveCmd = 0.0;
            if (airborne)
            {
                // Engaged in flight: no probe possible (the craft is flying). The torque limit
                // that follows the pilot's throttle means a throttle-coupled rotor.
                double motor, deploy;
                SampleLiftRotorActuators(out motor, out deploy);
                rotorCollective = Math.Abs(motor - 100.0 * ClampD(userThrottleAtArm, 0.0, 1.0)) < 8.0
                    ? RotorCollectiveActuator.RpmThrottle
                    : rotorInputDrivenLift ? RotorCollectiveActuator.BladeInput : RotorCollectiveActuator.BladeDeploy;
                FinishRotorCollective(motor, motor, deploy, deploy, true);
                // BladeDeploy from the air: keep the pilot's blade angle (its share of the
                // FD range) until the law moves it; BladeInput has no such information.
                double collective0 = rotorCollective == RotorCollectiveActuator.RpmThrottle
                    ? ClampD(userThrottleAtArm, 0.0, 1.0)
                    : rotorCollective == RotorCollectiveActuator.BladeDeploy ? 0.2 : 0.0;
                rotorVert.ResetAirborne(collective0, RotorVtolPhase.Hover);
                mode = FlightDirectorMode.Hover;
                aglTarget = Math.Max(10.0, lastAgl);
                statusMessage = string.Format(CultureInfo.InvariantCulture, "Hover (air start, {0:F0} m)", aglTarget);
            }
            else
            {
                rotorCollective = RotorCollectiveActuator.Unknown;
                rotorProbeStage = 0;
                rotorProbeTime = 0.0;
                rotorVert.Configure(RotorCollectiveActuator.RpmThrottle);
                rotorVert.ResetGrounded();
                mode = FlightDirectorMode.Takeoff;
                aglTarget = HoverAGL;
                rotorSpooling = true;
                rotorSpoolTime = 0.0;
                SetBrakes(true);
                statusMessage = "Spooling rotors...";
            }
            Debug.Log("[FlightDirector] Rotor VTOL takeoff: airborne=" + airborne +
                      " inputDriven=" + rotorInputDrivenLift + " units=" + rotorUnits.Count +
                      " collective=" + rotorCollective);
        }

        private void FinishRotorCollective(double motorA, double motorB, double deployA, double deployB, bool airborne)
        {
            rotorBladeMode = rotorCollective == RotorCollectiveActuator.BladeInput;
            if (rotorBladeMode || rotorCollective == RotorCollectiveActuator.BladeDeploy)
            {
                rotorVert.Configure(rotorCollective);
                if (!airborne) rotorVert.ResetGrounded();
            }
            LogEvent("RotorCollective", rotorCollective + string.Format(CultureInfo.InvariantCulture,
                " motor={0:F0}/{1:F0}% deploy={2:F1}/{3:F1} airborne={4}", motorA, motorB, deployA, deployB,
                airborne ? 1 : 0));
            Debug.Log("[FlightDirector] rotor collective: " + rotorCollective);
        }

        // Stock rotors ignore the throttle. The stock quad maps it through a KAL to the rotor
        // torque and the blade pitch (telemetry 20261219_012410: torque 0 -> 100 %, blade -1 ->
        // +15 deg with the throttle) while its blades did not answer the stick at all: there
        // the collective is the throttle and the stick is attitude authority. Two throttle
        // steps with the brakes on: whatever follows the throttle is the collective.
        private void ProbeRotorCollective(double dt)
        {
            rotorProbeTime += dt;
            double throttle = rotorProbeStage == 0 ? RotorProbeThrottleA : RotorProbeThrottleB;
            mainThrottleCommand = throttle;
            if (rotorProbeTime < 0.7) return;
            double motor, deploy;
            SampleLiftRotorActuators(out motor, out deploy);
            if (rotorProbeStage == 0)
            {
                rotorProbeMotorA = motor;
                rotorProbeDeployA = deploy;
                rotorProbeStage = 1;
                rotorProbeTime = 0.0;
                return;
            }
            rotorProbeMotorB = motor;
            rotorProbeDeployB = deploy;
            rotorProbeStage = 2;
            bool tracks = Math.Abs(rotorProbeMotorA - 100.0 * RotorProbeThrottleA) < 8.0 &&
                          Math.Abs(rotorProbeMotorB - 100.0 * RotorProbeThrottleB) < 8.0;
            bool bladesMoved = Math.Abs(rotorProbeDeployB - rotorProbeDeployA) > 1.5;
            rotorCollective = tracks || bladesMoved
                ? RotorCollectiveActuator.RpmThrottle
                : rotorInputDrivenLift ? RotorCollectiveActuator.BladeInput : RotorCollectiveActuator.BladeDeploy;
            FinishRotorCollective(rotorProbeMotorA, rotorProbeMotorB, rotorProbeDeployA, rotorProbeDeployB, false);
        }

        private double CollectiveNow()
        {
            if (rotorCollective == RotorCollectiveActuator.BladeInput ||
                rotorCollective == RotorCollectiveActuator.BladeDeploy)
                return rotorCollectiveCmd;
            return mainThrottleCommand;
        }

        private void UpdateRotorVtolControl(double agl, double vs, Vector3d srfVel, Vector3d worldUp, double dt)
        {
            double g = FlightGlobals.getGeeForceAtPosition(Vessel.CoMD).magnitude;
            if (g < 1e-3) g = 9.81;
            double hSpeed = (srfVel - worldUp * vs).magnitude;
            SampleRotorRpm();
            rotorRpmRatio = MeanRotorRpmRatio(true);

            double rawVsAccel = hasPrevRotorVs ? (vs - prevRotorVs) / dt : 0.0;
            hasPrevRotorVs = true;
            prevRotorVs = vs;
            rotorVsAccelF += (rawVsAccel - rotorVsAccelF) * Math.Min(1.0, dt / 0.5);

            RotorVerticalMode vm = mode == FlightDirectorMode.Takeoff ? RotorVerticalMode.Takeoff
                : mode == FlightDirectorMode.Landing ? RotorVerticalMode.Landing : RotorVerticalMode.Hover;
            double aFlare = rotorCollective == RotorCollectiveActuator.BladeInput ||
                            rotorCollective == RotorCollectiveActuator.BladeDeploy ? 2.5 : 1.5;
            RotorVerticalControl.Output o = rotorVert.Step(new RotorVerticalControl.Input(
                dt, agl, Math.Max(aglTarget, terrainGuardAgl), vs, rotorVsAccelF, rotorRpmRatio,
                IsOnGround(), vm, hSpeed, aFlare));
            // The legacy hover/landing tilt code reads this flag to switch from free-fall drift
            // damping to the gentle flare tilt.
            landingFreefall = rotorVert.Descent.Freefall;
            lastRotorCollectiveLaw = o.Collective;

            if (rotorSpooling)
            {
                rotorSpoolTime += dt;
                SetBrakes(true);
                EnsureRotorMotors(true);
                if (rotorCollective == RotorCollectiveActuator.Unknown)
                    ProbeRotorCollective(dt);
                if (rotorCollective != RotorCollectiveActuator.Unknown &&
                    (o.Phase != RotorVtolPhase.Spool || rotorSpoolTime >= 60.0))
                {
                    rotorSpooling = false;
                    SetBrakes(false);
                    LogEvent("SpoolDone", "rpm=" + rotorRpmRatio.ToString("F2", CultureInfo.InvariantCulture) +
                              " lag=" + rotorVert.ActuatorLagS.ToString("F2", CultureInfo.InvariantCulture) +
                              " t=" + rotorSpoolTime.ToString("F1", CultureInfo.InvariantCulture));
                }
                else
                {
                    statusMessage = rotorCollective == RotorCollectiveActuator.Unknown
                        ? "Spooling: finding collective"
                        : string.Format(CultureInfo.InvariantCulture, "Spooling rotors {0:F0}%", rotorRpmRatio * 100.0);
                }
            }

            // ---- allocation: collective ----
            switch (rotorCollective)
            {
                case RotorCollectiveActuator.BladeInput:
                    mainThrottleCommand = 1.0;              // the stock throttle does nothing to these rotors
                    rotorCollectiveCmd = o.Collective;      // blade pitch through the stock channel
                    break;
                case RotorCollectiveActuator.BladeDeploy:
                    mainThrottleCommand = 1.0;
                    ApplyBladeDeploy(o.Collective);
                    break;
                default:
                    if (!rotorSpooling) mainThrottleCommand = o.Collective;   // RPM collective
                    break;
            }

            // ---- allocation: horizontal / attitude ----
            if (mode == FlightDirectorMode.Cruise && !(navGuidance && navTargetValid))
            {
                // A quad cannot "cruise": hold station unless NAV is steering.
                mode = FlightDirectorMode.Hover;
                aglTarget = Math.Max(5.0, agl);
            }
            if ((mode == FlightDirectorMode.Hover || mode == FlightDirectorMode.Cruise) && navGuidance && navTargetValid)
            {
                RefreshNavTargetInfo(worldUp);
                ApplyNavGuidance(agl, vs, worldUp, dt);
                if (mode == FlightDirectorMode.Cruise && navDistance <= Math.Max(30.0, NavHoverDist) && Vessel.srfSpeed < 10.0)
                {
                    mode = FlightDirectorMode.Hover;
                    aglTarget = Math.Max(5.0, agl);
                    statusMessage = "NAV: at point — hovering";
                    UpdateEngineStates();
                }
            }
            else
            {
                UpdateHorizontalBrake(agl, vs, worldUp, dt);
            }

            // Blade differential only once airborne and spun up (MJ2 saturates its outputs at low RPM).
            bool diffActive = rotorCollective == RotorCollectiveActuator.BladeInput && !IsOnGround() && rotorRpmRatio > 0.6 &&
                              (o.Phase == RotorVtolPhase.Climb || o.Phase == RotorVtolPhase.Hover || o.Phase == RotorVtolPhase.Descend);
            ApplyBladeDifferential(diffActive, mixerPitchMoment);

            // ---- mode transitions ----
            if (o.Landed)
            {
                SetBrakes(true);
                StopAll("Landed");
                return;
            }
            if (o.Arrived && mode == FlightDirectorMode.Takeoff)
            {
                mode = FlightDirectorMode.Hover;
                aglTarget = Math.Max(5.0, HoverAGL);
                statusMessage = "Hover — Cruise / NAV";
                UpdateEngineStates();
                LogEvent("Hover", "agl=" + agl.ToString("F1", CultureInfo.InvariantCulture));
            }
            if (!string.IsNullOrEmpty(rotorVert.Note)) statusMessage = rotorVert.Note;
            else if (o.Phase == RotorVtolPhase.Spool)
                statusMessage = string.Format(CultureInfo.InvariantCulture, "Spooling rotors {0:F0}%", rotorRpmRatio * 100.0);
            else if (o.Phase == RotorVtolPhase.Release)
                statusMessage = "Lift-off...";
            else if (o.Phase == RotorVtolPhase.Climb)
                statusMessage = string.Format(CultureInfo.InvariantCulture, "Climb {0:F0} / {1:F0} m", agl, Math.Max(aglTarget, terrainGuardAgl));
            else if (o.Phase == RotorVtolPhase.Hover)
                statusMessage = string.Format(CultureInfo.InvariantCulture, "Hover at {0:F0} m", Math.Max(aglTarget, terrainGuardAgl));

            lastVsiCmd = o.VsiCmd;
            lastACmd = o.FeedAccel;
            lastAgl = agl; lastVs = vs; lastSpeed = Vessel.srfSpeed;
        }

        // ------------------------------------------------------------------
        // Shared helpers
        // ------------------------------------------------------------------
        private void SetBrakes(bool on)
        {
            if (Vessel == null || Vessel.ActionGroups == null) return;
            try { Vessel.ActionGroups.SetGroup(KSPActionGroup.Brakes, on); } catch (Exception) { }
        }

        private void ApplyDirectAttitude(double headingDeg, double pitchDeg, double bankDeg)
        {
            if (Core == null || Core.Attitude == null || Vessel == null) return;
            Quaternion q = Quaternion.AngleAxis((float)NormalizeHeading(headingDeg), Vector3.up)
                           * Quaternion.AngleAxis((float)-pitchDeg, Vector3.right)
                           * Quaternion.AngleAxis((float)-bankDeg, Vector3.forward);
            Core.Attitude.attitudeTo((QuaternionD)q, AttitudeReference.SURFACE_NORTH, this, true, true, true);
            hoverDirectAttitude = true;
        }

        private void ResetSchemeState()
        {
            wing.Reset();
            rotorSpooling = false;
            rotorSpoolTime = 0.0;
            rotorSpoolRpmRef = -1.0;
            rotorSpoolSettleTime = 0.0;
            rotorCollective = RotorCollectiveActuator.Unknown;
            rotorProbeStage = 0;
            rotorProbeTime = 0.0;
            rotorBladeMode = false;
            rotorCollectiveCmd = 0.0;
            mixerPitchMoment = 0f;
            hasPrevAxialSpeed = false;
            axialAccelF = 0.0;
            hasPrevRotorVs = false;
            rotorVsAccelF = 0.0;
            wingVsAccelF = 0.0;
            climbExcessF = 1e3;
            mainThrottleCommand = 1.0;
            wingOnRunway = false;
        }
    }
}
