using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using UnityEngine;
using MuMech.FlightDirector;
using MuMech.FlightDirector.Control;

namespace MuMech
{
    public partial class MechJebModuleFlightDirector : DisplayModule
    {
private void ApplyHoverBrakeAttitude()
        {
            if (Core == null || Core.Attitude == null) return;
            double effPitch = ClampD(pitchTarget + hoverBrakePitch, -90.0, 90.0);
            Quaternion q = Quaternion.AngleAxis((float)NormalizeHeading(headingTarget), Vector3.up)
                           * Quaternion.AngleAxis((float)-effPitch, Vector3.right)
                           * Quaternion.AngleAxis(0f, Vector3.forward);
            Core.Attitude.attitudeTo((QuaternionD)q, AttitudeReference.SURFACE_NORTH, this, true, true, true);
            hoverDirectAttitude = true;
        }

        
private bool TryGetNavTarget(out string name, out Vector3d worldPos, out double alt)
        {
            name = "";
            worldPos = Vector3d.zero;
            alt = 0.0;
            if (Vessel == null || Vessel.mainBody == null) return false;
            try
            {
                NavWaypoint nav = NavWaypoint.fetch;
                if (nav != null && nav.IsActive && nav.Body != null && nav.Body == Vessel.mainBody)
                {
                    double lat = nav.Latitude;
                    double lon = nav.Longitude;
                    string wpName = "";
                    try
                    {
                        FinePrint.WaypointManager wm = FinePrint.WaypointManager.Instance();
                        if (wm != null && wm.Waypoints != null)
                        {
                            for (int i = 0; i < wm.Waypoints.Count; i++)
                            {
                                FinePrint.Waypoint wp = wm.Waypoints[i];
                                if (wp == null || wp.celestialBody != Vessel.mainBody) continue;
                                if (Math.Abs(wp.latitude - lat) < 1e-6 && Math.Abs(wp.longitude - lon) < 1e-6)
                                {
                                    wpName = wp.name;
                                    break;
                                }
                            }
                        }
                    }
                    catch (Exception) { }
                    if (string.IsNullOrEmpty(wpName))
                        wpName = string.Format(CultureInfo.InvariantCulture, "NAV {0:F2}, {1:F2}", lat, lon);
                    name = wpName;
                    alt = nav.Altitude;
                    worldPos = nav.Body.GetWorldSurfacePosition(lat, lon, Vessel.altitude);
                    return true;
                }
                ITargetable tgt = FlightGlobals.fetch != null ? FlightGlobals.fetch.VesselTarget : null;
                if (tgt != null)
                {
                    Vessel tv = tgt.GetVessel();
                    if (tv != null && tv != Vessel && tv.mainBody == Vessel.mainBody)
                    {
                        name = tgt.GetDisplayName();
                        if (string.IsNullOrEmpty(name)) name = tgt.GetName();
                        worldPos = (Vector3d)tv.CoMD;
                        return true;
                    }
                }
            }
            catch (Exception) { }
            return false;
        }

        
private void RefreshNavTargetInfo(Vector3d worldUp)
        {
            string name;
            Vector3d pos;
            double alt;
            navTargetValid = TryGetNavTarget(out name, out pos, out alt);
            if (!navTargetValid)
            {
                navTargetName = "";
                navDistance = 0.0;
                navBearing = 0.0;
                navTargetWorldPos = Vector3d.zero;
                return;
            }
            navTargetName = name;
            navTargetWorldPos = pos;
            Vector3d h = pos - (Vector3d)Vessel.CoMD;
            h -= worldUp * Vector3d.Dot(h, worldUp);
            navDistance = h.magnitude;
            if (navDistance > 0.25 && Core != null && Core.VesselState != null)
                navBearing = Core.VesselState.HeadingFromDirection(h);
            else
                navBearing = headingTarget;
        }

        
private double NavIdleSeedDecel(double v)
        {
            if (Vessel == null) return 1.0;
            return NavIdleModel.SeedDecel(IdleSeedContext(v));
        }

        
private NavIdleModel.SeedContext IdleSeedContext(double v)
        {
            double g = FlightGlobals.getGeeForceAtPosition(Vessel.CoMD).magnitude;
            if (g < 1e-3) g = 9.81;
            return new NavIdleModel.SeedContext(v, g, Vessel.atmDensity, Vessel.totalMass,
                navDragCdA, ClampD(NavBrakeDecel, 0.5, 4.0));
        }

        
private double NavIdleDecel(double v)
        {
            if (Vessel == null) return 1.0;
            return v2NavIdle.Decel(v, IdleSeedContext(v));
        }

        
private void UpdateNavIdleObservation(double speed, double vs, double g, double accel, double dt)
        {
            if (Vessel == null || speed < 30.0) return;
            // v2 core calculator: bins live in NavIdleModel (see src/Core/NavIdleModel.cs).
            // The RCS brake deceleration is a known force: NavIdleModel takes it out and keeps
            // learning while it fires (Ranger 20261219_010836: no low-speed bin ever learned).
            v2NavIdle.Observe(new NavIdleModel.ObserveContext(
                speed, vs, g, accel, dt,
                SumFinalThrust(FlightDirectorEngineRole.Lift),
                SumFinalThrust(FlightDirectorEngineRole.Cruise),
                Vessel.totalMass, lastCruiseLimit,
                navDragCdA, ClampD(NavBrakeDecel, 0.5, 4.0), Vessel.atmDensity,
                navRcsBrakeActive,
                navRcsBrakeActive && navRcsAvailNow > 0.05 ? navRcsThrottleCmd * navRcsAvailNow : 0.0,
                cruiseBrakePitchDeg >= 1.0, navAirbrakesDeployed));
        }

private const double NavOvershootDistM = 1500.0;

        private double NavBrakeCapability(double v)
        {
            if (v < 0.1) v = 0.1;
            double aIdle = NavIdleDecel(v);
            double a = 0.8 * aIdle + navRcsBonusNow;
            double floor = ClampD(NavBrakeDecel * 0.5, 0.35, 2.0);
            if (a < floor) a = floor;
            return Math.Max(0.35, a);
        }

        
private double NavHandoffAccel()
        {
            double g = 9.81;
            if (Vessel != null)
            {
                g = FlightGlobals.getGeeForceAtPosition(Vessel.CoMD).magnitude;
                if (g < 1e-3) g = 9.81;
            }
            // Backward tilt of the lift vector is a pitch-axis motion on a wing-borne craft;
            // cap with pitch authority, not max(pitch, roll), and keep 25% safety.
            double pitchCap = ClampD(attitudeAuthority.TiltPitchCapDeg, 1.5, 15.0);
            return Math.Max(0.6, g * Math.Tan(pitchCap * Mathf.Deg2Rad) * 0.75);
        }

        
private double ComputeRcsBrakeAccel(Vector3d worldForceDir)
        {
            return RcsBrakeModel.ComputeRetroAccel(Vessel, worldForceDir);
        }

        
private void HoldNavRcsGroup()
        {
            if (navRcsGroupHeld || Vessel == null || Vessel.ActionGroups == null) return;
            try
            {
                navRcsGroupWasOn = Vessel.ActionGroups[KSPActionGroup.RCS];
                if (!navRcsGroupWasOn)
                    Vessel.ActionGroups.SetGroup(KSPActionGroup.RCS, true);
                navRcsGroupHeld = true;
            }
            catch (Exception) { navRcsGroupHeld = false; }
        }

        
private void RestoreNavRcsGroup()
        {
            if (navRcsGroupHeld && !navRcsGroupWasOn && Vessel != null && Vessel.ActionGroups != null)
            {
                try { Vessel.ActionGroups.SetGroup(KSPActionGroup.RCS, false); }
                catch (Exception) { }
            }
            navRcsGroupHeld = false;
            navRcsGroupWasOn = false;
        }

        
private void ReleaseNavRcsBrake()
        {
            RestoreNavRcsGroup();
            navRcsBrakeActive = false;
            navRcsThrottleCmd = 0.0;
            navRcsCmdX = 0f;
            navRcsCmdY = 0f;
            navRcsCmdZ = 0f;
            navRcsAvailNow = 0.0;
            navRcsBonusNow = 0.0;
        }

        
private void SetNavRcsBrake(double throttle, Vector3d worldForceDir)
        {
            if (Vessel == null || throttle <= 0.005 || worldForceDir.sqrMagnitude < 1e-8)
            {
                navRcsBrakeActive = false;
                navRcsThrottleCmd = 0.0;
                navRcsCmdX = 0f;
                navRcsCmdY = 0f;
                navRcsCmdZ = 0f;
                return;
            }
            Transform vt = Vessel.GetTransform();
            if (vt == null)
            {
                navRcsBrakeActive = false;
                navRcsThrottleCmd = 0.0;
                navRcsCmdX = navRcsCmdY = navRcsCmdZ = 0f;
                return;
            }
            // FlightCtrlState translation axes produce force along the negative vessel-local
            // direction (MechJeb RCSController convention: X=right, Y=local z, Z=local y).
            Vector3d localForce = Quaternion.Inverse(vt.rotation) * (Vector3)worldForceDir.normalized;
            float t = (float)ClampD(throttle, 0.0, 1.0);
            navRcsCmdX = Mathf.Clamp(-(float)localForce.x * t, -1f, 1f);
            navRcsCmdZ = Mathf.Clamp(-(float)localForce.y * t, -1f, 1f);
            navRcsCmdY = Mathf.Clamp(-(float)localForce.z * t, -1f, 1f);
            navRcsThrottleCmd = ClampD(throttle, 0.0, 1.0);
            bool wasActive = navRcsBrakeActive;
            navRcsBrakeActive = true;
            if (!wasActive)
            {
                Debug.Log("[FlightDirector] NAV RCS brake engaged: aRcs=" +
                          navRcsAvailNow.ToString("F2", CultureInfo.InvariantCulture) +
                          " bonus=" + navRcsBonusNow.ToString("F2", CultureInfo.InvariantCulture));
            }
        }

        
private double ComputeNavApproachSpeedCmd(double dt)
        {
            double dHover = Math.Max(30.0, NavHoverDist);
            double vCap = Math.Min(15.0, Math.Sqrt(3.0 * Math.Max(0.0, dHover - 2.0)));
            if (Vessel == null)
            {
                navRcsAvailNow = 0.0;
                navRcsBonusNow = 0.0;
                return CruiseSpeed;
            }
            double g = FlightGlobals.getGeeForceAtPosition(Vessel.CoMD).magnitude;
            if (g < 1e-3) g = 9.81;

            double aHand = NavHandoffAccel();
            double vHand = Math.Max(NavSpeed, 40.0);
            double dHand = dHover + Math.Max(0.0, (vHand * vHand - vCap * vCap) / (2.0 * aHand));

            Vector3d worldUp = GetWorldUp();
            Vector3d vH = Vessel.srf_velocity - worldUp * Vector3d.Dot(Vessel.srf_velocity, worldUp);
            double aRcs = vH.sqrMagnitude > 25.0 ? ComputeRcsBrakeAccel(-vH.normalized) : 0.0;
            navRcsAvailNow = aRcs;
            navRcsBonusNow = Math.Min(8.0, 0.75 * aRcs);
            navIdleDebug = NavIdleDecel(Math.Max(1.0, Vessel.srfSpeed));

            // Integrate up to the cruise speed. (The 0.1.157 "observed top speed" anchor
            // ratcheted the command down to V+5 on the plateau: 20261218_201528/201922,
            // speed slid 107->45 and 97->70 m/s at ~13% throttle. Removed.)
            double maxV = Math.Max(CruiseSpeed, vHand + 5.0);
            // v2 planning calculator: src/Core/NavApproachProfile.cs
            double rawCmd = NavApproachProfile.SpeedCommand(navDistance, dHover, vCap,
                vHand, dHand, CruiseSpeed, maxV, aHand, NavBrakeCapability,
                out navBrakeCapNow);
            return CapNavSpeedForTurn(rawCmd);
        }

        
        private double CapNavSpeedForTurn(double speed)
        {
            if (Core == null || Core.VesselState == null || !navTargetValid) return speed;
            double off = Mathf.DeltaAngle((float)Core.VesselState.currentHeading, (float)navBearing);
            if (Math.Abs(off) > 45.0)
            {
                // Slow down before a large heading change (e.g. returning to KSC with the
                // target behind): a banked turn at 340 m/s has a huge radius; ~90 m/s turns
                // in a few seconds and the bank controller keeps the velocity in the turn.
                double turnSpeed = Math.Max(70.0, Math.Min(TransitionSpeed, 110.0));
                if (speed > turnSpeed) speed = turnSpeed;
            }
            return speed;
        }

        
private void ToggleNavGuidance()
        {
            if (navGuidance)
            {
                navGuidance = false;
                navArrived = false;
                ReleaseNavRcsBrake();
                navBrakeLatch = false;
                navBrakeEngageTimer = 0.0;
                navBrakeReleaseTimer = 0.0;
                cruiseBrakePitchDeg = 0.0;
                navCruiseAsl = 0.0;
                navHoverAsl = 0.0;
                ClearHoverBrake();
                statusMessage = "NAV: off";
                if (Vessel != null) LogEvent("NavOff", "");
                return;
            }
            if (mode == FlightDirectorMode.Idle || mode == FlightDirectorMode.Armed) return;
            RefreshNavTargetInfo(GetWorldUp());
            if (!navTargetValid)
            {
                statusMessage = "NAV: no active target (select a waypoint/target on the map)";
                return;
            }
            navGuidance = true;
            navArrived = false;
            if (Vessel != null && Vessel.mainBody != null)
            {
                double asl = Vessel.mainBody.GetAltitude(Vessel.CoMD);
                if (mode == FlightDirectorMode.Hover)
                    navHoverAsl = asl;
                else if (mode == FlightDirectorMode.Cruise || mode == FlightDirectorMode.Transition)
                    navCruiseAsl = asl;
            }
            statusMessage = string.Format(CultureInfo.InvariantCulture,
                "NAV: to {0} ({1:F0} m)", navTargetName, navDistance);
            // In Cruise/Transition heading is slewed gradually by UpdateHorizontalBrake
            // (and refused if the target is already behind at high speed).
            Debug.Log("[FlightDirector] NAV on: " + statusMessage);
            LogEvent("NavOn", navTargetName + " " + navDistance.ToString("F0", CultureInfo.InvariantCulture));
            // Long NAV leg while hovering in an SSTO: go wing-borne instead of strafing
            // sideways at NavSpeed. Short targets keep precision Hover+NAV translation.
            double cruiseTriggerDist = Math.Max(1000.0, NavHoverDist * 4.0);
            if (mode == FlightDirectorMode.Hover && navDistance > cruiseTriggerDist &&
                (CanTransition() || scheme == ControlSchemeKind.RotorVtol))
                StartCruise();
        }

        
private void ApplyTiltAttitude(Vector3d aCmdH, Vector3d worldUp, double maxTiltDeg = 15.0)
        {
            if (Core == null || Core.Attitude == null || Vessel == null) return;
            double g = FlightGlobals.getGeeForceAtPosition(Vessel.CoMD).magnitude;
            if (g < 1e-3) g = 9.81;
            double q = Math.Max(Vessel.dynamicPressurekPa, 0.02);
            double safeDeg = ClampD(1.15 / q * Mathf.Rad2Deg, 1.5, 15.0);
            double requestedDeg = ClampD(maxTiltDeg, 0.0, 15.0);
            double baseMaxDeg = Math.Min(requestedDeg, safeDeg);
            VesselState vsn = Core.VesselState;
            Vector3d eastRef = vsn != null ? vsn.east : Vector3d.right;
            Vector3d upRef = vsn != null ? vsn.up : worldUp;
            Vector3d northRef = vsn != null ? vsn.north : Vector3d.forward;

            // Heading changes are slew-limited while direct attitude is active: an abrupt
            // headingTarget jump (e.g. while tilted in Hover+NAV) used to swing nose/pitch/
            // roll through large angles and throw the craft off the station.
            if (!hoverDirectAttitude) hoverAppliedHeading = headingTarget;
            double hdgStep = ClampD(attitudeAuthority.RateYawCapDeg, 4.0, 12.0) *
                             Math.Max(Time.fixedDeltaTime, 0.0001);
            double hdgDiff = Mathf.DeltaAngle((float)hoverAppliedHeading, (float)headingTarget);
            if (Math.Abs(hdgDiff) > hdgStep)
                hoverAppliedHeading = NormalizeHeading(hoverAppliedHeading + Math.Sign(hdgDiff) * hdgStep);
            else
                hoverAppliedHeading = NormalizeHeading(headingTarget);
            // Per-axis dynamic tilt limits from torque/inertia: forward acceleration
            // tilts around the pitch (right) axis, lateral acceleration around roll (nose).
            Vector3d fwdH = eastRef * Math.Sin(hoverAppliedHeading * Mathf.Deg2Rad)
                            + northRef * Math.Cos(hoverAppliedHeading * Mathf.Deg2Rad);
            Vector3d rightH = eastRef * Math.Cos(hoverAppliedHeading * Mathf.Deg2Rad)
                              - northRef * Math.Sin(hoverAppliedHeading * Mathf.Deg2Rad);
            double aFwd = Vector3d.Dot(aCmdH, fwdH);
            double aLat = Vector3d.Dot(aCmdH, rightH);
            double pitchCapDeg = Math.Min(baseMaxDeg, attitudeAuthority.TiltPitchCapDeg);
            double rollCapDeg = Math.Min(baseMaxDeg, attitudeAuthority.TiltRollCapDeg);
            double aFwdMax = g * Math.Tan(pitchCapDeg * Mathf.Deg2Rad);
            double aLatMax = g * Math.Tan(rollCapDeg * Mathf.Deg2Rad);
            aFwd = ClampD(aFwd, -aFwdMax, aFwdMax);
            aLat = ClampD(aLat, -aLatMax, aLatMax);
            aCmdH = fwdH * aFwd + rightH * aLat;
            double baseMaxRad = baseMaxDeg * Mathf.Deg2Rad;
            double aMax = g * Math.Tan(baseMaxRad);
            double aMag = aCmdH.magnitude;
            if (aMag > aMax && aMag > 1e-9) aCmdH *= aMax / aMag;

            Vector3d thrustDirWorld = worldUp * g + aCmdH;
            if (thrustDirWorld.sqrMagnitude < 1e-9) thrustDirWorld = worldUp;
            thrustDirWorld.Normalize();
            Vector3d thrustDirRef = new Vector3d(
                Vector3d.Dot(thrustDirWorld, eastRef),
                Vector3d.Dot(thrustDirWorld, upRef),
                Vector3d.Dot(thrustDirWorld, northRef));
            // Keep heading, tilt the craft so the actual aggregate default lift thrust axis
            // (which can be canted relative to the hull, e.g. Ranger ~4 deg) points along
            // g*up + aCmd. Aligning the hull instead left a constant horizontal thrust bias
            // that caused takeoff/hover drift and near-ground landing instability when the
            // tilt cap was small.
            Quaternion qLevel = Quaternion.AngleAxis((float)hoverAppliedHeading, Vector3.up);
            Vector3d liftAxisAbstract;
            Quaternion qTilt;
            if (TryGetLiftThrustAxisAbstract(out liftAxisAbstract))
            {
                Vector3 fLevel = qLevel * (Vector3)liftAxisAbstract;
                qTilt = Quaternion.FromToRotation(fLevel, (Vector3)thrustDirRef);
            }
            else
            {
                qTilt = Quaternion.FromToRotation(Vector3.up, (Vector3)thrustDirRef);
            }
            Quaternion qTarget = qTilt * qLevel;
            Core.Attitude.attitudeTo((QuaternionD)qTarget, AttitudeReference.SURFACE_NORTH, this, true, true, true);
            hoverDirectAttitude = true;
        }

        
private void ApplyNavGuidance(double agl, double vs, Vector3d worldUp, double dt)
        {
            if (Core == null || Core.Attitude == null || Vessel == null) return;
            if (!navTargetValid)
            {
                navGuidance = false;
                ClearHoverBrake();
                return;
            }
            Vector3d vH = Vessel.srf_velocity - worldUp * vs;
            Vector3d errH = navTargetWorldPos - (Vector3d)Vessel.CoMD;
            errH -= worldUp * Vector3d.Dot(errH, worldUp);
            double dist = errH.magnitude;
            double vHmag = vH.magnitude;
            // Available horizontal deceleration: tilt capability + passive drag + RCS retro.
            // Telemetry 20261218_160902: the old fixed sqrt(2*0.8*d) profile with a hard
            // NavSpeed cap let the craft cross the point at 8-21 m/s and loop 116-241 m
            // away for 44-74 s, because tilt saturated at 15 deg and the RCS assist was
            // released at the handoff.
            double g = FlightGlobals.getGeeForceAtPosition(Vessel.CoMD).magnitude;
            if (g < 1e-3) g = 9.81;
            double maxTiltDeg = ClampD(Math.Max(attitudeAuthority.TiltPitchCapDeg,
                attitudeAuthority.TiltRollCapDeg), 8.0, 25.0);
            if (mode == FlightDirectorMode.Landing)
            {
                // Keep horizontal corrections gentle near touchdown.
                double nearGround = ClampD(agl / 15.0, 0.0, 1.0);
                maxTiltDeg = Math.Min(maxTiltDeg, Math.Max(1.2, 6.0 * nearGround));
            }
            double aDrag = NavIdleDecel(Math.Max(vHmag, 1.0));
            double aRcs = vHmag > 25.0 ? ComputeRcsBrakeAccel(-vH.normalized) : 0.0;
            navRcsAvailNow = aRcs;
            navRcsBonusNow = Math.Min(8.0, 0.75 * aRcs);
            // v2 planning calculator: src/Core/HoverApproachProfile.cs
            double speedCmd = HoverApproachProfile.SpeedCommand(dist, maxTiltDeg, aDrag,
                navRcsBonusNow, g, NavSpeed, out double aBrakeHover);
            Vector3d vDes = dist > 1e-4 ? errH / dist * speedCmd : Vector3d.zero;
            Vector3d aCmdH = (vDes - vH) * 1.6;
            if (dist < 1.0)
                aCmdH *= ClampD(dist, 0.2, 1.0);
            hoverBrakeAccel = ClampD(aCmdH.magnitude, 0.0, 8.0); // telemetry visibility
            ApplyTiltAttitude(aCmdH, worldUp, maxTiltDeg);
            // RCS retro-assist while above the profile; the RCS group is held through
            // Hover+NAV and released once the craft is slow near the target.
            if (navRcsAvailNow > 0.2 && vHmag > speedCmd + 1.5 && vHmag > 1.0)
            {
                double maxA = Math.Min(8.0, 0.75 * navRcsAvailNow);
                double aCmdR = ClampD((vHmag - speedCmd) * 1.2, 0.0, maxA);
                if (aCmdR > 0.05)
                {
                    HoldNavRcsGroup();
                    SetNavRcsBrake(aCmdR / Math.Max(0.2, navRcsAvailNow), -vH / vHmag);
                }
                else
                {
                    SetNavRcsBrake(0.0, Vector3d.zero);
                }
            }
            else if (vHmag < NavSpeed + 5.0 || navRcsAvailNow <= 0.2)
            {
                SetNavRcsBrake(0.0, Vector3d.zero);
                ReleaseNavRcsBrake();
            }

            if (!navArrived && dist < 2.0 && vH.magnitude < 1.0)
            {
                navArrived = true;
                statusMessage = string.Format(CultureInfo.InvariantCulture, "NAV: at {0}", navTargetName);
            }
            else if (navArrived && dist > 5.0)
                navArrived = false;
        }

        
private void UpdateHorizontalBrake(double agl, double vs, Vector3d worldUp, double dt)
        {
            RefreshNavTargetInfo(worldUp);
            navActiveBrake = false;
            brakeYawActive = false;
            bool hoverNavPhase = mode == FlightDirectorMode.Hover && navGuidance && navTargetValid;
            if (mode != FlightDirectorMode.Cruise || !navGuidance || !navTargetValid)
            {
                if (mode != FlightDirectorMode.Cruise) cruiseNavBankDeg = 0.0;
                if (!hoverNavPhase)
                    ReleaseNavRcsBrake(); // Hover+NAV phase manages its own RCS below
                navBrakeLatch = false;
                navBrakeEngageTimer = 0.0;
                navBrakeReleaseTimer = 0.0;
                cruiseBrakePitchDeg = 0.0;
                navLastBrakeTrim = 0.0;
            }
            if (navGuidance && navTargetValid && mode == FlightDirectorMode.Cruise)
                navApproachSpeedCmd = ComputeNavApproachSpeedCmd(dt);
            else
                navApproachSpeedCmd = CruiseSpeed;
            if (navGuidance && !navTargetValid)
            {
                navGuidance = false;
                navArrived = false;
                statusMessage = "NAV: target lost";
                if (mode == FlightDirectorMode.Hover || mode == FlightDirectorMode.Landing)
                    ClearHoverBrake();
            }

            bool manualHorizontal = (mode == FlightDirectorMode.Hover || mode == FlightDirectorMode.Landing) &&
                (Math.Abs(manualX) > 0.001f || Math.Abs(manualZ) > 0.001f);
            if (manualHorizontal)
            {
                if (navGuidance)
                {
                    navGuidance = false;
                    navArrived = false;
                    statusMessage = "NAV: manual control";
                    if (Vessel != null) LogEvent("NavOff", "manual");
                }
                manualTiltActive = true;
            }
            if (manualTiltActive && (mode == FlightDirectorMode.Hover || mode == FlightDirectorMode.Landing))
            {
                Vector3d vHman = Vessel.srf_velocity - worldUp * vs;
                if (!manualHorizontal && vHman.magnitude < 0.25)
                {
                    manualTiltActive = false;
                    hoverBrakePitch = 0.0;
                    ClearHoverBrake();
                    return;
                }
                Vector3d fwdH = Vector3d.zero;
                Vector3d rightH = Vector3d.zero;
                Transform vt = Vessel.GetTransform();
                if (vt != null)
                {
                    Vector3d nose = (Vector3d)vt.up;
                    fwdH = nose - worldUp * Vector3d.Dot(nose, worldUp);
                    if (fwdH.sqrMagnitude > 1e-4) fwdH.Normalize();
                    Vector3d right = (Vector3d)vt.right;
                    rightH = right - worldUp * Vector3d.Dot(right, worldUp);
                    if (rightH.sqrMagnitude > 1e-4) rightH.Normalize();
                }
                Vector3d input = fwdH * manualZ + rightH * manualX;
                if (input.magnitude > 1.0) input.Normalize();
                Vector3d vDes = input * NavSpeed;
                Vector3d aCmdH = (vDes - vHman) * 2.0;
                ApplyTiltAttitude(aCmdH, worldUp);
                return;
            }

            if (navGuidance && navTargetValid && mode == FlightDirectorMode.Cruise)
            {
                Vector3d vHhand = Vessel.srf_velocity - worldUp * vs;
                double vNow = vHhand.magnitude;
                // Hand off to Hover+NAV on the same horizontal-speed curve that the Cruise
                // profile uses below dHand: vHand = max(NavSpeed, 40), no 600 m cap.
                double handoffDist = Math.Max(30.0, NavHoverDist);
                double vCapHand = Math.Min(15.0, Math.Sqrt(3.0 * Math.Max(0.0, handoffDist - 2.0)));
                double vHand = Math.Max(NavSpeed, 40.0);
                double aHandoff = NavHandoffAccel();
                double triggerDist = handoffDist +
                    Math.Max(0.0, (vNow * vNow - vCapHand * vCapHand) / (2.0 * aHandoff));
                if (vNow <= vHand && navDistance <= triggerDist)
                {
                    StartHoverHere(true);
                    statusMessage = string.Format(CultureInfo.InvariantCulture,
                        "NAV: approach — hover ({0:F0} m)", navDistance);
                    Debug.Log("[FlightDirector] NAV approach -> Hover: dist=" +
                              navDistance.ToString("F0", CultureInfo.InvariantCulture) +
                              " speed=" + vNow.ToString("F1", CultureInfo.InvariantCulture));
                    return;
                }
            }

            if (navGuidance && navTargetValid && mode == FlightDirectorMode.Cruise)
            {
                // Coordinated bank-to-turn toward the waypoint: bank angle is driven by the
                // angle between the horizontal velocity track and the bearing to the target.
                // The nose follows the velocity track instead of yawing at the bearing
                // without bank (which produced a large sideslip orbit around the target).
                Vector3d vHsteer = Vessel.srf_velocity - worldUp * vs;
                double hsSteer = vHsteer.magnitude;
                double maxBank = Math.Max(1.0, Math.Min(35.0, attitudeAuthority.BankCapDeg));
                if (hsSteer > 3.0 && Core != null && Core.VesselState != null)
                {
                    double trackHdg = Core.VesselState.HeadingFromDirection(vHsteer);
                    double courseErr = Mathf.DeltaAngle((float)trackHdg, (float)navBearing);
                    if (navDistance < NavOvershootDistM && hsSteer > 1.2 * Math.Max(NavSpeed, 40.0))
                    {
                        // Overshoot guard: this close and still far above the hand-off speed,
                        // the craft will pass the point. Fly straight and brake; turn back
                        // only once slow enough (Ranger 20261219_010836: 150 m/s arrival,
                        // U-turn at low altitude, into the terrain).
                        courseErr = 0.0;
                        statusMessage = "NAV: overshoot — braking before turn-around";
                    }
                    cruiseNavBankDeg = ClampD(courseErr * 1.5, -maxBank, maxBank);
                    headingTarget = NormalizeHeading(trackHdg);
                    PushTargetsToSmartAssFields();
                }
                else
                {
                    cruiseNavBankDeg = 0.0;
                }
            }
            else if (navGuidance && navTargetValid && mode == FlightDirectorMode.Transition)
            {
                double actualHdg = Core != null && Core.VesselState != null
                    ? Core.VesselState.currentHeading
                    : headingTarget;
                // Always steer toward the NAV bearing, even when the target is behind at
                // high speed: banked turn + speed reduction handles a U-turn without
                // disarming NAV. Rate limit is the coordinated-turn rate for the bank cap.
                double bankCapDeg = Math.Max(1.0, Math.Min(35.0, attitudeAuthority.BankCapDeg));
                double maxRateDeg = Math.Min(15.0,
                    9.81 * Math.Tan(bankCapDeg * Mathf.Deg2Rad) / Math.Max(Vessel.srfSpeed, 10.0) * Mathf.Rad2Deg);
                double step = maxRateDeg * Math.Max(dt, 0.001);
                double diff = Mathf.DeltaAngle((float)headingTarget, (float)navBearing);
                if (Math.Abs(diff) > 0.2)
                {
                    double turn = ClampD(diff, -step, step);
                    if (Math.Abs(turn) > 0.001)
                    {
                        headingTarget = NormalizeHeading(headingTarget + turn);
                        PushTargetsToSmartAssFields();
                    }
                }
            }
            if (navGuidance && navTargetValid && mode == FlightDirectorMode.Cruise)
            {
                Vector3d vHnav = Vessel.srf_velocity - worldUp * vs;
                double vHmag = vHnav.magnitude;
                double excess = vHmag - navApproachSpeedCmd;
                double dtSafe = Math.Max(dt, 0.0001);

                // Discrete brake latch with hysteresis + dwell: engage after 0.3 s above
                // 2 m/s speed excess, release after 1.5 s below 0.5 m/s. Drives airbrakes,
                // RCS translation brake and the optional climb-brake pitch together.
                if (!navBrakeLatch)
                {
                    if (excess > 2.0 && vHmag > 120.0)
                    {
                        navBrakeEngageTimer += dtSafe;
                        if (navBrakeEngageTimer >= 0.3)
                        {
                            navBrakeLatch = true;
                            navBrakeReleaseTimer = 0.0;
                        }
                    }
                    else
                    {
                        navBrakeEngageTimer = 0.0;
                    }
                }
                else
                {
                    if (excess < 0.5)
                    {
                        navBrakeReleaseTimer += dtSafe;
                        if (navBrakeReleaseTimer >= 1.5)
                        {
                            navBrakeLatch = false;
                            navBrakeEngageTimer = 0.0;
                        }
                    }
                    else
                    {
                        navBrakeReleaseTimer = 0.0;
                    }
                }
                navActiveBrake = navBrakeLatch;
                navLastBrakeTrim = navBrakeLatch ? ClampD(excess * 1.2, 0.25, 5.0) : 0.0;

                    // Hold the RCS action group only while the brake latch is engaged so
                // attitude control is not perturbed outside braking; restore it when released.
                if (navBrakeLatch && navRcsAvailNow > 0.2) HoldNavRcsGroup();
                else RestoreNavRcsGroup();

                if (navBrakeLatch && navRcsAvailNow > 0.2 && vHmag > 1.0)
                {
                    double maxA = Math.Min(8.0, 0.75 * navRcsAvailNow);
                    double aCmd = ClampD(excess * 0.8, 0.0, maxA);
                    if (aCmd > 0.05)
                    {
                        double rcsThrottle = ClampD(aCmd / Math.Max(0.2, navRcsAvailNow), 0.0, 1.0);
                        SetNavRcsBrake(rcsThrottle, -vHnav / vHmag);
                    }
                    else
                    {
                        SetNavRcsBrake(0.0, Vector3d.zero);
                    }
                }
                else
                {
                    SetNavRcsBrake(0.0, Vector3d.zero);
                }

                // Climb-tolerant nose-up braking: when speed is above the profile, add a
                // bounded positive pitch offset (AoA <= 12 deg) that increases drag and tilts
                // lift-engine thrust backwards. It may climb; the ASL-hold altitude loop
                // brings the craft back after the brake releases. No craft-specific numbers.
                double brakeTarget = 0.0;
                if (excess > 1.0 && vHmag > 1.0)
                {
                    double aoa = 0.0;
                    if (Core != null && Core.VesselState != null)
                    {
                        aoa = Core.VesselState.AoA.Value;
                        if (double.IsNaN(aoa) || double.IsInfinity(aoa)) aoa = 0.0;
                    }
                    double maxExtra = ClampD(12.0 - aoa, 0.0, 10.0);
                    brakeTarget = ClampD(excess * 0.9, 0.0, maxExtra);
                }
                double upStep = 6.0 * dtSafe;
                double downStep = 3.0 * dtSafe;
                if (cruiseBrakePitchDeg < brakeTarget)
                    cruiseBrakePitchDeg = Math.Min(brakeTarget, cruiseBrakePitchDeg + upStep);
                else
                    cruiseBrakePitchDeg = Math.Max(brakeTarget, cruiseBrakePitchDeg - downStep);
            }
            if (mode == FlightDirectorMode.Hover && navGuidance && navTargetValid)
            {
                hoverBrakePitch = 0.0;
                ApplyNavGuidance(agl, vs, worldUp, dt);
                return;
            }
            if (mode != FlightDirectorMode.Hover && mode != FlightDirectorMode.Landing)
            {
                // Cruise keeps its own direct attitude (altitude-hold pitch) and active
                // braking tilt; only Transition returns to pure SmartASS here.
                if (mode == FlightDirectorMode.Transition && (hoverDirectAttitude || Math.Abs(hoverBrakePitch) > 1e-6))
                    ClearHoverBrake();
                return;
            }

            // Vector hover/landing braking: tilt the lift thrust opposite the full horizontal
            // velocity (pitch + roll components in the heading frame), not just nose-up pitch.
            // QP lift allocation holds the vertical target, so tilted lift engines automatically
            // boost thrust by ~1/cos(theta) and the horizontal component decelerates the craft.
            Vector3d vH = Vessel.srf_velocity - worldUp * vs;
            double hSpeed = vH.magnitude;
            double g = FlightGlobals.getGeeForceAtPosition(Vessel.CoMD).magnitude;
            if (g < 1e-3) g = 9.81;
            if (mode == FlightDirectorMode.Landing && landingFreefall)
            {
                // Free-fall phase: no vertical support. If there is horizontal drift, tilt
                // the lift axis by 15 deg opposite v_H and produce a small thrust along it;
                // the vertical loop adds the matching Fz = Fh/tan(15 deg), so the craft
                // keeps falling (g - aCorr/tan(15 deg)) while the horizontal speed is
                // corrected. With no drift the engine command is zero: pure free fall.
                if (hSpeed > 0.15)
                {
                    double aCorr = Math.Min(1.5, hSpeed * 1.5);
                    double thetaDeg = LandingFreefallTiltDegFor(aCorr);
                    Vector3d dirH = -vH / hSpeed;
                    Vector3d aCmdTilt = dirH * (g * Math.Tan(thetaDeg * Mathf.Deg2Rad));
                    ApplyTiltAttitude(aCmdTilt, worldUp, thetaDeg);
                    hoverBrakeAccel = aCorr;
                }
                else
                {
                    hoverBrakeAccel = 0.0;
                    ApplyTiltAttitude(Vector3d.zero, worldUp, 15.0);
                }
                hoverBrakePitch = 0.0;
                return;
            }

            double aTarget = 0.0;
            double maxTiltDeg = 15.0;
            double hBrakeThreshold = mode == FlightDirectorMode.Landing ? 0.03 : 0.5;
            if (hSpeed > hBrakeThreshold)
            {
                if (mode == FlightDirectorMode.Landing)
                {
                    // Damp residual horizontal velocity gently all the way to touchdown;
                    // keep at least ~2 deg of tilt authority near the ground.
                    aTarget = Math.Min(8.0, hSpeed * 1.5);
                    double nearGround = ClampD(agl / 15.0, 0.0, 1.0);
                    maxTiltDeg = Math.Min(maxTiltDeg, Math.Max(2.0, 6.0 * nearGround));
                    aTarget = Math.Min(aTarget, g * Math.Tan(maxTiltDeg * Mathf.Deg2Rad));
                }
                else
                {
                    aTarget = Math.Min(8.0, Math.Max(0.4, hSpeed));
                }
            }

            double brakeRateDeg = ClampD(Math.Max(attitudeAuthority.RatePitchCapDeg,
                attitudeAuthority.RateRollCapDeg), 2.0, 15.0);
            double maxDeltaA = g * Math.Tan(brakeRateDeg * Mathf.Deg2Rad) * dt;
            hoverBrakeAccel += ClampD(aTarget - hoverBrakeAccel, -maxDeltaA, maxDeltaA);
            if (hoverBrakeAccel < 0.02) hoverBrakeAccel = 0.0;

            if (mode == FlightDirectorMode.Landing)
            {
                // Keep direct attitude active throughout Landing (even at zero horizontal
                // speed) so the lift thrust axis stays vertical and does not fall back to a
                // stale SmartASS pitch while descending.
                Vector3d aCmdH = (hSpeed > 0.03 && hoverBrakeAccel > 0.02 && maxTiltDeg > 0.05)
                    ? -vH / hSpeed * hoverBrakeAccel
                    : Vector3d.zero;
                ApplyTiltAttitude(aCmdH, worldUp, maxTiltDeg);
                hoverBrakePitch = 0.0;
            }
            else if (hSpeed > 0.5 && hoverBrakeAccel > 0.02 && maxTiltDeg > 0.05)
            {
                UpdateBrakeYawAlign(vH, worldUp, dt);
                Vector3d aCmdH = -vH / hSpeed * hoverBrakeAccel;
                ApplyTiltAttitude(aCmdH, worldUp, maxTiltDeg);
                hoverBrakePitch = 0.0;
            }
            else
            {
                hoverBrakePitch = 0.0;
                if (hoverDirectAttitude && !manualTiltActive)
                    ClearHoverBrake();
            }
        }

        
private void UpdateBrakeYawAlign(Vector3d vH, Vector3d worldUp, double dt)
        {
            brakeYawActive = false;
            if (Vessel == null || Core == null || Core.VesselState == null) return;
            // Auto-yaw is only a low-speed Hover aid. During Landing it amplified the
            // attitude error and spun the craft near the ground, so Landing never yaws.
            if (mode != FlightDirectorMode.Hover)
            {
                brakeYawLatched = false;
                return;
            }
            double agl = GetAGL();
            if (agl < 15.0)
            {
                brakeYawLatched = false;
                return;
            }
            double hSpeed = vH.magnitude;
            if (hSpeed < 3.0)
            {
                brakeYawLatched = false;
                return;
            }
            // Hysteresis: start aligning only above 5 m/s, keep until speed drops below 3 m/s.
            if (!brakeYawLatched && hSpeed < 5.0) return;
            if (Vessel.srfSpeed > 100.0)
            {
                brakeYawLatched = false;
                return;
            }

            double pitchCap = attitudeAuthority.TiltPitchCapDeg;
            double rollCap = attitudeAuthority.TiltRollCapDeg;
            bool rollStronger = rollCap > pitchCap * 1.15;
            bool pitchStronger = pitchCap > rollCap * 1.15;
            if (!rollStronger && !pitchStronger)
            {
                brakeYawLatched = false;
                return;
            }
            brakeAxisRoll = rollStronger;

            Vector3d vh = vH / hSpeed;
            Vector3d east = Core.VesselState.east;
            Vector3d north = Core.VesselState.north;
            double vEast = Vector3d.Dot(vh, east);
            double vNorth = Vector3d.Dot(vh, north);
            double velHeading = NormalizeHeading(Math.Atan2(vEast, vNorth) * Mathf.Rad2Deg);
            double desired;
            if (rollStronger)
            {
                double a = NormalizeHeading(velHeading + 90.0);
                double b = NormalizeHeading(velHeading - 90.0);
                desired = Math.Abs(Mathf.DeltaAngle((float)headingTarget, (float)a))
                          <= Math.Abs(Mathf.DeltaAngle((float)headingTarget, (float)b)) ? a : b;
            }
            else
            {
                double a = velHeading;
                double b = NormalizeHeading(velHeading + 180.0);
                desired = Math.Abs(Mathf.DeltaAngle((float)headingTarget, (float)a))
                          <= Math.Abs(Mathf.DeltaAngle((float)headingTarget, (float)b)) ? a : b;
            }

            // Latch the yaw target: do not chase small velocity-direction changes every tick.
            if (!brakeYawLatched ||
                Math.Abs(Mathf.DeltaAngle((float)brakeYawTargetDeg, (float)desired)) > 20.0)
            {
                brakeYawTargetDeg = desired;
                brakeYawLatched = true;
            }
            brakeYawActive = true;

            double delta = Mathf.DeltaAngle((float)headingTarget, (float)brakeYawTargetDeg);
            if (Math.Abs(delta) > 0.5)
            {
                double yawRateLimit = ClampD(
                    Math.Sqrt(Math.Max(0.0, attitudeAuthority.AlphaYaw) * 0.2)
                    * Mathf.Rad2Deg * 0.8, 3.0, 12.0);
                double step = yawRateLimit * Math.Max(dt, 0.0001);
                headingTarget = NormalizeHeading(headingTarget + ClampD(delta, -step, step));
                // Keep SmartASS user fields consistent so GUI sync does not revert auto-yaw.
                MechJebModuleSmartASS smart = Core.GetComputerModule<MechJebModuleSmartASS>();
                if (smart != null) smart.srfHdg.Val = headingTarget;
            }
        }

        
private void UpdateTerrainGuard(double agl, double vs, Vector3d worldUp)
        {
            terrainGuardAgl = 0.0;
            if (Vessel == null || Vessel.mainBody == null)
            {
                terrainAheadMaxAsl = 0.0;
                terrainLookahead = 0.0;
                return;
            }
            bool guardActive = mode == FlightDirectorMode.Cruise || mode == FlightDirectorMode.Transition ||
                ((mode == FlightDirectorMode.Hover || mode == FlightDirectorMode.Landing) &&
                 (navGuidance || manualTiltActive) && Vessel.srfSpeed > 2.0) ||
                (mode == FlightDirectorMode.Landing && Vessel.srfSpeed > 8.0);
            if (!guardActive || !InAtmosphere())
            {
                terrainAheadMaxAsl = 0.0;
                terrainLookahead = 0.0;
                lastTerrainScanTime = -100f;
                return;
            }

            double aslNow = Vessel.mainBody.GetAltitude(Vessel.CoMD);
            double groundNow = Math.Max(0.0, aslNow - agl);
            double speed = Vessel.srfSpeed;

            if (Time.time - lastTerrainScanTime > 0.15f || terrainLookahead <= 0.0)
            {
                lastTerrainScanTime = Time.time;
                double look = ClampD(speed * 12.0, 500.0, 5500.0);
                // With NAV do not look far past the destination: terrain beyond the waypoint
                // must not force a permanent climb near it (was pushing >400 m ASL near island).
                if (navGuidance && navTargetValid)
                {
                    double margin = (mode == FlightDirectorMode.Hover || mode == FlightDirectorMode.Landing)
                        ? 100.0 : 200.0;
                    look = Math.Min(look, Math.Max(150.0, navDistance + margin));
                }
                terrainLookahead = look;
                double maxTerr = groundNow;

                Vector3d vH = Vessel.srf_velocity - worldUp * vs;
                Vector3d dir = vH - worldUp * Vector3d.Dot(vH, worldUp);
                if (dir.sqrMagnitude > 9.0)
                {
                    dir.Normalize();
                }
                else
                {
                    Transform vt = Vessel.GetTransform();
                    Vector3d nose = vt != null ? (Vector3d)vt.up : worldUp;
                    dir = nose - worldUp * Vector3d.Dot(nose, worldUp);
                    if (dir.sqrMagnitude > 1e-4) dir.Normalize();
                    else dir = Vector3d.forward;
                }
                SampleTerrainAlong(dir, look, groundNow, ref maxTerr);

                if (navGuidance && navTargetValid)
                {
                    Vector3d toNav = navTargetWorldPos - (Vector3d)Vessel.CoMD;
                    toNav -= worldUp * Vector3d.Dot(toNav, worldUp);
                    if (toNav.sqrMagnitude > 1.0)
                    {
                        Vector3d navDir = toNav.normalized;
                        if (Vector3d.Dot(navDir, dir) < 0.94)
                            SampleTerrainAlong(navDir, look, groundNow, ref maxTerr);
                    }
                }
                terrainAheadMaxAsl = maxTerr;
            }

            // TerrainClearance is the margin over terrain ahead; aglTarget is the normal
            // altitude over ground below. Taking max(aglTarget, TerrainClearance) here made
            // the TerrainClearance setting ineffective whenever aglTarget was larger.
            double clearance = Math.Max(20.0, TerrainClearance);
            double guard = terrainAheadMaxAsl + clearance - groundNow;
            if (guard > aglTarget) terrainGuardAgl = guard;
        }

        
private void SampleTerrainAlong(Vector3d horizontalDir, double look, double groundNow, ref double maxTerr)
        {
            CelestialBody body = Vessel.mainBody;
            const int samples = 18;
            for (int i = 1; i <= samples; i++)
            {
                double frac = i / (double)samples;
                double dist = look * Math.Pow(frac, 1.3);
                Vector3d p = (Vector3d)Vessel.CoMD + horizontalDir * dist;
                double lat = body.GetLatitude(p);
                double lon = body.GetLongitude(p);
                double t = body.TerrainAltitude(lat, lon, true);
                if (double.IsNaN(t) || double.IsInfinity(t)) continue;
                if (t < 0.0) t = 0.0;
                if (t > maxTerr) maxTerr = t;
            }
        }

        
private void UpdateCruisePitchAssist(double vs, double vsiCmd, double dt)
        {
            if (mode != FlightDirectorMode.Cruise)
            {
                cruisePitchAssist = 0.0;
                cruisePitchAssistIntegral = 0.0;
                lastEffectiveCruisePitch = pitchTarget;
                return;
            }
            const double assistLimitDeg = 15.0;
            double assistSlewDeg = Math.Min(4.0, Math.Max(0.5, attitudeAuthority.RatePitchCapDeg));
            double vsErr = vsiCmd - vs;
            double g = FlightGlobals.getGeeForceAtPosition(Vessel.CoMD).magnitude;
            if (g < 1e-3) g = 9.81;
            double weight = Math.Max(1.0, Vessel.totalMass * g);
            double liftFrac = SumVerticalLiftThrust(GetWorldUp()) / weight;
            double target;
            double aoa = 0.0;
            if (Core != null && Core.VesselState != null)
            {
                aoa = Core.VesselState.AoA.Value;
                if (double.IsNaN(aoa) || double.IsInfinity(aoa)) aoa = 0.0;
            }

            if (cruiseBrakePitchDeg > 0.25)
            {
                // Climb-tolerant nose-up braking owns the pitch now; hold the learned wing
                // trim instead of letting the altitude PI fight the brake. Once the brake
                // releases, the ASL-hold altitude loop compensates the climb smoothly.
                target = cruisePitchAssistIntegral;
            }
            else
            {
                // Wing is primary in Cruise. While lift engines still carry weight, raise
                // the nose so the vertical loop can unload them down to zero; once wing-borne
                // (lift engines unloaded/off) use pitch PI to hold vertical speed.
                if (liftFrac > 0.04 && vsErr > -1.0 && aoa < 12.0)
                    cruisePitchAssistIntegral += (0.5 + 1.2 * ClampD(liftFrac, 0.0, 1.0)) * dt;
                else if (vsErr < 0.0 || aoa < 12.0)
                    cruisePitchAssistIntegral += vsErr * 0.5 * dt;
                cruisePitchAssistIntegral = ClampD(cruisePitchAssistIntegral,
                    -assistLimitDeg, assistLimitDeg);
                target = cruisePitchAssistIntegral
                         + ClampD(vsErr * 0.7, -1.5, 1.5)
                         - ClampD(vertAccelFiltered * 0.15, -1.0, 1.0);
                if (aoa >= 12.0)
                    target = Math.Min(target, cruisePitchAssistIntegral);
                target = ClampD(target, -assistLimitDeg, assistLimitDeg);
            }

            double maxStep = assistSlewDeg * dt;
            cruisePitchAssist = ClampD(
                cruisePitchAssist + ClampD(target - cruisePitchAssist, -maxStep, maxStep),
                -assistLimitDeg, assistLimitDeg);
            lastEffectiveCruisePitch = ClampD(pitchTarget + cruisePitchAssist + cruiseBrakePitchDeg, -90.0, 90.0);
        }

        
private void ApplyCruiseDirectAttitude()
        {
            if (mode != FlightDirectorMode.Cruise) return;
            if (Core == null || Core.Attitude == null || Vessel == null) return;
            double effPitch = ClampD(pitchTarget + cruisePitchAssist + cruiseBrakePitchDeg, -90.0, 90.0);
            double bankDeg = 0.0;
            if (navGuidance && navTargetValid)
            {
                double maxBank = Math.Max(1.0, Math.Min(35.0, attitudeAuthority.BankCapDeg));
                bankDeg = ClampD(cruiseNavBankDeg, -maxBank, maxBank);
            }
            lastEffectiveCruisePitch = effPitch;
            Quaternion q = Quaternion.AngleAxis((float)NormalizeHeading(headingTarget), Vector3.up)
                           * Quaternion.AngleAxis((float)-effPitch, Vector3.right)
                           * Quaternion.AngleAxis((float)-bankDeg, Vector3.forward);
            Core.Attitude.attitudeTo((QuaternionD)q, AttitudeReference.SURFACE_NORTH, this, true, true, true);
            hoverDirectAttitude = true;
        }

        
private static double LandingFreefallTiltDegFor(double aCorr)
        {
            // Small drift uses a small tilt (less attitude swing / vertical kick); 0.9+ m/s^2
            // uses the full 15 deg allowed by ApplyTiltAttitude.
            return ClampD(3.0 + 12.0 * (aCorr / 0.9), 3.0, 15.0);
        }


        private void UpdateVTOLControl()
        {
            // Defensive: even if MechJebCore.Drive was interrupted before reaching this module,
            // the throttle must carry the scheme's allocation output (1 for engine limiters,
            // the collective for rotor schemes).
            float thrOut = (float)ClampD(mainThrottleCommand, 0.0, 1.0);
            if (Vessel != null && Vessel.ctrlState != null) Vessel.ctrlState.mainThrottle = thrOut;
            if (HighLogic.LoadedSceneIsFlight && FlightInputHandler.state != null)
                FlightInputHandler.state.mainThrottle = thrOut;
            lastMainThrottle = thrOut;
            Vector3d worldUp = GetWorldUp();
            double agl = GetAGL();
            Vector3d srfVel = Vessel.srf_velocity;
            double vs = Vector3d.Dot(srfVel, worldUp);
            double dt = Math.Max(Time.fixedDeltaTime, 0.0001);

            manualX = manualY = manualZ = 0f;
            if (HighLogic.LoadedSceneIsFlight && FlightInputHandler.state != null)
            {
                float mx = FlightInputHandler.state.X;
                float my = FlightInputHandler.state.Y;
                float mz = FlightInputHandler.state.Z;
                if (Math.Abs(mx) > 0.08f) manualX = Mathf.Clamp(mx, -1f, 1f);
                if (Math.Abs(my) > 0.08f) manualY = Mathf.Clamp(my, -1f, 1f);
                if (Math.Abs(mz) > 0.08f) manualZ = Mathf.Clamp(mz, -1f, 1f);
            }

            double rawVertAccel = hasPrevVsForAccel ? (vs - prevVsForAccel) / dt : 0.0;
            hasPrevVsForAccel = true;
            prevVsForAccel = vs;
            lastRawVertAccel = rawVertAccel;
            vertAccelFiltered = 0.5 * vertAccelFiltered + 0.5 * rawVertAccel;
            // ---- scheme dispatch: guidance above, plant-specific allocation below ----
            if (scheme == ControlSchemeKind.WingJet || scheme == ControlSchemeKind.WingRotor)
            {
                RefreshNavTargetInfo(worldUp);
                if (navGuidance && !navTargetValid)
                {
                    navGuidance = false;
                    navArrived = false;
                    statusMessage = "NAV: target lost";
                }
                UpdateTerrainGuard(agl, vs, worldUp);
                UpdateWingControl(agl, vs, srfVel, worldUp, dt);
                return;
            }
            if (scheme == ControlSchemeKind.RotorVtol)
            {
                UpdateTerrainGuard(agl, vs, worldUp);
                UpdateRotorVtolControl(agl, vs, srfVel, worldUp, dt);
                return;
            }
            UpdateHorizontalBrake(agl, vs, worldUp, dt);
            UpdateTerrainGuard(agl, vs, worldUp);

            double g = FlightGlobals.getGeeForceAtPosition(Vessel.CoMD).magnitude;
            if (g < 1e-3) g = 9.81;
            double vsiCmd;
            double verticalAccelFF = 0.0;
            double effAglTarget = Math.Max(aglTarget, terrainGuardAgl);
            landingHoldActive = false;
            if (mode == FlightDirectorMode.Landing)
            {
                double hSpeed = (srfVel - worldUp * vs).magnitude;
                // Free fall with horizontal damping until the required braking acceleration
                // reaches what the lift engines can provide with margin. Then flare with
                // constant deceleration aFlare and profile v = sqrt(vTouch^2 + 2*aFlare*(AGL-0.55)).
                double twr = ComputeVerticalTWR();
                double aMaxUp = Math.Max(0.3, g * Math.Max(0.05, twr - 1.0));
                double aFlare = Math.Min(6.0, Math.Max(0.5, 0.5 * aMaxUp));
                const double vTouch = 2.0;
                const double aglTouch = 0.55;
                if (landingFreefall)
                {
                    double hAbove = Math.Max(0.1, agl - aglTouch);
                    double aReq = (vs * vs - vTouch * vTouch) / (2.0 * hAbove);
                    if (aReq >= aFlare || agl <= 1.5)
                        landingFreefall = false;
                }
                if (landingFreefall)
                {
                    vsiCmd = vs; // vertical loop is overridden below; free-fall
                    verticalAccelFF = 0.0;
                }
                else
                {
                    double vProfile = Math.Sqrt(vTouch * vTouch +
                        2.0 * aFlare * Math.Max(0.0, agl - aglTouch));
                    vsiCmd = -vProfile;
                    verticalAccelFF = aFlare;
                    // Do not descend below a safe floor while still translating fast horizontally.
                    if (!IsOnGround() && agl < 25.0 && hSpeed > 8.0)
                    {
                        landingHoldActive = true;
                        vsiCmd = ClampD((25.0 - agl) * 0.6, 0.0, 4.0);
                        verticalAccelFF = 0.0;
                    }
                }
            }
            else
            {
                double maxClimb = mode == FlightDirectorMode.Cruise ? 14.0 : 12.0;
                double targetAgl = effAglTarget;
                if (navGuidance && navTargetValid && Vessel != null && Vessel.mainBody != null)
                {
                    double aslNow = Vessel.mainBody.GetAltitude(Vessel.CoMD);
                    double aslTarget = 0.0;
                    if (mode == FlightDirectorMode.Hover && navHoverAsl > 0.1)
                        aslTarget = navHoverAsl;
                    else if (mode == FlightDirectorMode.Cruise && navCruiseAsl > 0.1)
                        aslTarget = navCruiseAsl;
                    if (aslTarget > 0.1)
                    {
                        // Hold the captured ASL altitude during NAV translation/approach
                        // (terrain guard still overrides if clearance ahead requires it),
                        // avoiding vertical pumping over every hill under the craft.
                        double navAglTarget = agl + (aslTarget - aslNow);
                        targetAgl = Math.Max(navAglTarget, terrainGuardAgl);
                    }
                }
                vsiCmd = Mathf.Clamp((float)((targetAgl - agl) * 0.8), -6f, (float)maxClimb);
                effAglTarget = targetAgl;
            }

            if ((mode == FlightDirectorMode.Hover || mode == FlightDirectorMode.Landing) &&
                Math.Abs(manualY) > 0.001f)
            {
                double manualVsi = ClampD(manualY * 4.0, -4.0, 4.0);
                if (mode == FlightDirectorMode.Hover)
                {
                    vsiCmd = manualVsi;
                    aglTarget = Math.Max(1.0, agl);
                    landingHoldActive = false;
                }
                else if (!landingHoldActive || manualVsi > vsiCmd)
                {
                    vsiCmd = manualVsi;
                }
            }

            double err = vsiCmd - vs;
            double aCmd;
            double targetVerticalForce;
            Vector3d targetForce;
            bool landingFreefallNow = mode == FlightDirectorMode.Landing && landingFreefall;
            bool cruiseWingMode = mode == FlightDirectorMode.Cruise;
            if (!cruiseWingMode) hasCruiseLiftFiltered = false;
            if (landingFreefallNow)
            {
                // Free fall: zero vertical support with no drift. With horizontal drift,
                // command thrust along the tilted lift axis so Fh cancels v_H while
                // Fz = Fh/tan(theta) is the unavoidable vertical component.
                Vector3d vHff = srfVel - worldUp * vs;
                double hsFF = vHff.magnitude;
                aCmd = 0.0;
                vsIntegral = 0.0;
                if (hsFF > 0.15)
                {
                    double aCorr = Math.Min(1.5, hsFF * 1.5);
                    double thetaDeg = LandingFreefallTiltDegFor(aCorr);
                    Vector3d dirH = -vHff / hsFF;
                    double tanT = Math.Tan(thetaDeg * Mathf.Deg2Rad);
                    double Fh = Vessel.totalMass * aCorr;
                    double Fz = Fh / tanT;
                    targetVerticalForce = Fz;
                    targetForce = worldUp * Fz + dirH * Fh;
                }
                else
                {
                    targetVerticalForce = 0.0;
                    targetForce = Vector3d.zero;
                }
            }
            else if (cruiseWingMode)
            {
                // Wing-primary cruise: lift engines only supply the residual vertical force.
                // Start from the current actual vertical lift-engine thrust and adjust it by
                // the vertical-speed PD demand. As pitch raises wing lift, the demand falls
                // to zero and lift engines unload; if wings are insufficient, the loop holds
                // the remaining weight with lift engines.
                double liftVertNow = SumVerticalLiftThrust(worldUp);
                double filterAlpha = dt / (0.25 + dt);
                if (!hasCruiseLiftFiltered)
                {
                    cruiseLiftThrustFiltered = liftVertNow;
                    hasCruiseLiftFiltered = true;
                }
                else
                {
                    cruiseLiftThrustFiltered += filterAlpha * (liftVertNow - cruiseLiftThrustFiltered);
                }
                aCmd = ClampD(1.4 * err - 0.5 * vertAccelFiltered, -12.0, 12.0);
                targetVerticalForce = cruiseLiftThrustFiltered + Vessel.totalMass * aCmd;
                if (double.IsNaN(targetVerticalForce) || double.IsInfinity(targetVerticalForce))
                    targetVerticalForce = 0.0;
                if (targetVerticalForce < 0.0) targetVerticalForce = 0.0;
                targetForce = worldUp * targetVerticalForce;
            }
            else
            {
                vsIntegral = ClampD(vsIntegral + err * dt, -8.0, 8.0);
                aCmd = ClampD(verticalAccelFF + 1.4 * err + 0.22 * vsIntegral, -12.0, 12.0);
                double accelDelta = ClampD(vertAccelFiltered - aCmd, -6.0, 6.0);
                targetVerticalForce = Vessel.totalMass * (g + aCmd - 0.5 * accelDelta);
                if (targetVerticalForce < 0.0) targetVerticalForce = 0.0;
                targetForce = worldUp * targetVerticalForce;
            }
            lastVsiCmd = vsiCmd;
            lastACmd = aCmd;
            lastTargetVerticalForce = targetVerticalForce;
            lastTargetForceWorld = targetForce;

            if (mode == FlightDirectorMode.Cruise)
            {
                double weight = Vessel.totalMass * g;
                double assistNeed = targetVerticalForce;
                double restartThreshold = Math.Max(4.0, 0.15 * weight);
                if (liftShutdownForCruise)
                {
                    liftShutdownAge += dt;
                    bool urgent = agl < effAglTarget - 15.0 || vs < -8.0;
                    if (assistNeed > restartThreshold && (liftShutdownAge >= 2.0 || urgent))
                    {
                        liftShutdownForCruise = false;
                        liftOffTimer = 0.0;
                        liftShutdownAge = 0.0;
                    }
                }
                else
                {
                    if (assistNeed > restartThreshold)
                    {
                        liftShutdownForCruise = false;
                        liftOffTimer = 0.0;
                    }
                    else if (assistNeed < Math.Max(1.5, 0.06 * weight) && agl >= effAglTarget - 4.0)
                    {
                        liftOffTimer += dt;
                        if (liftOffTimer > 0.75)
                        {
                            liftShutdownForCruise = true;
                            liftShutdownAge = 0.0;
                        }
                    }
                    else
                    {
                        liftOffTimer = 0.0;
                    }
                }
            }
            else
            {
                liftShutdownForCruise = false;
                liftOffTimer = 0.0;
                liftShutdownAge = 0.0;
            }

            UpdateCruisePitchAssist(vs, vsiCmd, dt);
            if (mode == FlightDirectorMode.Cruise)
                ApplyCruiseDirectAttitude();

            List<FlightDirectorEngine> lift = liftBuffer;
            List<Vector3d> forces = forceBuffer;
            List<Vector3d> torques = torqueBuffer;
            lift.Clear();
            forces.Clear();
            torques.Clear();
            Vector3d com = (Vector3d)Vessel.CoMD;

            float cruiseLimit = 100f;
            if (mode == FlightDirectorMode.Transition)
            {
                cruiseLimit = 100f;
            }
            else if (mode == FlightDirectorMode.Cruise)
            {
                double speed = Vessel.srfSpeed;
                double dtSafe = Math.Max(dt, 0.001);
                double accel = cruiseHasPrevSpeed ? (speed - prevCruiseSpeed) / dtSafe : 0.0;
                prevCruiseSpeed = speed;
                cruiseHasPrevSpeed = true;
                double speedCmd = CruiseSpeed;
                double cmd;
                if (navGuidance && navTargetValid)
                {
                    speedCmd = navApproachSpeedCmd;
                    // Online cda estimator remains only as the seed for aIdle before bins are learned.
                    if (!navActiveBrake && speed > 25.0 && Vessel.dynamicPressurekPa > 0.5)
                    {
                        double massT = Math.Max(0.1, Vessel.totalMass);
                        double thrustAccel = SumFinalThrust(FlightDirectorEngineRole.Cruise) / massT;
                        double aDragObs = thrustAccel - accel;
                        if (thrustAccel > 0.15 && aDragObs > 0.03)
                        {
                            double cdaObs = aDragObs * massT / Vessel.dynamicPressurekPa;
                            if (cdaObs > 0.15 && cdaObs < 8.0)
                            {
                                double alpha = Math.Min(0.5, dtSafe / 1.5);
                                navDragCdA += (ClampD(cdaObs, 0.2, 5.0) - navDragCdA) * alpha;
                            }
                        }
                    }
                    UpdateNavIdleObservation(speed, vs, g, accel, dtSafe);
                    navIdleDebug = NavIdleDecel(Math.Max(speed, 1.0));
                    // MJ2-style feed-forward + speed error tracking:
                    // dV/dt_target = -aBrake(V)*V/v_cmd + (v_cmd - V)/1.5;
                    // thrust = m*(aIdle + dV/dt_target + aRcs_actual) (RCS decel compensated).
                    double aIdleHere = NavIdleDecel(Math.Max(speed, 1.0));
                    double aBrakeHere = NavBrakeCapability(Math.Max(speed, 1.0));
                    // Above the command: track the braking profile (MJ2 FF+P).
                    // Below it: plain accelerate — the profile FF term brakes toward the
                    // plateau curve and would otherwise pin the speed below the command.
                    double aSpeedCmd = speed > speedCmd + 0.5
                        ? ClampD(-aBrakeHere * speed / Math.Max(speedCmd, 1.0)
                                 + (speedCmd - speed) / 1.5, -20.0, 20.0)
                        : ClampD((speedCmd - speed) * 0.6, 0.0, 10.0);
                    double aRcsActual = (navRcsBrakeActive && navRcsAvailNow > 0.05)
                        ? navRcsThrottleCmd * navRcsAvailNow : 0.0;
                    double thrustCmd = Vessel.totalMass * (aIdleHere + aSpeedCmd + aRcsActual);
                    double tmaxCruise = SumEffectiveMaxThrust(FlightDirectorEngineRole.Cruise);
                    cmd = tmaxCruise > 0.1
                        ? ClampD(thrustCmd / tmaxCruise * 100.0, 0.0, 100.0)
                        : 0.0;
                    cruiseIntegral = 0.0;
                }
                else
                {
                    double speedErr = speedCmd - speed;
                    if (speedErr < 0.0 && cruiseIntegral > 0.0)
                        cruiseIntegral = 0.0;
                    double raw = speedErr * 4.0 + cruiseIntegral * 3.0 - accel * 8.0;
                    cmd = ClampD(raw, 0.0, 100.0);
                    bool satHigh = raw >= 100.0 && speedErr > 0.0;
                    bool satLow = raw <= 0.0 && speedErr < 0.0;
                    if (!satHigh && !satLow)
                        cruiseIntegral = ClampD(cruiseIntegral + speedErr * dtSafe, -30.0, 30.0);
                }
                lastCruiseSpeedCmd = speedCmd;
                double maxStep = 220.0 * dtSafe;
                cruiseLimitState = ClampD(cruiseLimitState + ClampD(cmd - cruiseLimitState, -maxStep, maxStep), 0.0, 100.0);
                cruiseLimit = (float)ClampD(cruiseLimitState, 0.0, 100.0);
            }

            for (int i = 0; i < engineList.Count; i++)
            {
                FlightDirectorEngine fe = engineList[i];
                if (fe.engine == null) continue;
                FlightDirectorEngineRole role = EffectiveRole(fe);

                if (role == FlightDirectorEngineRole.Lift)
                {
                    Vector3d f, t;
                    ComputeDefaultEngineVectors(fe, com, out f, out t);
                    if (f.magnitude > 1e-6)
                    {
                        lift.Add(fe);
                        forces.Add(f);
                        torques.Add(t);
                    }
                }
                else if (role == FlightDirectorEngineRole.Cruise)
                {
                    bool cruiseActive = mode == FlightDirectorMode.Transition || mode == FlightDirectorMode.Cruise;
                    fe.engine.thrustPercentage = (cruiseActive && fe.engine.EngineIgnited) ? cruiseLimit : 100f;
                }
                else
                {
                    fe.engine.thrustPercentage = 0f;
                }
            }

            lastCruiseLimit = cruiseLimit;
            lastQpSolved = false;
            lastQpFallback = false;
            lastQpEngines = lift.Count;
            lastQpMin = 0.0;
            lastQpMax = 0.0;
            lastQpMean = 0.0;
            lastModelForceWorld = Vector3d.zero;
            lastModelTorqueWorld = Vector3d.zero;

            if (lift.Count == 0)
            {
                // Planes and rotor craft have no Lift-role ModuleEngines by design; only
                // warn in modes that genuinely need vertical thrust support.
                bool needLiftWarning =
                    (mode == FlightDirectorMode.Hover || mode == FlightDirectorMode.Landing ||
                     (mode == FlightDirectorMode.Takeoff && !runwayTakeoffArmed));
                if (needLiftWarning)
                    statusMessage = "No lift engines — check engine roles";
                lastAgl = agl;
                lastVs = vs;
                lastSpeed = Vessel.srfSpeed;
                return;
            }

            if (fractionBuffer.Length < lift.Count)
                fractionBuffer = new double[lift.Count];
            double[] fractions = fractionBuffer;
            // TCA-style static balancing: forces/torques were built with gimbal-neutral thrust
            // directions, so throttle allocation cancels airframe/geometry imbalance and does not
            // fight SmartASS gimbal deflection (attitude control stays with SmartASS).
            bool solved = LiftAllocator.SolveInto(lift, forces, torques, targetForce, Vector3d.zero,
                fractions, qpWorkspace);
            lastQpSolved = solved;
            lastQpFallback = !solved;
            if (!solved)
            {
                double maxUp = 0.0;
                for (int i = 0; i < forces.Count; i++)
                    maxUp += Math.Max(0.0, Vector3d.Dot(forces[i], worldUp));
                double frac = maxUp > 1e-6 ? targetVerticalForce / maxUp : 0.0;
                LiftAllocator.UniformFallback(lift, frac, fractions);
            }

            Vector3d modelForce = Vector3d.zero;
            Vector3d modelTorque = Vector3d.zero;
            double fmin = double.MaxValue;
            double fmax = double.MinValue;
            double fsum = 0.0;
            for (int i = 0; i < lift.Count; i++)
            {
                double frac = Mathf.Clamp01((float)fractions[i]);
                fractions[i] = frac;
                modelForce += forces[i] * frac;
                modelTorque += torques[i] * frac;
                if (frac < fmin) fmin = frac;
                if (frac > fmax) fmax = frac;
                fsum += frac;
            }
            lastModelForceWorld = modelForce;
            lastModelTorqueWorld = modelTorque;
            if (lift.Count > 0)
            {
                lastQpMin = fmin;
                lastQpMax = fmax;
                lastQpMean = fsum / lift.Count;
            }

            bool liftPoweredOff = mode == FlightDirectorMode.Cruise && liftShutdownForCruise;
            for (int i = 0; i < lift.Count; i++)
            {
                float pct = Mathf.Clamp01((float)fractions[i]) * 100f;
                lift[i].engine.thrustPercentage = liftPoweredOff ? 0f : pct;
            }

            lastAgl = agl;
            lastVs = vs;
            lastSpeed = Vessel.srfSpeed;
            lastTwr = ComputeVerticalTWR();
            lastOpTwr = ComputeOperationalVerticalTWR();

            double liftThrust = SumFinalThrust(FlightDirectorEngineRole.Lift);
            if (targetVerticalForce > 1.0 && liftThrust < 0.01 && mode != FlightDirectorMode.Landing
                && !(mode == FlightDirectorMode.Cruise && liftShutdownForCruise))
            {
                if (noThrustStart < 0f) noThrustStart = Time.time;
                if (!warnedNoThrust && Time.time - noThrustStart > 1.0f)
                {
                    warnedNoThrust = true;
                    statusMessage = "No lift thrust — check ignition (Space), fuel and oxidizer";
                    Debug.LogWarning("[FlightDirector] lift engines produce no thrust: targetForce=" +
                                     targetVerticalForce.ToString("F2", CultureInfo.InvariantCulture) +
                                     " return=" + Fraction01(targetVerticalForce).ToString("F2", CultureInfo.InvariantCulture));
                }
                if (warnedNoThrust && mode == FlightDirectorMode.Takeoff && IsOnGround()
                    && Time.time - noThrustStart > 1.5f)
                {
                    StopAll("No lift thrust — fuel/oxidizer?");
                    return;
                }
            }
            else
            {
                noThrustStart = -1f;
                if (warnedNoThrust && liftThrust > 0.01)
                {
                    warnedNoThrust = false;
                    statusMessage = "Thrust restored";
                }
            }

            if (mode == FlightDirectorMode.Landing &&
                (HasGroundContactWithin(4.0) || agl < 0.25) && vs < 5.0)
            {
                if (Vessel.ActionGroups != null)
                {
                    try { Vessel.ActionGroups.SetGroup(KSPActionGroup.Brakes, true); }
                    catch (Exception) { }
                }
                StopAll("Landed");
            }
        }

        

    }
}
