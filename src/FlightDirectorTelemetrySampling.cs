using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using UnityEngine;
using Expansions.Serenity;

namespace MuMech
{
    public partial class MechJebModuleFlightDirector : DisplayModule
    {
private void UpdateTelemetry()
        {
            if (Vessel == null) return;
            lastAgl = GetAGL();
            Vector3d worldUp = GetWorldUp();
            lastVs = Vector3d.Dot(Vessel.srf_velocity, worldUp);
            lastSpeed = Vessel.srfSpeed;
            lastTwr = ComputeVerticalTWR();
            lastOpTwr = ComputeOperationalVerticalTWR();
            RefreshNavTargetInfo(worldUp);
        }

        
        private void LogEvent(string evt, string message)
        {
            if (!RecordTelemetry) return;
            if (Vessel != null) telemetry.EnsureStarted(Vessel);
            telemetry.WriteEvent(mode.ToString(), evt, message);
        }

        
        private void TelemetryTick()
        {
            if (!RecordTelemetry) return;
            telemetryTick++;
            if (mode == FlightDirectorMode.Idle)
            {
                if ((telemetryTick % 25) != 0) return; // ~2 Hz while idle
            }
            else
            {
                if ((telemetryTick & 1) != 0) return; // ~25 Hz while active
            }
            WriteTelemetrySample();
        }

        
        private void WriteTelemetrySample()
        {
            if (!RecordTelemetry || !telemetry.IsOpen || Vessel == null) return;
            try
            {
                List<KeyValuePair<string, string>> row = telemetryRowBuffer;
                row.Clear();
                Vector3d com = (Vector3d)Vessel.CoMD;
                Vector3d worldUp = GetWorldUp();
                Vector3d srfVel = Vessel.srf_velocity;
                double vs = Vector3d.Dot(srfVel, worldUp);
                double agl = GetAGL();
                double asl = Vessel.mainBody.GetAltitude(Vessel.CoMD);
                double terrain = Vessel.terrainAltitude;
                double srfSpeed = Vessel.srfSpeed;
                Vector3d horizVel = srfVel - worldUp * vs;
                Transform vt = Vessel.GetTransform();
                Vector3 nose = vt != null ? vt.up : Vector3.up;
                Vector3 dorsal = vt != null ? -vt.forward : Vector3.forward;
                Vector3 right = vt != null ? vt.right : Vector3.right;
                Quaternion rot = vt != null ? vt.rotation : Quaternion.identity;
                Vector3 angVel = Vessel.angularVelocity;
                Vector3 localAngVel = Vessel.ReferenceTransform != null
                    ? Quaternion.Inverse(Vessel.ReferenceTransform.rotation) * angVel
                    : angVel;
                Vector3d accel = Vessel.acceleration;
                Vector3d gravity = FlightGlobals.getGeeForceAtPosition(Vessel.CoMD);
                MechJebModuleSmartASS smart = Core != null ? Core.GetComputerModule<MechJebModuleSmartASS>() : null;
                double attitudeError = Core != null && Core.Attitude != null ? Core.Attitude.attitudeError : 0.0;
                VesselState vsn = Core != null ? Core.VesselState : null;

                Add(row, "t_s", F(Time.time, "F4"));
                Add(row, "ut_s", F(Planetarium.GetUniversalTime(), "F4"));
                Add(row, "fixed_t_s", F(Time.fixedTime, "F4"));
                Add(row, "frame", I(Time.frameCount));
                Add(row, "vessel", Vessel.vesselName);
                Add(row, "mode", mode.ToString());
                Add(row, "class_eff", GetEffectiveClass().ToString());
                Add(row, "class_override", ClassOverride.ToString());

                Add(row, "agl_m", F(agl, "F3"));
                Add(row, "agl_target_m", F(aglTarget, "F3"));
                Add(row, "hover_agl_setting_m", F(HoverAGL, "F3"));
                Add(row, "transition_speed_setting_ms", F(TransitionSpeed, "F3"));
                Add(row, "cruise_speed_setting_ms", F(CruiseSpeed, "F3"));
                Add(row, "nav_speed_setting_ms", F(NavSpeed, "F3"));
                Add(row, "nav_brake_decel_setting_ms2", F(NavBrakeDecel, "F3"));
                Add(row, "vessel_landed", B(Vessel.Landed));
                Add(row, "vessel_splashed", B(Vessel.Splashed));
                Add(row, "ground_contacts", I(Vessel.GroundContacts != null ? Vessel.GroundContacts.Count : 0));
                Add(row, "is_on_ground", B(IsOnGround()));
                Add(row, "nav_hover_dist_setting_m", F(NavHoverDist, "F3"));
                Add(row, "terrain_clearance_setting_m", F(TerrainClearance, "F3"));
                Add(row, "cruise_alt_hold", B(CruiseAltHold));
                Add(row, "nav_brake_cap_ms2", F(navBrakeCapNow, "F3"));
                Add(row, "nav_drag_cda_m2", F(navDragCdA, "F3"));
                Add(row, "nav_active_brake", B(navActiveBrake));
                Add(row, "nav_brake_trim_ms2", F(navLastBrakeTrim, "F3"));
                Add(row, "nav_brake_latch", B(navBrakeLatch));
                Add(row, "nav_a_idle_ms2", F(navIdleDebug, "F3"));
                Add(row, "nav_a_brake_ms2", F(NavBrakeCapability(Math.Max(1.0, Vessel != null ? Vessel.srfSpeed : 1.0)), "F3"));
                Add(row, "nav_rcs_avail_ms2", F(navRcsAvailNow, "F3"));
                Add(row, "nav_rcs_brake_active", B(navRcsBrakeActive));
                Add(row, "nav_rcs_throttle", F(navRcsThrottleCmd, "F3"));
                Add(row, "cruise_brake_pitch_deg", F(cruiseBrakePitchDeg, "F3"));
                Add(row, "airbrakes_deployed", B(navAirbrakesDeployed));
                Add(row, "rotor_craft", B(rotorCraftMode));
                Add(row, "runway_phase", I(runwayPhase));
                Add(row, "scheme", scheme.ToString());
                Add(row, "wing_phase", wing.Phase.ToString());
                Add(row, "wing_gamma_des_deg", F(wing.GammaDesiredDeg, "F3"));
                Add(row, "wing_gamma_deg", F(wing.GammaDeg, "F3"));
                Add(row, "wing_aoa_cmd_deg", F(wing.AoaIntegralDeg, "F3"));
                Add(row, "wing_speed_accel_cmd_ms2", F(wing.SpeedAccelCmd, "F3"));
                Add(row, "rotor_phase", rotorVert.Phase.ToString());
                Add(row, "rotor_collective", F(CollectiveNow(), "F4"));
                Add(row, "rotor_rpm_ratio", F(MeanRotorRpmRatio(true), "F4"));
                Add(row, "rotor_blade_mode", B(rotorBladeMode));
                Add(row, "blade_diff_deg", F(bladeDiffDeg, "F3"));
                Add(row, "mixer_pitch_moment", F(mixerPitchMoment, "F3"));
                Add(row, "rotor_kt_hat_ms2", F(rotorKtHat, "F3"));
                Add(row, "axial_accel_ms2", F(axialAccelF, "F3"));
                Add(row, "wing_pitch_cmd_deg", F(wing.PitchCmdDeg, "F3"));
                Add(row, "wing_bank_cmd_deg", F(wing.BankCmdDeg, "F3"));
                Add(row, "wing_vsi_desired_ms", F(wing.VsiDesiredMS, "F3"));
                Add(row, "wing_rotate_pitch_deg", F(wing.RotatePitchDeg, "F3"));
                Add(row, "wing_rotate_bleeds", I(wing.RotateBleeds));
                Add(row, "wing_liftoff_speed_ms", F(wing.LiftoffSpeedMS, "F3"));
                Add(row, "wing_speed_floor_ms", F(wing.SpeedFloorMS, "F3"));
                Add(row, "climb_rate_limit_ms", F(lastClimbRateLimit, "F3"));
                Add(row, "rotor_collective_actuator", rotorCollective.ToString());
                Add(row, "rotor_lag_s", F(rotorVert.ActuatorLagS, "F3"));
                Add(row, "rotor_collective_law", F(lastRotorCollectiveLaw, "F4"));
                Add(row, "nav_idle_valid_bins", I(v2NavIdle != null ? v2NavIdle.ValidCount : 0));
                Add(row, "terrain_ahead_max_asl_m", F(terrainAheadMaxAsl, "F3"));
                Add(row, "terrain_guard_agl_m", F(terrainGuardAgl, "F3"));
                Add(row, "terrain_lookahead_m", F(terrainLookahead, "F3"));
                Add(row, "cruise_pitch_assist_deg", F(cruisePitchAssist, "F3"));
                Add(row, "cruise_effective_pitch_deg", F(lastEffectiveCruisePitch, "F3"));
                Add(row, "cruise_speed_cmd_ms", F(lastCruiseSpeedCmd, "F3"));
                Add(row, "asl_m", F(asl, "F3"));
                Add(row, "terrain_asl_m", F(terrain, "F3"));
                if (vsn != null) Add(row, "altitude_true_avg_m", F(vsn.altitudeTrue.Value, "F3"));
                Add(row, "vsi_ms", F(vs, "F4"));
                Add(row, "vs_prop_ms", F(Vessel.verticalSpeed, "F4"));
                Add(row, "srf_speed_ms", F(srfSpeed, "F4"));
                Add(row, "horizontal_speed_ms", F(horizVel.magnitude, "F4"));
                if (vsn != null)
                {
                    Add(row, "speedSurface_avg_ms", F(vsn.speedSurface.Value, "F4"));
                    Add(row, "speedVertical_avg_ms", F(vsn.speedVertical.Value, "F4"));
                    Add(row, "speedSurfaceHorizontal_avg_ms", F(vsn.speedSurfaceHorizontal.Value, "F4"));
                }
                Add(row, "mach", F(Vessel.mach, "F4"));
                Add(row, "dynamic_pressure_kPa", F(Vessel.dynamicPressurekPa, "F4"));
                Add(row, "static_pressure_kPa", F(Vessel.staticPressurekPa, "F4"));
                Add(row, "atm_density", F(Vessel.atmDensity, "F6"));
                Add(row, "mass_t", F(Vessel.totalMass, "F4"));
                Add(row, "gravity_ms2", F(gravity.magnitude, "F4"));
                Add(row, "attitude_auth_valid", B(attitudeAuthority.Valid));
                Add(row, "attitude_inertia_pitch_tm2", F(attitudeAuthority.InertiaPitch, "F4"));
                Add(row, "attitude_inertia_roll_tm2", F(attitudeAuthority.InertiaRoll, "F4"));
                Add(row, "attitude_inertia_yaw_tm2", F(attitudeAuthority.InertiaYaw, "F4"));
                Add(row, "attitude_torque_pitch_kNm", F(attitudeAuthority.TorquePitch, "F4"));
                Add(row, "attitude_torque_roll_kNm", F(attitudeAuthority.TorqueRoll, "F4"));
                Add(row, "attitude_torque_yaw_kNm", F(attitudeAuthority.TorqueYaw, "F4"));
                Add(row, "attitude_alpha_pitch_rads2", F(attitudeAuthority.AlphaPitch, "F4"));
                Add(row, "attitude_alpha_roll_rads2", F(attitudeAuthority.AlphaRoll, "F4"));
                Add(row, "attitude_alpha_yaw_rads2", F(attitudeAuthority.AlphaYaw, "F4"));
                Add(row, "attitude_tilt_pitch_cap_deg", F(attitudeAuthority.TiltPitchCapDeg, "F3"));
                Add(row, "attitude_tilt_roll_cap_deg", F(attitudeAuthority.TiltRollCapDeg, "F3"));
                Add(row, "attitude_bank_cap_deg", F(attitudeAuthority.BankCapDeg, "F3"));
                Add(row, "attitude_rate_pitch_cap_degs", F(attitudeAuthority.RatePitchCapDeg, "F3"));
                Add(row, "attitude_rate_roll_cap_degs", F(attitudeAuthority.RateRollCapDeg, "F3"));
                Add(row, "attitude_rate_yaw_cap_degs", F(attitudeAuthority.RateYawCapDeg, "F3"));

                if (vsn != null)
                {
                    Add(row, "heading_deg", F(vsn.currentHeading, "F3"));
                    Add(row, "pitch_deg", F(vsn.currentPitch, "F3"));
                    Add(row, "roll_deg", F(vsn.currentRoll, "F3"));
                    Add(row, "heading_avg_deg", F(vsn.vesselHeading.Value, "F3"));
                    Add(row, "pitch_avg_deg", F(vsn.vesselPitch.Value, "F3"));
                    Add(row, "roll_avg_deg", F(vsn.vesselRoll.Value, "F3"));
                    Add(row, "AoA_deg", F(vsn.AoA.Value, "F3"));
                    Add(row, "AoS_deg", F(vsn.AoS.Value, "F3"));
                    Add(row, "displacement_angle_deg", F(vsn.displacementAngle.Value, "F3"));
                }
                Add(row, "heading_target_deg", F(headingTarget, "F2"));
                Add(row, "pitch_target_deg", F(pitchTarget, "F2"));
                Add(row, "applied_pitch_target_deg", F(ClampD(pitchTarget + hoverBrakePitch, -90.0, 90.0), "F2"));
                Add(row, "hover_brake_pitch_deg", F(hoverBrakePitch, "F2"));
                Add(row, "hover_brake_accel_ms2", F(hoverBrakeAccel, "F3"));
                Add(row, "brake_yaw_active", B(brakeYawActive));
                Add(row, "brake_axis_roll", B(brakeAxisRoll));
                Add(row, "brake_yaw_target_deg", F(brakeYawTargetDeg, "F2"));
                Add(row, "hover_direct_attitude", B(hoverDirectAttitude));
                Add(row, "landing_hold", B(landingHoldActive));
                Add(row, "nav_guidance", B(navGuidance));
                Add(row, "nav_target_valid", B(navTargetValid));
                Add(row, "nav_distance_m", F(navDistance, "F2"));
                Add(row, "nav_bearing_deg", F(navBearing, "F2"));
                Add(row, "nav_target", navTargetName ?? "");
                Add(row, "manual_x", F(manualX, "F3"));
                Add(row, "manual_y", F(manualY, "F3"));
                Add(row, "manual_z", F(manualZ, "F3"));
                Add(row, "manual_tilt_active", B(manualTiltActive));
                Add(row, "smartass_target", smart != null ? smart.target.ToString() : "");
                Add(row, "smartass_mode", smart != null ? smart.mode.ToString() : "");
                Add(row, "smartass_force_rol", B(smart != null && smart.forceRol));
                if (Core != null && Core.Attitude != null)
                    Add(row, "attitude_axis_roll", F(Core.Attitude.AxisControl.y, "F2"));
                Add(row, "attitude_error_deg", F(attitudeError, "F3"));
                if (Core != null && Core.Attitude != null)
                    Add(row, "attitude_killrot", B(Core.Attitude.attitudeKILLROT));

                Add(row, "rot_x", F(rot.x, "F6")); Add(row, "rot_y", F(rot.y, "F6"));
                Add(row, "rot_z", F(rot.z, "F6")); Add(row, "rot_w", F(rot.w, "F6"));
                AddVec(row, "nose_world", (Vector3d)nose);
                AddVec(row, "dorsal_world", (Vector3d)dorsal);
                AddVec(row, "right_world", (Vector3d)right);
                Add(row, "nose_vs_up_deg", F(Vector3d.Angle((Vector3d)nose, worldUp), "F3"));
                Add(row, "dorsal_vs_worldup_deg", F(Vector3d.Angle((Vector3d)dorsal, worldUp), "F3"));

                AddVec(row, "angvel_world_rads", (Vector3d)angVel);
                Add(row, "angvel_mag_rads", F(angVel.magnitude, "F5"));
                AddVec(row, "angvel_local_rads", (Vector3d)localAngVel);
                AddVec(row, "angvel_local_degs", (Vector3d)localAngVel * Mathf.Rad2Deg);
                AddVec(row, "accel_world_ms2", accel);
                Add(row, "accel_up_ms2", F(Vector3d.Dot(accel, worldUp), "F4"));
                Add(row, "accel_mag_ms2", F(accel.magnitude, "F4"));

                Add(row, "ctrl_pitch", F(lastCtrlPitch, "F4"));
                Add(row, "ctrl_roll", F(lastCtrlRoll, "F4"));
                Add(row, "ctrl_yaw", F(lastCtrlYaw, "F4"));
                Add(row, "main_throttle_cmd", F(lastMainThrottle, "F4"));
                if (Core != null && Core.Thrust != null)
                {
                    Add(row, "thrust_target_throttle", F(Core.Thrust.TargetThrottle, "F4"));
                    Add(row, "thrust_tmode", Core.Thrust.Tmode.ToString());
                    Add(row, "diff_throttle_flag", B(Core.Thrust.DifferentialThrottle));
                }

                Add(row, "engine_count", I(engineList.Count));
                Add(row, "lift_count", I(CountRole(FlightDirectorEngineRole.Lift)));
                Add(row, "cruise_count", I(CountRole(FlightDirectorEngineRole.Cruise)));
                Add(row, "manual_count", I(CountRole(FlightDirectorEngineRole.Manual)));
                Add(row, "vertical_twr", F(ComputeVerticalTWR(), "F4"));
                Add(row, "vertical_twr_operational", F(lastOpTwr, "F4"));
                Add(row, "lift_ignited_count", I(CountOperational(FlightDirectorEngineRole.Lift, true, false)));
                Add(row, "lift_operational_count", I(CountOperational(FlightDirectorEngineRole.Lift, false, true)));
                Add(row, "lift_final_thrust_kN", F(SumFinalThrust(FlightDirectorEngineRole.Lift), "F4"));
                Add(row, "cruise_final_thrust_kN", F(SumFinalThrust(FlightDirectorEngineRole.Cruise), "F4"));
                Add(row, "vessel_ctrl_main_throttle", F(Vessel.ctrlState != null ? Vessel.ctrlState.mainThrottle : 0.0, "F4"));

                Add(row, "vs_integral", F(vsIntegral, "F5"));
                Add(row, "vert_accel_filtered_ms2", F(vertAccelFiltered, "F4"));
                Add(row, "vsi_cmd_ms", F(lastVsiCmd, "F4"));
                Add(row, "a_cmd_ms2", F(lastACmd, "F4"));
                Add(row, "target_vert_force_kN", F(lastTargetVerticalForce, "F4"));
                AddVec(row, "target_force_world_kN", lastTargetForceWorld);
                Add(row, "cruise_limit_pct", F(lastCruiseLimit, "F3"));
                Add(row, "cruise_limit_state_pct", F(cruiseLimitState, "F3"));
                Add(row, "cruise_integral", F(cruiseIntegral, "F5"));
                Add(row, "lift_shutdown_for_cruise", B(liftShutdownForCruise));
                Add(row, "cruise_ignited_count", I(CountEnginesIgnited(FlightDirectorEngineRole.Cruise)));
                Add(row, "cruise_operational_count", I(CountOperational(FlightDirectorEngineRole.Cruise, false, true)));
                Add(row, "qp_engines", I(lastQpEngines));
                Add(row, "qp_solved", B(lastQpSolved));
                Add(row, "qp_fallback", B(lastQpFallback));
                Add(row, "qp_min", F(lastQpMin, "F5"));
                Add(row, "qp_max", F(lastQpMax, "F5"));
                Add(row, "qp_mean", F(lastQpMean, "F5"));
                AddVec(row, "model_force_kN", lastModelForceWorld);
                AddVec(row, "model_torque_kNm", lastModelTorqueWorld);
                Add(row, "model_vertical_force_kN", F(Vector3d.Dot(lastModelForceWorld, worldUp), "F4"));
                Add(row, "force_residual_kN", F((lastModelForceWorld - lastTargetForceWorld).magnitude, "F4"));
                Add(row, "torque_residual_kNm", F(lastModelTorqueWorld.magnitude, "F4"));

                List<List<KeyValuePair<string, string>>> engineRows = telemetryEngineRowsBuffer;
                int erIndex = 0;
                for (int i = 0; i < engineList.Count; i++)
                {
                    FlightDirectorEngine fe = engineList[i];
                    if (fe == null || fe.engine == null || fe.part == null) continue;
                    ModuleEngines me = fe.engine;
                    List<KeyValuePair<string, string>> er;
                    if (erIndex < engineRows.Count)
                    {
                        er = engineRows[erIndex];
                        er.Clear();
                    }
                    else
                    {
                        er = new List<KeyValuePair<string, string>>();
                        engineRows.Add(er);
                    }
                    erIndex++;
                    Add(er, "t_s", F(Time.time, "F4"));
                    Add(er, "ut_s", F(Planetarium.GetUniversalTime(), "F4"));
                    Add(er, "frame", I(Time.frameCount));
                    Add(er, "mode", mode.ToString());
                    Add(er, "index", I(i));
                    Add(er, "part_pid", fe.part.persistentId.ToString(CultureInfo.InvariantCulture));
                    Add(er, "part_name", fe.part.name);
                    Add(er, "part_title", fe.title ?? "");
                    Add(er, "module_index", I(fe.moduleIndex));
                    Add(er, "role_override", GetRoleOverride(fe.part.persistentId).ToString());
                    Add(er, "role_suggested", fe.suggestedRole.ToString());
                    Add(er, "role_effective", EffectiveRole(fe).ToString());
                    Add(er, "thrust_pct", F(me.thrustPercentage, "F3"));
                    Add(er, "final_thrust_kN", F(me.finalThrust, "F5"));
                    Add(er, "max_thrust_kN", F(me.maxThrust, "F5"));
                    double norm = me.maxThrust > 1e-9 ? me.finalThrust / me.maxThrust : 0.0;
                    Add(er, "thrust_norm", F(norm, "F5"));
                    Add(er, "operational", B(me.isOperational));
                    Add(er, "ignited", B(me.EngineIgnited));
                    Add(er, "throttle_locked", B(me.throttleLocked));

                    Vector3d dirSum = Vector3d.zero;
                    Vector3d posSum = Vector3d.zero;
                    double posWeight = 0.0;
                    int trCount = 0;
                    if (me.thrustTransforms != null)
                    {
                        List<Transform> trs = me.thrustTransforms;
                        List<float> mults = me.thrustTransformMultipliers;
                        for (int j = 0; j < trs.Count; j++)
                        {
                            Transform tr = trs[j];
                            if (tr == null) continue;
                            double mult = (mults != null && j < mults.Count) ? mults[j] : 1.0;
                            dirSum += (-(Vector3d)tr.forward) * mult;
                            posSum += (Vector3d)tr.position * mult;
                            posWeight += mult;
                            trCount++;
                        }
                    }
                    Vector3d dirWorld = dirSum.sqrMagnitude > 1e-12 ? dirSum.normalized : Vector3d.zero;
                    Vector3d pos = posWeight > 1e-9 ? posSum / posWeight : (Vector3d)fe.part.transform.position;
                    Vector3d rel = pos - com;
                    Vector3d modelForce = dirWorld * (me.maxThrust * me.thrustPercentage / 100.0);
                    Vector3d modelTorque = Vector3d.Cross(rel, modelForce);
                    Vector3 localDir = Vessel.ReferenceTransform != null
                        ? Vessel.ReferenceTransform.InverseTransformDirection((Vector3)dirWorld)
                        : Vector3.zero;
                    Add(er, "thrust_transform_count", I(trCount));
                    AddVec(er, "thrust_dir_world", dirWorld);
                    AddVec(er, "thrust_dir_local", (Vector3d)localDir);
                    Add(er, "thrust_dir_vs_up_deg", F(Vector3d.Angle(dirWorld, worldUp), "F3"));
                    AddVec(er, "pos_rel_com", rel);
                    Add(er, "dist_from_com_m", F(rel.magnitude, "F4"));
                    AddVec(er, "model_force_kN", modelForce);
                    AddVec(er, "model_torque_kNm", modelTorque);
                    Add(er, "model_vertical_force_kN", F(Vector3d.Dot(modelForce, worldUp), "F4"));

                    ModuleGimbal gimbal = fe.gimbal;
                    if (gimbal != null && gimbal.gimbalTransforms != null && gimbal.gimbalTransforms.Count > 0)
                    {
                        Transform gt = gimbal.gimbalTransforms[0];
                        if (gt != null)
                        {
                            Quaternion lr = gt.localRotation;
                            Quaternion init = (gimbal.initRots != null && gimbal.initRots.Count > 0) ? gimbal.initRots[0] : Quaternion.identity;
                            Vector3 eu = lr.eulerAngles;
                            Add(er, "gimbal_angle_deg", F(Quaternion.Angle(init, lr), "F3"));
                            Add(er, "gimbal_euler_x", F(eu.x, "F3"));
                            Add(er, "gimbal_euler_y", F(eu.y, "F3"));
                            Add(er, "gimbal_euler_z", F(eu.z, "F3"));
                            Add(er, "gimbal_lock", B(gimbal.gimbalLock));
                        }
                    }
                    else
                    {
                        Add(er, "gimbal_angle_deg", "");
                        Add(er, "gimbal_euler_x", "");
                        Add(er, "gimbal_euler_y", "");
                        Add(er, "gimbal_euler_z", "");
                        Add(er, "gimbal_lock", "");
                    }
                }
                while (engineRows.Count > erIndex)
                    engineRows.RemoveAt(engineRows.Count - 1);

                // Rotors and blades (Breaking Ground): the actuator state every rotor loop needs.
                SampleRotorRpm();
                List<List<KeyValuePair<string, string>>> rotorRows = telemetryRotorRowsBuffer;
                int rrIndex = 0;
                for (int i = 0; i < rotorUnits.Count; i++)
                {
                    RotorUnit u = rotorUnits[i];
                    ModuleRoboticServoRotor r = u.rotor;
                    if (u.part == null || r == null) continue;
                    List<KeyValuePair<string, string>> rr;
                    if (rrIndex < rotorRows.Count) { rr = rotorRows[rrIndex]; rr.Clear(); }
                    else { rr = new List<KeyValuePair<string, string>>(); rotorRows.Add(rr); }
                    rrIndex++;
                    Add(rr, "t_s", F(Time.time, "F4"));
                    Add(rr, "ut_s", F(Planetarium.GetUniversalTime(), "F4"));
                    Add(rr, "frame", I(Time.frameCount));
                    Add(rr, "mode", mode.ToString());
                    Add(rr, "index", I(i));
                    Add(rr, "part_name", u.part.name);
                    Add(rr, "role", u.lift ? "Lift" : "Cruise");
                    Add(rr, "rpm", F(r.currentRPM, "F2"));
                    Add(rr, "rpm_meas", F(u.Rpm, "F2"));
                    Add(rr, "rpm_measured", B(u.RpmMeasured));
                    Add(rr, "rpm_limit", F(r.rpmLimit, "F1"));
                    Add(rr, "motor_limit", F(r.servoMotorLimit, "F2"));
                    Add(rr, "motor_size", F(r.servoMotorSize, "F2"));
                    Add(rr, "engaged", B(r.servoMotorIsEngaged));
                    Add(rr, "motorized", B(r.servoIsMotorized));
                    Add(rr, "locked", B(r.servoIsLocked));
                    Add(rr, "has_resources", B(r.HasEnoughResources));
                    Add(rr, "vel_limit", F(r.CurrentVelocityLimit, "F2"));
                    Add(rr, "arm_forward", F(u.armForward, "F3"));
                    Add(rr, "arm_right", F(u.armRight, "F3"));
                    Add(rr, "blade_count", I(u.blades.Count));
                    Add(rr, "blade_input_driven", I(u.inputDrivenBlades));
                    Add(rr, "blade_responds_pitch", B(u.respondsPitch));
                    Add(rr, "blade_responds_roll", B(u.respondsRoll));
                    double aoaSum = 0.0, fwdSum = 0.0, vertSum = 0.0, airSum = 0.0, depSum = 0.0, curSum = 0.0, authSum = 0.0;
                    int bn = 0;
                    for (int k = 0; k < u.blades.Count; k++)
                    {
                        ModuleControlSurface cs = u.blades[k];
                        if (cs == null) continue;
                        aoaSum += cs.angleOfAttack; fwdSum += cs.forwardLift; vertSum += cs.verticalLift;
                        airSum += cs.airSpeed; depSum += cs.deployAngle; curSum += cs.currentDeployAngle;
                        authSum += cs.authorityLimiter; bn++;
                    }
                    double bd = bn > 0 ? bn : 1;
                    Add(rr, "blade_aoa_mean", F(aoaSum / bd, "F4"));
                    Add(rr, "blade_lift_fwd_sum", F(fwdSum, "F3"));
                    Add(rr, "blade_lift_vert_sum", F(vertSum, "F3"));
                    Add(rr, "blade_air_speed_mean", F(airSum / bd, "F2"));
                    Add(rr, "blade_deploy_mean", F(depSum / bd, "F3"));
                    Add(rr, "blade_current_deploy_mean", F(curSum / bd, "F3"));
                    Add(rr, "blade_authority_mean", F(authSum / bd, "F3"));
                }
                while (rotorRows.Count > rrIndex)
                    rotorRows.RemoveAt(rotorRows.Count - 1);

                telemetry.WriteSample(row, engineRows, rotorRows);
            }
            catch (Exception e)
            {
                Debug.LogError("[FlightDirector] telemetry sample build failed: " + e);
            }
        }

        
private FlightDirectorEngineRole GetRoleOverride(uint pid)
        {
            FlightDirectorEngineRole r;
            return roleOverrides.TryGetValue(pid, out r) ? r : FlightDirectorEngineRole.Auto;
        }

        
private static void Add(List<KeyValuePair<string, string>> row, string key, string value)
        {
            row.Add(new KeyValuePair<string, string>(key, value));
        }

        
private static readonly Dictionary<string, string[]> vectorKeyCache = new Dictionary<string, string[]>();

private static void AddVec(List<KeyValuePair<string, string>> row, string prefix, Vector3d v)
        {
            string[] keys;
            if (!vectorKeyCache.TryGetValue(prefix, out keys))
            {
                keys = new[] { prefix + "_x", prefix + "_y", prefix + "_z" };
                vectorKeyCache[prefix] = keys;
            }
            Add(row, keys[0], F(v.x));
            Add(row, keys[1], F(v.y));
            Add(row, keys[2], F(v.z));
        }

        
private static string F(double value, string format = "F4")
        {
            if (double.IsNaN(value) || double.IsInfinity(value)) return "";
            return value.ToString(format, CultureInfo.InvariantCulture);
        }

        
private static string I(int value) => value.ToString(CultureInfo.InvariantCulture);
private static string B(bool value) => value ? "1" : "0";

    }
}
