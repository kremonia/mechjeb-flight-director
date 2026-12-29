using System;
using System.Collections.Generic;
using UnityEngine;

namespace MuMech
{
    /// <summary>
    /// Dynamic attitude authority per craft axis. Sums stock module potential torques
    /// (reaction wheels, gimbals, RCS, control surfaces) and computes the point-mass
    /// inertia around the KSP reference axes: X = right/pitch, Y = nose/roll, Z = yaw.
    /// The resulting angular acceleration limits scale outer-loop tilt and bank caps
    /// instead of using fixed constants for every craft.
    /// </summary>
    public sealed class FlightDirectorAttitudeAuthority
    {
        public const double FallbackTiltDeg = 15.0;
        public const double FallbackBankDeg = 20.0;
        public const double FallbackRateDeg = 15.0;

        private const double TiltSettleTime = 0.5;
        private const double BankSettleTime = 0.7;
        private const float ScanInterval = 0.5f;

        public bool Valid { get; private set; }
        public double InertiaPitch { get; private set; }
        public double InertiaRoll { get; private set; }
        public double InertiaYaw { get; private set; }
        public double TorquePitch { get; private set; }
        public double TorqueRoll { get; private set; }
        public double TorqueYaw { get; private set; }
        public double AlphaPitch { get; private set; }
        public double AlphaRoll { get; private set; }
        public double AlphaYaw { get; private set; }
        public double TiltPitchCapDeg { get; private set; }
        public double TiltRollCapDeg { get; private set; }
        public double BankCapDeg { get; private set; }
        public double RatePitchCapDeg { get; private set; }
        public double RateRollCapDeg { get; private set; }
        public double RateYawCapDeg { get; private set; }

        private Vessel vessel;
        private float lastScanTime = -100f;
        private float firstSeenTime = -1f;
        private int lastStage = -1;
        private int lastPartCount = -1;
        private bool hasSample;

        public FlightDirectorAttitudeAuthority()
        {
            ResetFallbacks();
        }

        private void ResetFallbacks()
        {
            Valid = false;
            TiltPitchCapDeg = FallbackTiltDeg;
            TiltRollCapDeg = FallbackTiltDeg;
            BankCapDeg = FallbackBankDeg;
            RatePitchCapDeg = FallbackRateDeg;
            RateRollCapDeg = FallbackRateDeg;
            RateYawCapDeg = FallbackRateDeg;
        }

        public void Update(Vessel v)
        {
            if (v == null)
            {
                vessel = null;
                hasSample = false;
                ResetFallbacks();
                return;
            }

            bool newCraft = !ReferenceEquals(v, vessel);
            if (newCraft)
            {
                vessel = v;
                firstSeenTime = Time.time;
                hasSample = false;
            }
            if (firstSeenTime < 0f) firstSeenTime = Time.time;
            // Let KSP finish PartModule.OnStart / engine transform initialization before
            // calling stock GetPotentialTorque: calling ModuleGimbal too early can throw
            // inside CreateEngineList and leave engineMultsList partially built.
            if (Time.time - firstSeenTime < 1.0f)
            {
                ResetFallbacks();
                return;
            }
            bool stageChanged = v.currentStage != lastStage;
            List<Part> parts = v.parts;
            int partCount = parts != null ? parts.Count : 0;
            bool due = newCraft || stageChanged || !hasSample ||
                       Time.time - lastScanTime >= ScanInterval ||
                       partCount != lastPartCount;
            if (!due) return;

            vessel = v;
            lastScanTime = Time.time;
            lastStage = v.currentStage;
            lastPartCount = partCount;

            double ip, ir, iy;
            double tpPos, tpNeg, trPos, trNeg, tyPos, tyNeg;
            Scan(v, out ip, out ir, out iy, out tpPos, out tpNeg, out trPos, out trNeg, out tyPos, out tyNeg);

            InertiaPitch = ip;
            InertiaRoll = ir;
            InertiaYaw = iy;
            TorquePitch = Math.Max(tpPos, tpNeg);
            TorqueRoll = Math.Max(trPos, trNeg);
            TorqueYaw = Math.Max(tyPos, tyNeg);

            double rawPitch = TorquePitch / Math.Max(ip, 0.01);
            double rawRoll = TorqueRoll / Math.Max(ir, 0.01);
            double rawYaw = TorqueYaw / Math.Max(iy, 0.01);
            if (!hasSample || newCraft || stageChanged)
            {
                AlphaPitch = rawPitch;
                AlphaRoll = rawRoll;
                AlphaYaw = rawYaw;
            }
            else
            {
                AlphaPitch = 0.5 * AlphaPitch + 0.5 * rawPitch;
                AlphaRoll = 0.5 * AlphaRoll + 0.5 * rawRoll;
                AlphaYaw = 0.5 * AlphaYaw + 0.5 * rawYaw;
            }
            hasSample = true;

            bool inertiaOk = ip > 1e-4 && ir > 1e-4 && iy > 1e-4;
            bool torqueOk = TorquePitch + TorqueRoll + TorqueYaw > 1e-4;
            Valid = inertiaOk && torqueOk;
            if (!Valid)
            {
                ResetFallbacks();
                return;
            }
            ApplyCaps();
        }

        private static void Scan(Vessel v, out double ip, out double ir, out double iy,
            out double tpPos, out double tpNeg, out double trPos, out double trNeg,
            out double tyPos, out double tyNeg)
        {
            ip = ir = iy = 0.0;
            tpPos = tpNeg = trPos = trNeg = tyPos = tyNeg = 0.0;
            List<Part> parts = v.parts;
            if (parts == null) return;

            Transform rt = v.ReferenceTransform;
            if (rt == null) rt = v.transform;
            Vector3d rightAxis = (Vector3d)rt.right;
            Vector3d noseAxis = (Vector3d)rt.up;
            Vector3d yawAxis = (Vector3d)rt.forward;
            Vector3d com = v.CoMD;

            for (int i = 0; i < parts.Count; i++)
            {
                Part p = parts[i];
                if (p == null) continue;

                double m = Math.Max(0.0, p.mass + p.resourceMass);
                if (m > 1e-9)
                {
                    Vector3d d = (Vector3d)p.WCoM - com;
                    double x = Vector3d.Dot(d, rightAxis);
                    double y = Vector3d.Dot(d, noseAxis);
                    double z = Vector3d.Dot(d, yawAxis);
                    ip += m * (y * y + z * z);
                    ir += m * (x * x + z * z);
                    iy += m * (x * x + y * y);
                }

                if (p.Modules == null) continue;
                ModuleEngines partEngine = null;
                ModuleGimbal partGimbal = null;
                for (int j = 0; j < p.Modules.Count; j++)
                {
                    PartModule pm = p.Modules[j];
                    if (pm == null) continue;
                    if (pm is ModuleEngines)
                    {
                        partEngine = (ModuleEngines)pm;
                        continue;
                    }
                    if (pm is ModuleGimbal)
                    {
                        partGimbal = (ModuleGimbal)pm;
                        // Heal a partially initialized stock engineMultsList left by an early
                        // ModuleGimbal.GetPotentialTorque call; otherwise MechJeb VesselState
                        // throws every FixedUpdate and never reaches Drive/autopilot.
                        try
                        {
                            if (partGimbal.gimbalTransforms != null &&
                                partGimbal.engineMultsList != null &&
                                partGimbal.engineMultsList.Count != partGimbal.gimbalTransforms.Count)
                                partGimbal.CreateEngineList();
                        }
                        catch (Exception) { }
                        continue;
                    }
                    Vector3 pos = Vector3.zero;
                    Vector3 neg = Vector3.zero;
                    bool ok = false;
                    try
                    {
                        if (pm is ModuleReactionWheel)
                        {
                            ((ModuleReactionWheel)pm).GetPotentialTorque(out pos, out neg);
                            ok = true;
                        }
                        else if (pm is ModuleRCS)
                        {
                            // RCS attitude torque is only available while the RCS group is on.
                            bool rcsOn = v.ActionGroups != null && v.ActionGroups[KSPActionGroup.RCS];
                            if (!rcsOn) { ok = false; continue; }
                            ((ModuleRCS)pm).GetPotentialTorque(out pos, out neg);
                            ok = true;
                        }
                        else if (pm is ModuleControlSurface)
                        {
                            ((ModuleControlSurface)pm).GetPotentialTorque(out pos, out neg);
                            ok = true;
                        }
                    }
                    catch (Exception)
                    {
                        ok = false;
                    }
                    if (!ok) continue;
                    // KSP potential-torque vector components:
                    // x = pitch (right axis), y = roll (nose axis), z = yaw.
                    tpPos += Math.Abs(pos.x);
                    tpNeg += Math.Abs(neg.x);
                    trPos += Math.Abs(pos.y);
                    trNeg += Math.Abs(neg.y);
                    tyPos += Math.Abs(pos.z);
                    tyNeg += Math.Abs(neg.z);
                }
                if (partEngine != null && partGimbal != null)
                    AddGimbalTorque(partEngine, partGimbal, com, rightAxis, noseAxis, yawAxis,
                        ref tpPos, ref tpNeg, ref trPos, ref trNeg, ref tyPos, ref tyNeg);
            }
        }

        // Own gimbal torque estimate instead of stock ModuleGimbal.GetPotentialTorque:
        // that method lazily calls CreateEngineList and can throw on first scene load.
        private static void AddGimbalTorque(ModuleEngines eng, ModuleGimbal gimbal, Vector3d com,
            Vector3d rightAxis, Vector3d noseAxis, Vector3d yawAxis,
            ref double tpPos, ref double tpNeg, ref double trPos, ref double trNeg,
            ref double tyPos, ref double tyNeg)
        {
            try
            {
                if (eng == null || gimbal == null || gimbal.gimbalLock || !gimbal.moduleIsEnabled)
                    return;
                if (gimbal.gimbalRange <= 0f || eng.thrustTransforms == null || eng.thrustTransforms.Count == 0)
                    return;
                double thrust = Math.Max(0.0, eng.maxThrust);
                if (!(thrust > 1e-6)) return;
                double limiter = Math.Max(0.0, Math.Min(1.0, gimbal.gimbalLimiter / 100.0));
                double alpha = Math.Min(60.0, gimbal.gimbalRange * limiter) * Mathf.Deg2Rad;
                double sinAlpha = Math.Sin(alpha);
                for (int t = 0; t < eng.thrustTransforms.Count; t++)
                {
                    Transform tr = eng.thrustTransforms[t];
                    if (tr == null) continue;
                    double mult = 1.0;
                    if (eng.thrustTransformMultipliers != null && t < eng.thrustTransformMultipliers.Count)
                        mult = eng.thrustTransformMultipliers[t];
                    double F = thrust * mult;
                    if (F <= 1e-9) continue;
                    Vector3d d = -(Vector3d)tr.forward;
                    if (d.sqrMagnitude < 1e-8) continue;
                    d.Normalize();
                    Vector3d r = (Vector3d)tr.position - com;
                    Vector3d baseTorque = Vector3d.Cross(r, d * F);
                    AddGimbalAxis(rightAxis, baseTorque, r, d, F, sinAlpha, ref tpPos, ref tpNeg);
                    AddGimbalAxis(noseAxis, baseTorque, r, d, F, sinAlpha, ref trPos, ref trNeg);
                    AddGimbalAxis(yawAxis, baseTorque, r, d, F, sinAlpha, ref tyPos, ref tyNeg);
                }
            }
            catch (Exception) { }
        }

        private static void AddGimbalAxis(Vector3d axis, Vector3d baseTorque, Vector3d r,
            Vector3d d, double F, double sinAlpha, ref double pos, ref double neg)
        {
            double baseComp = Vector3d.Dot(baseTorque, axis);
            Vector3d arm = Vector3d.Cross(axis, r);
            arm -= d * Vector3d.Dot(arm, d);
            double dev = F * sinAlpha * arm.magnitude;
            pos += Math.Max(0.0, baseComp + dev);
            neg += Math.Max(0.0, -baseComp + dev);
        }

        private void ApplyCaps()
        {
            // Absolute limit: angle reachable within TiltSettleTime.
            double absPitchDeg = Clamp(AlphaPitch * TiltSettleTime * TiltSettleTime * Mathf.Rad2Deg, 1.0, 15.0);
            double absRollDeg = Clamp(AlphaRoll * TiltSettleTime * TiltSettleTime * Mathf.Rad2Deg, 1.0, 15.0);
            // Relative limit: if one axis is much weaker than the other (e.g. pitch vs roll),
            // give the weak axis a smaller share of the base cap instead of demanding the
            // same tilt rate on every axis.
            double maxTiltAlpha = Math.Max(AlphaPitch, AlphaRoll);
            double pitchRel = Math.Sqrt(Math.Max(0.0, AlphaPitch) / Math.Max(maxTiltAlpha, 1e-6));
            double rollRel = Math.Sqrt(Math.Max(0.0, AlphaRoll) / Math.Max(maxTiltAlpha, 1e-6));
            TiltPitchCapDeg = Clamp(Math.Min(absPitchDeg, FallbackTiltDeg * pitchRel), 1.0, 15.0);
            TiltRollCapDeg = Clamp(Math.Min(absRollDeg, FallbackTiltDeg * rollRel), 1.0, 15.0);
            BankCapDeg = Clamp(AlphaRoll * BankSettleTime * BankSettleTime * Mathf.Rad2Deg, 6.0, 35.0);

            double absRatePitch = Math.Sqrt(Math.Max(0.0, AlphaPitch) *
                Math.Max(0.02, TiltPitchCapDeg * Mathf.Deg2Rad)) * Mathf.Rad2Deg * 0.8;
            double absRateRoll = Math.Sqrt(Math.Max(0.0, AlphaRoll) *
                Math.Max(0.02, TiltRollCapDeg * Mathf.Deg2Rad)) * Mathf.Rad2Deg * 0.8;
            RatePitchCapDeg = Clamp(Math.Min(FallbackRateDeg * pitchRel, absRatePitch), 2.0, 15.0);
            RateRollCapDeg = Clamp(Math.Min(FallbackRateDeg * rollRel, absRateRoll), 2.0, 15.0);
            RateYawCapDeg = Clamp(
                Math.Sqrt(Math.Max(0.0, AlphaYaw) * 0.1745) * Mathf.Rad2Deg * 0.8, 2.0, 15.0);
        }

        private static double Clamp(double v, double min, double max)
        {
            if (v < min) return min;
            if (v > max) return max;
            return v;
        }
    }
}
