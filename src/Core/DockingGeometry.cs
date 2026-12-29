using System;
using UnityEngine;

namespace MuMech.FlightDirector
{
    /// <summary>
    /// World-space inputs for docking geometry. Source is the vessel's own docking port
    /// (outward normal SourceForward), target is the port to dock with (outward TargetForward).
    /// RelativeVelocity is sourcePointVelocity - targetPointVelocity.
    /// </summary>
    public readonly struct DockingGeometryInput
    {
        public readonly Vector3d SourcePosition;
        public readonly Vector3d SourceForward;
        public readonly Vector3d SourceRight;
        public readonly Vector3d SourceUp;
        public readonly Vector3d TargetPosition;
        public readonly Vector3d TargetForward;
        public readonly Vector3d TargetUp;
        public readonly Vector3d RelativeVelocity;

        public DockingGeometryInput(
            Vector3d sourcePosition, Vector3d sourceForward, Vector3d sourceRight, Vector3d sourceUp,
            Vector3d targetPosition, Vector3d targetForward, Vector3d targetUp,
            Vector3d relativeVelocity)
        {
            SourcePosition = sourcePosition;
            SourceForward = sourceForward;
            SourceRight = sourceRight;
            SourceUp = sourceUp;
            TargetPosition = targetPosition;
            TargetForward = targetForward;
            TargetUp = targetUp;
            RelativeVelocity = relativeVelocity;
        }
    }

    /// <summary>
    /// Docking alignment geometry in the own-port frame (x right, y up, z outward).
    /// Positive yaw/pitch means the target docking axis (from target toward us, i.e.
    /// -TargetForward) leans toward own right/up; roll is the angle of the target's up
    /// vector around own forward. ClosureSpeedMS is positive when closing.
    /// Pure data: no KSP/UI dependencies.
    /// </summary>
    public readonly struct DockingGeometryResult
    {
        public readonly bool Valid;
        public readonly double DistanceM;
        public readonly double AxialDistanceM;
        public readonly double LateralOffsetM;
        public readonly double VerticalOffsetM;
        public readonly double ClosureSpeedMS;
        public readonly double TransverseVelocityMS;
        public readonly double LateralVelocityMS;
        public readonly double VerticalVelocityMS;
        public readonly double YawErrorDeg;
        public readonly double PitchErrorDeg;
        public readonly double RollErrorDeg;
        public readonly double AxisErrorDeg;
        public readonly bool TargetAhead;

        internal DockingGeometryResult(
            double distanceM, double axialDistanceM, double lateralOffsetM, double verticalOffsetM,
            double closureSpeedMS, double transverseVelocityMS, double lateralVelocityMS, double verticalVelocityMS,
            double yawErrorDeg, double pitchErrorDeg, double rollErrorDeg, double axisErrorDeg,
            bool targetAhead)
        {
            Valid = true;
            DistanceM = distanceM;
            AxialDistanceM = axialDistanceM;
            LateralOffsetM = lateralOffsetM;
            VerticalOffsetM = verticalOffsetM;
            ClosureSpeedMS = closureSpeedMS;
            TransverseVelocityMS = transverseVelocityMS;
            LateralVelocityMS = lateralVelocityMS;
            VerticalVelocityMS = verticalVelocityMS;
            YawErrorDeg = yawErrorDeg;
            PitchErrorDeg = pitchErrorDeg;
            RollErrorDeg = rollErrorDeg;
            AxisErrorDeg = axisErrorDeg;
            TargetAhead = targetAhead;
        }

        public static DockingGeometryResult Invalid => new DockingGeometryResult();

        public bool AxisAligned(double pitchYawTolDeg = 1.0)
        {
            return Valid && Math.Abs(YawErrorDeg) <= pitchYawTolDeg &&
                   Math.Abs(PitchErrorDeg) <= pitchYawTolDeg;
        }

        public bool OrientationAligned(double pitchYawTolDeg = 1.0, double rollTolDeg = 2.0)
        {
            return AxisAligned(pitchYawTolDeg) && Math.Abs(RollErrorDeg) <= rollTolDeg;
        }

        public bool OffsetAligned(double offsetTolM = 0.15)
        {
            return Valid && TargetAhead &&
                   Math.Abs(LateralOffsetM) <= offsetTolM &&
                   Math.Abs(VerticalOffsetM) <= offsetTolM;
        }
    }

    public static class DockingGeometry
    {
        public static DockingGeometryResult Evaluate(in DockingGeometryInput input)
        {
            Vector3d sf = SafeUnit(input.SourceForward, Vector3d.forward);
            Vector3d sr = SafeUnit(input.SourceRight, Vector3d.right);
            Vector3d su = SafeUnit(input.SourceUp, Vector3d.up);
            Vector3d tf = SafeUnit(input.TargetForward, -sf);
            Vector3d tu = SafeUnit(input.TargetUp, su);

            Vector3d d = input.TargetPosition - input.SourcePosition;
            double distance = d.magnitude;
            double axial = Vector3d.Dot(d, sf);
            double lateral = Vector3d.Dot(d, sr);
            double vertical = Vector3d.Dot(d, su);

            double closure = Vector3d.Dot(input.RelativeVelocity, sf);
            Vector3d transverseVel = input.RelativeVelocity - sf * closure;
            double lateralVel = Vector3d.Dot(input.RelativeVelocity, sr);
            double verticalVel = Vector3d.Dot(input.RelativeVelocity, su);

            // The target's docking direction pointing toward this vessel is -tf; aligned with sf.
            Vector3d targetAxis = -tf;
            double ax = Vector3d.Dot(targetAxis, sr);
            double ay = Vector3d.Dot(targetAxis, su);
            double az = Vector3d.Dot(targetAxis, sf);
            double yaw = Math.Atan2(ax, az) * FlightDirectorMath.RadToDeg;
            double pitch = Math.Asin(FlightDirectorMath.Clamp(ay, -1.0, 1.0)) * FlightDirectorMath.RadToDeg;
            double axisError = Math.Acos(FlightDirectorMath.Clamp(Vector3d.Dot(targetAxis, sf), -1.0, 1.0)) *
                               FlightDirectorMath.RadToDeg;

            // Roll: angle from own up to target up projected on the plane normal to own forward.
            Vector3d upProj = tu - sf * Vector3d.Dot(tu, sf);
            if (upProj.sqrMagnitude < 1e-10)
            {
                Vector3d alt = sr - sf * Vector3d.Dot(sr, sf);
                upProj = alt.sqrMagnitude > 1e-10 ? alt : su;
            }
            upProj = upProj.normalized;
            double roll = Math.Atan2(Vector3d.Dot(upProj, sr), Vector3d.Dot(upProj, su)) *
                          FlightDirectorMath.RadToDeg;

            return new DockingGeometryResult(distance, axial, lateral, vertical, closure,
                transverseVel.magnitude, lateralVel, verticalVel, yaw, pitch, roll, axisError, axial > 0.0);
        }

        private static Vector3d SafeUnit(Vector3d v, Vector3d fallback)
        {
            double m = v.magnitude;
            return m > 1e-9 ? v / m : fallback;
        }
    }

    public static class DockingProjection
    {
        /// <summary>
        /// Projects a world point through a camera (+Z forward, +Y up) to viewport
        /// coordinates (0..1, origin bottom-left like Unity). Returns false behind camera.
        /// </summary>
        public static bool TryProjectToViewport(
            Vector3d cameraPosition, Quaternion cameraRotation,
            double verticalFovDeg, double aspect,
            Vector3d worldPoint,
            out double viewportX, out double viewportY, out double depthM)
        {
            Vector3d p = worldPoint - cameraPosition;
            double qx = -cameraRotation.x, qy = -cameraRotation.y, qz = -cameraRotation.z, qw = cameraRotation.w;
            // Pure quaternion vector rotation (no Unity native calls; testable outside the player).
            double tx = 2.0 * (qy * p.z - qz * p.y);
            double ty = 2.0 * (qz * p.x - qx * p.z);
            double tz = 2.0 * (qx * p.y - qy * p.x);
            double lx = p.x + qw * tx + (qy * tz - qz * ty);
            double ly = p.y + qw * ty + (qz * tx - qx * tz);
            double lz = p.z + qw * tz + (qx * ty - qy * tx);
            depthM = lz;
            if (depthM <= 1e-4)
            {
                viewportX = 0.5;
                viewportY = 0.5;
                return false;
            }
            double tanHalf = Math.Tan(verticalFovDeg * FlightDirectorMath.DegToRad * 0.5);
            double halfWidth = depthM * tanHalf * Math.Max(aspect, 1e-4);
            double halfHeight = depthM * tanHalf;
            viewportX = 0.5 + lx / (2.0 * halfWidth);
            viewportY = 0.5 + ly / (2.0 * halfHeight);
            return true;
        }
    }
}
