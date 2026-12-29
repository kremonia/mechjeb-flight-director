using System;
using UnityEngine;

namespace MuMech.FlightDirector
{
    /// <summary>Allocation-free math helpers shared by control and construction domains.</summary>
    public static class FlightDirectorMath
    {
        public const double DegToRad = Math.PI / 180.0;
        public const double RadToDeg = 180.0 / Math.PI;
        public const double G0 = 9.80665;

        public static double Clamp(double value, double min, double max)
        {
            if (value < min) return min;
            if (value > max) return max;
            return value;
        }

        public static double Clamp01(double value)
        {
            if (value < 0.0) return 0.0;
            if (value > 1.0) return 1.0;
            return value;
        }

        public static double NormalizeHeadingDeg(double headingDeg)
        {
            headingDeg %= 360.0;
            if (headingDeg < 0.0) headingDeg += 360.0;
            return headingDeg;
        }

        public static double DeltaAngleDeg(double fromDeg, double toDeg)
        {
            double d = (toDeg - fromDeg) % 360.0;
            if (d > 180.0) d -= 360.0;
            else if (d < -180.0) d += 360.0;
            return d;
        }

        public static Vector3d HorizontalUnit(Vector3d vector, Vector3d worldUp)
        {
            Vector3d h = vector - worldUp * Vector3d.Dot(vector, worldUp);
            double mag = h.magnitude;
            return mag > 1e-9 ? h / mag : Vector3d.zero;
        }

        public static double HorizontalMagnitude(Vector3d vector, Vector3d worldUp)
        {
            Vector3d h = vector - worldUp * Vector3d.Dot(vector, worldUp);
            return h.magnitude;
        }

        public static Vector3d HorizontalDirection(Vector3d vector, Vector3d worldUp)
        {
            Vector3d h = vector - worldUp * Vector3d.Dot(vector, worldUp);
            double mag = h.magnitude;
            return mag > 1e-9 ? h / mag : Vector3d.zero;
        }

        public static double SafeAcosClamped(double value)
        {
            if (value > 1.0) value = 1.0;
            else if (value < -1.0) value = -1.0;
            return Math.Acos(value);
        }
    }
}
