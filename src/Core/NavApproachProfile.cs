using System;

namespace MuMech.FlightDirector
{
    /// <summary>
    /// Pure NAV approach speed profile (v2 planning calculator). Anchored on the handoff
    /// distance: below dHand the speed follows the Hover braking curve, above it the
    /// profile integrates v dv/a(v) plus a 1.5 s reaction term from vHand up to topSpeed.
    /// </summary>
    public static class NavApproachProfile
    {
        public static double SpeedCommand(
            double navDistance,
            double dHover,
            double vCap,
            double vHand,
            double dHand,
            double cruiseSpeed,
            double topSpeed,
            double aHand,
            Func<double, double> brakeCap,
            out double capNow)
        {
            capNow = 0.0;
            if (navDistance < dHand)
            {
                double vLow = Math.Sqrt(vCap * vCap + 2.0 * aHand * Math.Max(0.0, navDistance - dHover));
                if (vLow > vHand) vLow = vHand;
                if (vLow > cruiseSpeed) vLow = cruiseSpeed;
                capNow = brakeCap(Math.Max(1.0, vLow));
                return vLow;
            }

            double dRem = Math.Max(0.0, navDistance - dHand);
            const double step = 2.0;
            double prev = vHand;
            double s = 0.0;
            capNow = brakeCap(prev);
            while (prev < topSpeed - 1e-6)
            {
                double next = Math.Min(topSpeed, prev + step);
                double mid = 0.5 * (prev + next);
                double cap = brakeCap(mid);
                // v dv/a(v) plus a 1.5 s reaction distance term, like the TCA/MJ2 approach laws.
                double ds = (next * next - prev * prev) / (2.0 * cap) + 1.5 * (next - prev);
                if (s + ds >= dRem)
                {
                    double frac = ds > 1e-9 ? (dRem - s) / ds : 0.0;
                    double res = prev + (next - prev) * Clamp01(frac);
                    if (res < vHand) res = vHand;
                    if (res > cruiseSpeed) res = cruiseSpeed;
                    capNow = brakeCap(res);
                    return res;
                }
                s += ds;
                prev = next;
            }
            capNow = brakeCap(topSpeed);
            return topSpeed;
        }

        private static double Clamp01(double v)
        {
            return v < 0.0 ? 0.0 : (v > 1.0 ? 1.0 : v);
        }
    }
}
