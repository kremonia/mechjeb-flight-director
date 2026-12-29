using System;
using UnityEngine;

namespace MuMech.FlightDirector
{
    /// <summary>
    /// Hover+NAV approach speed profile (v2 planning calculator). Speed command follows a
    /// braking curve built from the actually available horizontal deceleration: tilt
    /// capability, measured passive drag and the RCS retro bonus.
    /// </summary>
    public static class HoverApproachProfile
    {
        public static double SpeedCommand(
            double dist,
            double maxTiltDeg,
            double aDrag,
            double aRcsBonus,
            double g,
            double navSpeed,
            out double aBrake)
        {
            double gg = g < 1e-3 ? 9.81 : g;
            double aTilt = gg * Math.Tan(Math.Max(0.5, maxTiltDeg) * Mathf.Deg2Rad);
            aBrake = Math.Max(0.6, aTilt + Math.Max(0.0, aDrag) + Math.Max(0.0, aRcsBonus));
            double vProfile = Math.Sqrt(2.0 * aBrake * Math.Max(0.0, dist - 2.0));
            return Math.Min(Math.Max(0.0, navSpeed), vProfile);
        }
    }
}
