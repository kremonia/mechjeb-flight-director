using System;

namespace MuMech.FlightDirector.Control
{
    /// <summary>
    /// Vertical descent guidance shared by every scheme that lands vertically:
    /// free fall with horizontal damping until the flare acceleration is enough to reach
    /// the touch-down speed, then a constant-deceleration profile
    /// v = sqrt(vTouch^2 + 2*aFlare*(AGL - aglTouch)).
    ///
    /// Laggy collectives (throttle-coupled rotors) cannot start a flare from free fall: the
    /// thrust arrives seconds late (sim: 23 m/s impact with a 3 s RPM lag). For them the
    /// descent is a capped profile from the start, evaluated at the height the craft will
    /// have after the actuator lag (lead time), so the thrust is asked for before it is needed.
    /// </summary>
    public sealed class DescentProfile
    {
        public const double TouchdownSpeedMS = 2.0;
        public const double TouchdownAglM = 0.55;

        public bool Freefall = true;
        public bool HoldActive;

        public struct Input
        {
            public readonly double DeltaTime;
            public readonly double AglM;
            public readonly double VsMS;
            public readonly double HorizontalSpeedMS;
            public readonly double AFlareMS2;
            public readonly bool OnGround;
            public readonly double SpeedCapMS;    // descent rate cap (laggy collective), 0 = none
            public readonly double LeadTimeS;     // > 0: no free fall, profile evaluated ahead by vs*lead

            public Input(double deltaTime, double aglM, double vsMS, double horizontalSpeedMS,
                double aFlareMS2, bool onGround, double speedCapMS, double leadTimeS)
            {
                DeltaTime = deltaTime;
                AglM = aglM;
                VsMS = vsMS;
                HorizontalSpeedMS = horizontalSpeedMS;
                AFlareMS2 = aFlareMS2;
                OnGround = onGround;
                SpeedCapMS = speedCapMS;
                LeadTimeS = leadTimeS;
            }
        }

        public struct Output
        {
            public readonly bool Freefall;
            public readonly bool HoldActive;
            public readonly double VsiCmdMS;
            public readonly double FeedAccelMS2;

            public Output(bool freefall, bool holdActive, double vsiCmdMS, double feedAccelMS2)
            {
                Freefall = freefall;
                HoldActive = holdActive;
                VsiCmdMS = vsiCmdMS;
                FeedAccelMS2 = feedAccelMS2;
            }
        }

        public void Reset()
        {
            Freefall = true;
            HoldActive = false;
        }

        public Output Step(in Input x)
        {
            double aFlare = Math.Max(0.3, x.AFlareMS2);
            bool laggy = x.LeadTimeS > 0.0;
            if (Freefall)
            {
                double hAbove = Math.Max(0.1, x.AglM - TouchdownAglM);
                double aReq = (x.VsMS * x.VsMS - TouchdownSpeedMS * TouchdownSpeedMS) / (2.0 * hAbove);
                if (laggy || aReq >= aFlare || x.AglM <= 1.5)
                    Freefall = false;
            }

            if (Freefall)
            {
                HoldActive = false;
                return new Output(true, false, x.VsMS, 0.0);
            }

            // Height the craft reaches once the collective has answered (vs is negative on
            // the way down): the profile is evaluated there.
            double hAhead = x.AglM;
            if (laggy)
                hAhead = x.AglM + Math.Min(0.0, x.VsMS) * x.LeadTimeS;
            double vProfile = Math.Sqrt(TouchdownSpeedMS * TouchdownSpeedMS +
                2.0 * aFlare * Math.Max(0.0, hAhead - TouchdownAglM));
            // Capped: a steady rate, no deceleration is asked for.
            bool capped = x.SpeedCapMS > 0.5 && vProfile > x.SpeedCapMS;
            if (capped) vProfile = x.SpeedCapMS;
            double vsiCmd = -vProfile;
            double feed = capped ? 0.0 : aFlare;
            // Do not descend through a safe floor while still translating fast horizontally.
            if (!x.OnGround && x.AglM < 25.0 && x.HorizontalSpeedMS > 8.0)
            {
                HoldActive = true;
                vsiCmd = ControlMath.Clamp((25.0 - x.AglM) * 0.6, 0.0, 4.0);
                feed = 0.0;
            }
            else
            {
                HoldActive = false;
            }
            return new Output(false, HoldActive, vsiCmd, feed);
        }
    }
}
