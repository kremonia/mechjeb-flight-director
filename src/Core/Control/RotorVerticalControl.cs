using System;

namespace MuMech.FlightDirector.Control
{
    public enum RotorVtolPhase
    {
        Spool = 1,    // motors on, RPM rising at the minimum collective
        Release = 2,  // collective ramps slowly until the craft lifts
        Climb = 3,    // climb-rate PI to the target AGL
        Hover = 4,
        Descend = 5   // landing: free fall / flare profile
    }

    public enum RotorVerticalMode { Takeoff = 0, Hover = 1, Landing = 2, Cruise = 3 }

    /// <summary>
    /// Pure vertical control law for rotor VTOL schemes (quad / helicopter). The collective
    /// actuator differs per craft (throttle-coupled rotors, input-driven blades, blade
    /// deploy angle) but the law is the same: spool until the RPM settles -> slow release
    /// ramp (blind full collective lifted the stock Quadtaxi in 3 s and tumbled it,
    /// 20261219_012410) -> climb-rate PI with a trim integrator -> landing through the
    /// shared DescentProfile.
    /// </summary>
    public sealed class RotorVerticalControl
    {
        public RotorCollectiveActuator Actuator = RotorCollectiveActuator.RpmThrottle;
        public bool FastCollective;                // thrust answers the collective within ~0.3 s
        public double CollectMin = 0.0;
        public double CollectMax = 1.0;
        public double SpoolCollect = 0.35;         // throttle that spins the rotor up without lifting
        public double SpoolRpmRatio = 0.85;        // fixed-torque rotors reach the RPM limit
        public double SpoolMinTimeS = 10.0;       // long enough for the lag identification
        public double SpoolTimeoutS = 25.0;
        public double ReleaseRampPerS = 0.02;
        public double ReleaseTimeoutS = 40.0;
        // Velocity loop in acceleration units: a = AccelPropGain * err - AccelDampGain * dVs/dt,
        // mapped onto the collective by a thrust model around the identified hover collective.
        public double AccelCollectGain = 0.10;   // fast actuators: collective per m/s^2 (~1/g)
        public double AccelPropGain = 0.3;       // (m/s^2) per (m/s); set from the identified lag
        public double AccelDampGain = 0.6;       // s; set from the identified lag
        public double CatchUpMS = 3.0;           // descending this much faster than commanded: 3 m/s^2 brake
        public double Ki = 0.0005;
        // Collective lag identified from the RPM step response during the spool. The velocity
        // loop must stay slower than it: gains are scheduled on this value (SetLag).
        public double ActuatorLagS = 3.0;
        public double ClimbRateMax = 3.0;
        public double DescendRateMax = 2.5;
        // Position -> vertical-speed gain. Must be far slower than the velocity loop:
        // the cascade oscillated +-40..100 m in the sim with a fast gain on laggy rotors.
        public double PosGain = 0.08;               // position -> vertical-speed gain (scheduled on the lag)
        public double LiftLagS = 2.0;              // command lead at lift-off for a laggy collective

        public RotorVtolPhase Phase;
        public double Trim;
        public double Integral;
        public double Collective;
        public double SpoolTimeS;
        public double ReleaseTimeS;
        public double VsiCmd;
        public double FeedAccel;
        public bool Freefall;
        public bool HoldActive;
        public bool Arrived;
        public bool Landed;
        public string Note = string.Empty;
        public readonly DescentProfile Descent = new DescentProfile();
        private bool pendingLiftTrim;
        private bool trimInit;
        private double hoverRpmAtLift;
        private double rpmSampleTime;
        private double rpmSample;
        private int rpmSettledSamples;
        private double rpmAt2, rpmAt6, rpmAt10;   // RPM step response of the spool

        public struct Input
        {
            public readonly double DeltaTime;
            public readonly double AglM;
            public readonly double AglTargetM;
            public readonly double VsMS;
            public readonly double VsAccelMS2;
            public readonly double RpmRatio;
            public readonly bool OnGround;
            public readonly RotorVerticalMode Mode;
            public readonly double HorizontalSpeedMS;
            public readonly double AFlareMS2;

            public Input(double deltaTime, double aglM, double aglTargetM, double vsMS, double vsAccelMS2,
                double rpmRatio, bool onGround, RotorVerticalMode mode, double horizontalSpeedMS, double aFlareMS2)
            {
                DeltaTime = deltaTime;
                AglM = aglM;
                AglTargetM = aglTargetM;
                VsMS = vsMS;
                VsAccelMS2 = vsAccelMS2;
                RpmRatio = rpmRatio;
                OnGround = onGround;
                Mode = mode;
                HorizontalSpeedMS = horizontalSpeedMS;
                AFlareMS2 = aFlareMS2;
            }
        }

        public struct Output
        {
            public readonly RotorVtolPhase Phase;
            public readonly double Collective;
            public readonly double VsiCmd;
            public readonly double FeedAccel;
            public readonly bool Freefall;
            public readonly bool HoldActive;
            public readonly bool Arrived;
            public readonly bool Landed;

            public Output(RotorVtolPhase phase, double collective, double vsiCmd, double feedAccel,
                bool freefall, bool holdActive, bool arrived, bool landed)
            {
                Phase = phase;
                Collective = collective;
                VsiCmd = vsiCmd;
                FeedAccel = feedAccel;
                Freefall = freefall;
                HoldActive = holdActive;
                Arrived = arrived;
                Landed = landed;
            }
        }

        public void Configure(RotorCollectiveActuator actuator)
        {
            Actuator = actuator;
            switch (actuator)
            {
                case RotorCollectiveActuator.BladeInput:
                    // The collective is blade pitch through the stock control channel: fast.
                    FastCollective = true;
                    CollectMin = -1.0; CollectMax = 1.0; SpoolCollect = -1.0;
                    ReleaseRampPerS = 0.08; Ki = 0.006;
                    ClimbRateMax = 6.0; DescendRateMax = 4.0; LiftLagS = 0.3;
                    SetLag(0.3);
                    break;
                case RotorCollectiveActuator.BladeDeploy:
                    // FD writes the blade deploy angle: fast as well.
                    FastCollective = true;
                    CollectMin = 0.0; CollectMax = 1.0; SpoolCollect = 0.0;
                    ReleaseRampPerS = 0.04; Ki = 0.006;
                    ClimbRateMax = 6.0; DescendRateMax = 4.0; LiftLagS = 0.3;
                    SetLag(0.3);
                    break;
                default:
                    // Throttle-coupled rotors: the KAL moves the blade pitch at once, the RPM
                    // follows with a lag of 1-3 s (pure torque-coupled rotors: 3-10 s). Gains
                    // must keep the velocity loop slower than that lag or it oscillates.
                    FastCollective = false;
                    Actuator = RotorCollectiveActuator.RpmThrottle;
                    CollectMin = 0.0; CollectMax = 1.0; SpoolCollect = 0.35;
                    ReleaseRampPerS = 0.02; Ki = 0.0005;
                    ClimbRateMax = 3.0; DescendRateMax = 2.5; LiftLagS = 2.0;
                    SetLag(3.0);
                    break;
            }
        }

        /// <summary>Gain schedule on the identified collective lag (seconds).</summary>
        public void SetLag(double lagS)
        {
            ActuatorLagS = lagS;
            AccelPropGain = ControlMath.Clamp(0.9 / lagS, 0.15, 1.2);
            AccelDampGain = ControlMath.Clamp(0.2 * lagS, 0.15, 1.2);
            // Position loop ~2.5x slower than the velocity loop, or the approach rings.
            PosGain = ControlMath.Clamp(0.24 / lagS, 0.03, 0.3);
        }

        /// <summary>
        /// Lag of the RPM step answer, from the spool. For r(t) = rInf*(1 - exp(-t/tau)) the
        /// increments over equal 4 s intervals shrink geometrically:
        /// (r6 - r2) / (r10 - r6) = exp(4/tau), independent of the settled value (which a
        /// slow rotor has not reached yet when the spool ends). Spool shorter than 10 s: the
        /// rotor is quick (reached the RPM limit) or the RPM signal is absent: 1.5 s.
        /// </summary>
        private void IdentifyLag(double rpmSettled)
        {
            if (FastCollective) { SetLag(0.3); return; }
            if (rpmAt2 < 0.0 || rpmSettled <= 0.05) { SetLag(3.0); return; }
            if (rpmAt10 >= 0.0 && rpmAt6 >= 0.0)
            {
                double inc1 = rpmAt6 - rpmAt2, inc2 = rpmAt10 - rpmAt6;
                if (inc1 > 0.005 && inc2 > 0.0005 && inc1 / inc2 > 1.05)
                {
                    SetLag(ControlMath.Clamp(4.0 / Math.Log(inc1 / inc2), 0.5, 10.0));
                    return;
                }
                SetLag(0.5);
                return;
            }
            if (rpmAt6 >= 0.0)
            {
                double d1 = rpmSettled - rpmAt2, d2 = rpmSettled - rpmAt6;
                if (d1 > 0.02 && d2 > 0.005 && d1 / d2 > 1.05)
                {
                    SetLag(ControlMath.Clamp(4.0 / Math.Log(d1 / d2), 0.5, 10.0));
                    return;
                }
            }
            SetLag(1.5);
        }

        /// <summary>Start from the ground: spool, then ramp until liftoff.</summary>
        public void ResetGrounded()
        {
            Phase = RotorVtolPhase.Spool;
            Trim = CollectMin;
            Integral = 0.0;
            Collective = SpoolCollect;
            SpoolTimeS = 0.0;
            ReleaseTimeS = 0.0;
            Arrived = false;
            Landed = false;
            pendingLiftTrim = false;
            trimInit = false;
            hoverRpmAtLift = 0.0;
            rpmSampleTime = 0.0;
            rpmSample = -1.0;
            rpmSettledSamples = 0;
            rpmAt2 = rpmAt6 = rpmAt10 = -1.0;
            Note = string.Empty;
            Descent.Reset();
        }

        /// <summary>Start already airborne (Hover/Cruise engaged in flight): PI from the current collective.</summary>
        public void ResetAirborne(double currentCollective, RotorVtolPhase phase)
        {
            Phase = phase;
            Trim = ControlMath.Clamp(currentCollective, CollectMin, CollectMax);
            Integral = 0.0;
            Collective = Trim;
            SpoolTimeS = 0.0;
            ReleaseTimeS = 0.0;
            Arrived = false;
            Landed = false;
            pendingLiftTrim = false;
            trimInit = true;
            Note = string.Empty;
            Descent.Reset();
        }

        public Output Step(in Input x)
        {
            double dt = Math.Max(0.001, x.DeltaTime);
            double collective = Collective;
            double vsiCmd = x.VsMS;
            double feed = 0.0;
            Note = string.Empty;

            if (x.Mode == RotorVerticalMode.Landing)
            {
                if (Phase != RotorVtolPhase.Descend)
                {
                    Phase = RotorVtolPhase.Descend;
                    Descent.Reset();
                    // The hover integral is not a descent bias (sim: a 10 s lag rotor climbed
                    // 150 -> 400 m after "Land" with the old integral on top of the profile).
                    Integral = 0.0;
                    if (Trim <= CollectMin + 1e-6 && Trim < Collective)
                        Trim = ControlMath.Clamp(Collective, CollectMin, CollectMax);
                }
                // A laggy collective cannot flare out of a free fall: the thrust arrives
                // seconds late (sim: 23 m/s impact with a 3 s RPM lag). It gets a capped
                // profile from the start, evaluated one identified lag ahead of the craft.
                double leadS = FastCollective ? 0.0 : 1.5 * ActuatorLagS;
                double capMS = FastCollective ? 0.0 : ControlMath.Clamp(30.0 / ActuatorLagS, 4.0, 15.0);
                DescentProfile.Output d = Descent.Step(new DescentProfile.Input(
                    dt, x.AglM, x.VsMS, x.HorizontalSpeedMS, x.AFlareMS2, x.OnGround, capMS, leadS));
                Freefall = d.Freefall;
                HoldActive = d.HoldActive;
                vsiCmd = d.VsiCmdMS;
                feed = d.FeedAccelMS2;
                if (d.Freefall)
                    collective = FastCollective ? CollectMin : Math.Min(Collective, SpoolCollect);
                else if (d.HoldActive)
                    collective = Pi(x, dt, vsiCmd, 0.0);
                else
                    collective = Pi(x, dt, vsiCmd, feed);
                Landed = x.OnGround && x.AglM < 0.6;
            }
            else if (x.Mode == RotorVerticalMode.Takeoff)
            {
                Landed = false;
                switch (Phase)
                {
                    case RotorVtolPhase.Spool:
                        SpoolTimeS += dt;
                        collective = SpoolCollect;
                        // The RPM settles where the blade drag balances the torque, at a level
                        // this law cannot know: wait until it stops rising. (Stock craft
                        // telemetry 20261219: spool to full RPM in <1 s at full torque.)
                        if (SpoolTimeS >= rpmSampleTime)
                        {
                            rpmSampleTime = SpoolTimeS + 0.5;
                            if (rpmSample >= 0.0 && Math.Abs(x.RpmRatio - rpmSample) < 0.02) rpmSettledSamples++;
                            else rpmSettledSamples = 0;
                            rpmSample = x.RpmRatio;
                        }
                        if (rpmAt2 < 0.0 && SpoolTimeS >= 2.0) rpmAt2 = x.RpmRatio;
                        if (rpmAt6 < 0.0 && SpoolTimeS >= 6.0) rpmAt6 = x.RpmRatio;
                        if (rpmAt10 < 0.0 && SpoolTimeS >= 10.0) rpmAt10 = x.RpmRatio;
                        bool settled = SpoolTimeS >= SpoolMinTimeS && rpmSettledSamples >= 2;
                        if (settled || x.RpmRatio >= SpoolRpmRatio || SpoolTimeS >= SpoolTimeoutS)
                        {
                            Phase = RotorVtolPhase.Release;
                            ReleaseTimeS = 0.0;
                            collective = FastCollective ? CollectMin : SpoolCollect;
                            IdentifyLag(settled ? rpmSample : x.RpmRatio);
                        }
                        if (SpoolTimeS >= SpoolTimeoutS)
                            Note = "Rotors did not spool up - check motor/power";
                        break;

                    case RotorVtolPhase.Release:
                        ReleaseTimeS += dt;
                        collective = ControlMath.Clamp(Collective + ReleaseRampPerS * dt, CollectMin, CollectMax);
                        if (!x.OnGround || x.VsMS > 0.3)
                        {
                            Phase = RotorVtolPhase.Climb;
                            pendingLiftTrim = true;
                            hoverRpmAtLift = x.RpmRatio;
                        }
                        else if (ReleaseTimeS >= ReleaseTimeoutS)
                        {
                            Note = "No lift-off: rotor thrust too low";
                        }
                        break;

                    default:
                        if (x.OnGround)
                        {
                            // Settled back on the surface during the takeoff: keep the slow ramp.
                            collective = ControlMath.Clamp(Collective + ReleaseRampPerS * dt, CollectMin, CollectMax);
                            pendingLiftTrim = true;
                        }
                        else
                        {
                            if (pendingLiftTrim)
                            {
                                // Feed-forward from the lift-off event. The collective was ramping
                                // ahead of the thrust, so the hover value is the command minus the
                                // lead (laggy actuator), or the RPM reached at lift-off (pure RPM
                                // collective). The lower of the two is the safe one; the PI trims up.
                                if (!trimInit)
                                {
                                    double trim = Collective - ReleaseRampPerS * LiftLagS;
                                    if (!FastCollective) trim = Math.Min(trim, hoverRpmAtLift);
                                    Trim = ControlMath.Clamp(trim, CollectMin, CollectMax);
                                    Integral = 0.0;
                                    Collective = Trim;
                                    trimInit = true;
                                }
                                pendingLiftTrim = false;
                            }
                            vsiCmd = ControlMath.Clamp(PosGain * (x.AglTargetM - x.AglM), -DescendRateMax, ClimbRateMax);
                            collective = Pi(x, dt, vsiCmd, 0.0);
                            Arrived = Math.Abs(x.AglM - x.AglTargetM) < 3.0 && Math.Abs(x.VsMS) < 0.6;
                            if (Arrived) Phase = RotorVtolPhase.Hover;
                        }
                        break;
                }
            }
            else if (x.Mode == RotorVerticalMode.Hover || x.Mode == RotorVerticalMode.Cruise)
            {
                Landed = false;
                if (Phase == RotorVtolPhase.Descend || Phase == RotorVtolPhase.Spool || Phase == RotorVtolPhase.Release)
                {
                    // Hover/Cruise engaged from the air: continue from the current collective.
                    Phase = RotorVtolPhase.Hover;
                    Trim = ControlMath.Clamp(Collective, CollectMin, CollectMax);
                    Integral = 0.0;
                    pendingLiftTrim = false;
                    trimInit = true;
                }
                vsiCmd = ControlMath.Clamp(PosGain * (x.AglTargetM - x.AglM), -DescendRateMax, ClimbRateMax);
                collective = Pi(x, dt, vsiCmd, 0.0);
                Arrived = Math.Abs(x.AglM - x.AglTargetM) < 3.0 && Math.Abs(x.VsMS) < 0.6;
                if (Arrived) Phase = RotorVtolPhase.Hover;
            }
            else
            {
                collective = CollectMin;
            }

            Collective = ControlMath.Clamp(collective, CollectMin, CollectMax);
            VsiCmd = vsiCmd;
            FeedAccel = feed;
            return new Output(Phase, Collective, vsiCmd, feed, Freefall, HoldActive, Arrived, Landed);
        }

        /// <summary>Collective that adds the vertical acceleration a (on top of hover).</summary>
        private double CollectiveForAccel(double a)
        {
            if (FastCollective)
                return Trim + AccelCollectGain * a;
            // Throttle-coupled: thrust ~ collective (KAL blade pitch) to collective^2 (pure
            // RPM). 0.75 splits the difference; the integral closes the rest.
            double k = Math.Max(0.0, 1.0 + a / 9.81);
            return Trim * Math.Pow(k, 0.75);
        }

        private double Pi(in Input x, double dt, double vsiCmd, double feed)
        {
            double err = vsiCmd - x.VsMS;
            // Damping acts on the deviation from the acceleration the profile asks for: along
            // the flare the craft is meant to decelerate steadily (feed), and damping that
            // steady deceleration left a constant 2 m/s lag on the profile (sim: 5 m/s touchdown).
            double aCmd = AccelPropGain * err - AccelDampGain * (x.VsAccelMS2 - feed) + feed;
            // Sinking much faster than commanded (flare entered with a lagging collective):
            // brake hard now, the damping term must not soften this.
            if (x.VsMS < vsiCmd - CatchUpMS) aCmd = Math.Max(aCmd, 3.0);
            double raw = CollectiveForAccel(aCmd) + Integral;
            double u = ControlMath.Clamp(raw, CollectMin, CollectMax);
            bool satHigh = raw >= CollectMax && err > 0.0;
            bool satLow = raw <= CollectMin && err < 0.0;
            if (!satHigh && !satLow)
            {
                Integral = ControlMath.Clamp(Integral + Ki * err * dt, -0.3, 0.3);
                // Slowly hand the integral over to the trim so two integrators never fight.
                double shift = Integral * Math.Min(1.0, dt * 0.1);
                Integral -= shift;
                Trim = ControlMath.Clamp(Trim + shift, CollectMin, CollectMax);
            }
            if (Math.Abs(err) < 0.5 && Math.Abs(x.VsAccelMS2) < 0.4)
            {
                Trim = ControlMath.Clamp(Trim + (u - Trim) * Math.Min(1.0, dt * 0.3), CollectMin, CollectMax);
                Integral *= Math.Max(0.0, 1.0 - dt * 0.5);
            }
            return u;
        }
    }
}
