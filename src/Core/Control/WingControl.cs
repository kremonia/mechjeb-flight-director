using System;

namespace MuMech.FlightDirector.Control
{
    public enum WingPhase
    {
        None = 0,
        Roll = 1,      // runway roll, heading held, full throttle
        Rotate = 2,    // nose raised in steps until the wing lifts the craft
        Climb = 3,     // climb-out to the target AGL
        Cruise = 4,    // altitude / speed / track hold
        NavHold = 5    // orbiting a reached waypoint (a plane cannot hover)
    }

    /// <summary>
    /// Pure control law for wing-borne schemes (jet plane, prop plane). It knows nothing
    /// about actuators: it consumes kinematics and emits pitch / bank / heading / axial
    /// throttle. The host maps the throttle onto engine limiters or rotor collective.
    ///
    /// Vertical: altitude -> vertical-speed profile -> flight-path angle -> pitch (P on the
    /// gamma error, slow AoA-trim integral, damping on the measured flight-path rate,
    /// slew-limited pitch). Axial: speed error -> P + trim integral -> throttle.
    /// Lateral: course error -> bank (bank-to-turn, the nose follows the velocity).
    ///
    /// Take-off: rotation in steps. Telemetry 20261219_012138 (stock prop plane): a 10 deg
    /// rotation at 50 m/s bled the speed to 37 m/s on the runway, because the prop thrust
    /// cannot pay the drag at that AoA. A weak craft now raises the nose 4, 7, 10 deg as the
    /// speed allows and drops a step again when the speed bleeds, so it lifts off at the
    /// lowest AoA its thrust can sustain. The measured lift-off speed then becomes the
    /// energy floor of the climb-out.
    /// </summary>
    public sealed class WingControl
    {
        // configuration
        public double RotationSpeedMS = 55.0;      // user setting: rotation starts here
        public double RotationPitchDeg = 10.0;     // last rotation step
        public double RotationPitchMinDeg = 4.0;   // first rotation step
        public double RotationPitchStepDeg = 3.0;
        public double RotationStepSpeedMS = 8.0;   // speed gain before the next step
        public double RotationBleedMS = 3.0;       // speed loss that cancels a step
        public double RotationRetryMS = 10.0;      // extra speed before a retry after a bleed
        public double StrongAccelMS2 = 3.0;        // roll acceleration of a craft that rotates in one step
        public double MaxGammaDeg = 12.0;
        public double AoaMinDeg = -6.0;
        public double AoaMaxDeg = 18.0;
        public double StallAoaDeg = 18.0;
        public double PitchMinDeg = -12.0;
        public double PitchMaxDeg = 20.0;
        public double BankCapDeg = 30.0;
        public double SpeedTauS = 5.0;
        public double SpeedIntegralTimeS = 20.0;
        public double ThrottleSlewPerS = 0.6;
        public bool RotorAxial;                     // axial actuator is a laggy rotor collective
        public double NavHoldRadiusM = 150.0;

        // Telemetry 20261219_011439: the pure AoA-integral loop (0.3/s) swung the pitch
        // command +-20 deg while MJ2 tracked it with a 3-5 s lag -> AGL +-150..300 m,
        // VSI +-60 m/s. Now: P on the gamma error, slow trim integral, damping on the
        // measured flight-path rate, and a slew limit on the pitch command.
        public double AoaIntegralGain = 0.05;      // 1/s, trim only
        public double GammaPropGain = 1.0;         // deg pitch per deg of gamma error
        public double GammaRateDampGain = 0.15;    // deg pitch per deg/s of flight-path rate
        public double PitchSlewDegPerS = 5.0;
        public double ClimbAccelMS2 = 1.2;         // vertical-speed profile deceleration
        public double CruiseAccelMS2 = 1.0;
        public double ClimbVsiFrac = 0.10;         // max climb VSI as a fraction of airspeed
        public double CruiseVsiFrac = 0.05;
        public double ClimbVsiMax = 20.0;
        public double CruiseVsiMax = 10.0;
        public double BankSlewDegPerS = 12.0;
        public double LiftoffFloorFrac = 1.10;     // climb needs the measured lift-off speed + 10%
        public double AirborneFloorFrac = 0.50;    // engaged in flight: floor at half the entry speed

        // state
        public WingPhase Phase;
        public double RestPitchDeg;
        public double RunwayHeadingDeg;
        public double AoaIntegralDeg;
        public double SpeedIntegral;
        public double ThrottleState;
        public double PitchCmdDeg;
        public double BankCmdDeg;
        public double VsiDesiredMS;
        public double GammaDesiredDeg;
        public double GammaDeg;
        public double SpeedAccelCmd;
        public double RollTimeS;
        public double RotatePitchDeg;
        public double LiftoffSpeedMS;
        public double SpeedFloorMS;
        public int RotateBleeds;
        private double RotateStepSpeedMS;
        private double NextStepSpeedMS;
        private double stepSpeedMS = 8.0;
        private double stepTimeS;
        public double StabilizedStepSpeedMS = 0.15;   // |dV/dt| below which a step counts as settled
        public double StabilizedStepTimeS = 4.0;      // time after which a settled step may grow
        private double RetrySpeedMS;
        public bool PhaseChanged;
        public string Note = string.Empty;

        public struct Input
        {
            public readonly double DeltaTime;
            public readonly double AglM;
            public readonly double AglTargetM;
            public readonly double TerrainGuardAglM;
            public readonly double SpeedMS;
            public readonly double VsMS;
            public readonly double TrackHeadingDeg;
            public readonly double NoseHeadingDeg;   // where the nose points now (no yaw demand)
            public readonly double SpeedCmdMS;
            public readonly double HeadingTargetDeg;
            public readonly bool NavValid;
            public readonly double NavBearingDeg;
            public readonly double NavDistanceM;
            public readonly bool OnGround;
            public readonly double AxialFullAccel;   // m/s^2 at full throttle (identified)
            public readonly double PassiveDecelMS2;  // drag deceleration at the current speed
            public readonly double AoADeg;
            public readonly double VsAccelMS2;       // measured vertical acceleration (filtered)
            public readonly double ClimbRateLimitMS; // climb rate the excess thrust can sustain
            public readonly double AxialAccelMS2;    // measured dV/dt (filtered)

            public Input(double deltaTime, double aglM, double aglTargetM, double terrainGuardAglM,
                double speedMS, double vsMS, double trackHeadingDeg, double speedCmdMS,
                double headingTargetDeg, bool navValid, double navBearingDeg, double navDistanceM,
                bool onGround, double axialFullAccel, double passiveDecelMS2, double aoaDeg,
                double noseHeadingDeg, double vsAccelMS2, double climbRateLimitMS, double axialAccelMS2)
            {
                DeltaTime = deltaTime;
                AglM = aglM;
                AglTargetM = aglTargetM;
                TerrainGuardAglM = terrainGuardAglM;
                SpeedMS = speedMS;
                VsMS = vsMS;
                TrackHeadingDeg = trackHeadingDeg;
                NoseHeadingDeg = noseHeadingDeg;
                SpeedCmdMS = speedCmdMS;
                HeadingTargetDeg = headingTargetDeg;
                NavValid = navValid;
                NavBearingDeg = navBearingDeg;
                NavDistanceM = navDistanceM;
                OnGround = onGround;
                AxialFullAccel = axialFullAccel;
                PassiveDecelMS2 = passiveDecelMS2;
                AoADeg = aoaDeg;
                VsAccelMS2 = vsAccelMS2;
                ClimbRateLimitMS = climbRateLimitMS;
                AxialAccelMS2 = axialAccelMS2;
            }
        }

        public struct Output
        {
            public readonly WingPhase Phase;
            public readonly double PitchDeg;
            public readonly double BankDeg;
            public readonly double HeadingDeg;
            public readonly double Throttle;
            public readonly double SpeedAccelCmd;
            public readonly double GammaDesiredDeg;
            public readonly double AoaCmdDeg;
            public readonly bool GearRetract;

            public Output(WingPhase phase, double pitchDeg, double bankDeg, double headingDeg,
                double throttle, double speedAccelCmd, double gammaDesiredDeg, double aoaCmdDeg, bool gearRetract)
            {
                Phase = phase;
                PitchDeg = pitchDeg;
                BankDeg = bankDeg;
                HeadingDeg = headingDeg;
                Throttle = throttle;
                SpeedAccelCmd = speedAccelCmd;
                GammaDesiredDeg = gammaDesiredDeg;
                AoaCmdDeg = aoaCmdDeg;
                GearRetract = gearRetract;
            }
        }

        public void StartRoll(double restPitchDeg, double runwayHeadingDeg, double throttleNow)
        {
            Phase = WingPhase.Roll;
            PitchCmdDeg = restPitchDeg;
            BankCmdDeg = 0.0;
            RestPitchDeg = restPitchDeg;
            RunwayHeadingDeg = runwayHeadingDeg;
            RollTimeS = 0.0;
            AoaIntegralDeg = 0.0;
            SpeedIntegral = 0.0;
            ThrottleState = throttleNow;
            RotatePitchDeg = restPitchDeg;
            RotateStepSpeedMS = 0.0;
            NextStepSpeedMS = 0.0;
            stepSpeedMS = RotationStepSpeedMS;
            stepTimeS = 0.0;
            RetrySpeedMS = 0.0;
            LiftoffSpeedMS = 0.0;
            SpeedFloorMS = 0.0;
            RotateBleeds = 0;
            Note = string.Empty;
        }

        /// <summary>Engaged in flight: continue from the current attitude and trim AoA.</summary>
        public void StartAirborne(double aoaDeg, double currentPitchDeg, double speedNow)
        {
            Phase = WingPhase.Cruise;
            AoaIntegralDeg = ControlMath.Clamp(aoaDeg, AoaMinDeg, AoaMaxDeg);
            PitchCmdDeg = currentPitchDeg;
            BankCmdDeg = 0.0;
            SpeedIntegral = 0.0;
            RotatePitchDeg = 0.0;
            LiftoffSpeedMS = 0.0;
            SpeedFloorMS = AirborneFloorFrac * Math.Max(0.0, speedNow);
            Note = string.Empty;
        }

        public void Reset()
        {
            Phase = WingPhase.None;
            AoaIntegralDeg = 0.0;
            SpeedIntegral = 0.0;
            ThrottleState = 0.0;
            PitchCmdDeg = 0.0;
            BankCmdDeg = 0.0;
            RotatePitchDeg = 0.0;
            LiftoffSpeedMS = 0.0;
            SpeedFloorMS = 0.0;
            Note = string.Empty;
        }

        public Output Step(in Input x)
        {
            double dt = Math.Max(0.001, x.DeltaTime);
            WingPhase before = Phase;
            double pitch = PitchCmdDeg;
            double bank = BankCmdDeg;
            double heading = ControlMath.NormalizeHeading(x.NoseHeadingDeg);
            double throttle = ThrottleState;
            double gammaDes = 0.0;
            double aoaCmd = 0.0;
            double aCmd = 0.0;
            bool gearRetract = false;
            Note = string.Empty;

            switch (Phase)
            {
                case WingPhase.Roll:
                    RollTimeS += dt;
                    pitch = RestPitchDeg;
                    PitchCmdDeg = RestPitchDeg;
                    BankCmdDeg = 0.0;
                    bank = 0.0;
                    heading = RunwayHeadingDeg;
                    throttle = Approach(1.0, ThrottleSlewPerS * 3.0 * dt);
                    if (RollTimeS > 12.0 && x.SpeedMS < 5.0)
                        Note = "Roll: no acceleration - check thrust/brakes";
                    if (x.SpeedMS >= RotationSpeedMS || (!x.OnGround && x.AglM > 4.0))
                    {
                        Phase = WingPhase.Rotate;
                        // A strong accelerator rotates straight to the full pitch: its excess
                        // thrust carries the climb even at the maximum-lift AoA. A weak one
                        // (stock prop planes, 0.9 m/s^2) bleeds speed at 10 deg, so it rotates
                        // in steps and lifts off at the lowest AoA its speed allows.
                        bool strong = x.AxialFullAccel >= StrongAccelMS2;
                        RotatePitchDeg = strong ? RotationPitchDeg : RotationPitchMinDeg;
                        // A weak craft keeps each step longer (same time per step as a strong
                        // one): it lifts off at a lower AoA and more speed, which is the only
                        // climb margin its thrust can pay for.
                        stepSpeedMS = RotationStepSpeedMS * ControlMath.Clamp(
                            StrongAccelMS2 / Math.Max(0.3, x.AxialFullAccel), 1.0, 4.0);
                        RotateStepSpeedMS = x.SpeedMS;
                        NextStepSpeedMS = x.SpeedMS + stepSpeedMS;
                    }
                    break;

                case WingPhase.Rotate:
                    if (!x.OnGround && x.AglM > 6.0)
                    {
                        Phase = WingPhase.Climb;
                        LiftoffSpeedMS = Math.Max(30.0, x.SpeedMS);
                        SpeedFloorMS = LiftoffFloorFrac * LiftoffSpeedMS;
                        // The wing lifts the craft at this AoA and speed: that is the trim.
                        AoaIntegralDeg = ControlMath.Clamp(x.AoADeg, AoaMinDeg, AoaMaxDeg);
                        gearRetract = true;
                    }
                    else
                    {
                        stepTimeS += dt;
                        if (RotatePitchDeg > RestPitchDeg + 0.01 &&
                            x.SpeedMS < RotateStepSpeedMS - RotationBleedMS)
                        {
                            // Speed bleeds at this AoA: the thrust cannot pay its drag.
                            RotateBleeds++;
                            if (RotatePitchDeg - RotationPitchStepDeg >= RotationPitchMinDeg - 0.5)
                            {
                                RotatePitchDeg -= RotationPitchStepDeg;
                                RotateStepSpeedMS = x.SpeedMS;
                                NextStepSpeedMS = x.SpeedMS + stepSpeedMS;
                                Note = "Speed dropping - lower nose";
                            }
                            else
                            {
                                RotatePitchDeg = RestPitchDeg;
                                RetrySpeedMS = x.SpeedMS + RotationRetryMS;
                                Note = "Speed dropping - accelerate without raising nose";
                            }
                        }
                        else if (RotatePitchDeg <= RestPitchDeg + 0.01)
                        {
                            if (x.SpeedMS >= RetrySpeedMS)
                            {
                                RotatePitchDeg = RotationPitchMinDeg;
                                RotateStepSpeedMS = x.SpeedMS;
                                NextStepSpeedMS = x.SpeedMS + stepSpeedMS;
                            }
                        }
                        else if (RotatePitchDeg < RotationPitchDeg - 0.01 &&
                                 (x.SpeedMS >= NextStepSpeedMS ||
                                  // The speed settles at this step (drag = thrust) without
                                  // lifting: a pilot would pull a little more.
                                  (stepTimeS >= StabilizedStepTimeS && x.SpeedMS >= RetrySpeedMS &&
                                   Math.Abs(x.AxialAccelMS2) < StabilizedStepSpeedMS)))
                        {
                            RotatePitchDeg = Math.Min(RotationPitchDeg, RotatePitchDeg + RotationPitchStepDeg);
                            RotateStepSpeedMS = x.SpeedMS;
                            NextStepSpeedMS = x.SpeedMS + stepSpeedMS;
                            stepTimeS = 0.0;
                        }
                        pitch = RotatePitchDeg;
                        PitchCmdDeg = RotatePitchDeg;
                        BankCmdDeg = 0.0;
                        bank = 0.0;
                        heading = RunwayHeadingDeg;
                        throttle = Approach(1.0, ThrottleSlewPerS * 3.0 * dt);
                        if (RotatePitchDeg >= RotationPitchDeg - 0.01 && x.SpeedMS > RotationSpeedMS + 60.0)
                            Note = "Not lifting off: insufficient lift/thrust";
                    }
                    break;

                case WingPhase.Climb:
                case WingPhase.Cruise:
                case WingPhase.NavHold:
                    break;

                default:
                    // Not started: idle (host should never get here).
                    throttle = Approach(0.0, ThrottleSlewPerS * dt);
                    break;
            }

            if (Phase == WingPhase.Climb || Phase == WingPhase.Cruise || Phase == WingPhase.NavHold)
                AirborneStep(x, dt, ref pitch, ref bank, ref heading, ref throttle, ref gammaDes, ref aoaCmd, ref aCmd);

            PhaseChanged = Phase != before;
            ThrottleState = throttle;
            GammaDesiredDeg = gammaDes;
            SpeedAccelCmd = aCmd;
            return new Output(Phase, pitch, bank, ControlMath.NormalizeHeading(heading), throttle,
                aCmd, gammaDes, aoaCmd, gearRetract);
        }

        private void AirborneStep(in Input x, double dt, ref double pitch, ref double bank, ref double heading,
            ref double throttle, ref double gammaDes, ref double aoaCmd, ref double aCmd)
        {
            double targetAgl = Math.Max(x.AglTargetM, x.TerrainGuardAglM);
            bool climb = Phase == WingPhase.Climb;
            double vUse = Math.Max(x.SpeedMS, 40.0);

            // Altitude -> vertical speed: constant-deceleration profile so the climb demand
            // fades out before the target (no VSI +39 m/s overshoot).
            double dh = targetAgl - x.AglM;
            double aVert = climb ? ClimbAccelMS2 : CruiseAccelMS2;
            double vsiMax = Math.Min(climb ? ClimbVsiMax : CruiseVsiMax,
                (climb ? ClimbVsiFrac : CruiseVsiFrac) * vUse);
            if (climb)
                vsiMax = Math.Min(vsiMax, x.ClimbRateLimitMS);   // excess thrust identified on the roll
            double vsiDes = Math.Sign(dh) * Math.Min(vsiMax, Math.Sqrt(2.0 * aVert * Math.Abs(dh)));
            double gammaCap = ControlMath.Clamp(0.06 * x.SpeedMS, 4.0, MaxGammaDeg);
            gammaDes = ControlMath.Clamp(vsiDes / vUse * ControlMath.Rad2Deg, -gammaCap, gammaCap);
            VsiDesiredMS = vsiDes;

            // Energy guard: the climb is allowed only above the identified lift-off speed;
            // below it the craft accelerates level, and below 85% of it the nose goes down
            // while the speed bleeds (a wing that has to slow down to climb is about to
            // stall, not climb).
            if (SpeedFloorMS > 0.0 && x.SpeedMS < SpeedFloorMS)
            {
                double vHold = SpeedFloorMS;
                double vCrit = 0.85 * SpeedFloorMS;
                double lowest = 0.0;
                if (x.SpeedMS < vCrit && x.AxialAccelMS2 < -0.2)
                    lowest = -Math.Min(6.0, 0.5 * (vCrit - x.SpeedMS));
                if (gammaDes > 0.0)
                    gammaDes *= ControlMath.Clamp((x.SpeedMS - vCrit) / Math.Max(1.0, vHold - vCrit), 0.0, 1.0);
                gammaDes = ControlMath.Clamp(gammaDes, lowest, gammaDes);
            }
            if (x.AglM < 25.0 && gammaDes < -3.0)
                gammaDes = -3.0; // just off the runway: regain speed, do not dive
            GammaDesiredDeg = gammaDes;

            double gamma = Math.Asin(ControlMath.Clamp(x.VsMS / vUse, -1.0, 1.0)) * ControlMath.Rad2Deg;
            GammaDeg = gamma;
            double err = gammaDes - gamma;
            double gammaRate = x.VsAccelMS2 * ControlMath.Rad2Deg / vUse;   // deg/s
            bool stallLimited = x.AoADeg >= StallAoaDeg && err > 0.0;
            if (!stallLimited)
                AoaIntegralDeg = ControlMath.Clamp(
                    AoaIntegralDeg + AoaIntegralGain * err * dt, AoaMinDeg, AoaMaxDeg);
            aoaCmd = AoaIntegralDeg;
            double pitchRaw = gammaDes + AoaIntegralDeg
                              + GammaPropGain * err
                              - GammaRateDampGain * gammaRate;
            if (stallLimited) pitchRaw = Math.Min(pitchRaw, gammaDes + AoaIntegralDeg);
            pitchRaw = ControlMath.Clamp(pitchRaw, PitchMinDeg, PitchMaxDeg);
            double maxStep = PitchSlewDegPerS * dt;
            pitch = PitchCmdDeg + ControlMath.Clamp(pitchRaw - PitchCmdDeg, -maxStep, maxStep);
            PitchCmdDeg = pitch;

            throttle = SpeedLoop(x, dt, out aCmd);

            bool hold = Phase == WingPhase.NavHold;
            Lateral(x, hold, ref bank, ref heading);

            if (climb && x.AglM >= x.AglTargetM - 5.0)
                Phase = WingPhase.Cruise;
            else if (Phase == WingPhase.Cruise && x.NavValid && x.NavDistanceM <= NavHoldRadiusM)
                Phase = WingPhase.NavHold;
            else if (Phase == WingPhase.NavHold && (!x.NavValid || x.NavDistanceM > 3.0 * NavHoldRadiusM))
                Phase = WingPhase.Cruise;
        }

        private double SpeedLoop(in Input x, double dt, out double aCmd)
        {
            // Never command a speed below the identified lift-off floor.
            double speedCmd = Math.Max(x.SpeedCmdMS, SpeedFloorMS > 0.0 ? SpeedFloorMS + 10.0 : 0.0);
            double ev = speedCmd - x.SpeedMS;
            double aFull = Math.Max(0.3, x.AxialFullAccel);
            aCmd = ControlMath.Clamp(ev / SpeedTauS, -3.0, aFull * 0.9);
            double kp = 1.0 / (aFull * SpeedTauS);
            double ki = kp / SpeedIntegralTimeS;
            double ff = ControlMath.Clamp(x.PassiveDecelMS2 / aFull, 0.0, 0.9);
            double raw = ff + kp * ev + SpeedIntegral;
            double u = ControlMath.Clamp(raw, 0.0, 1.0);
            bool satHigh = raw >= 1.0 && ev > 0.0;
            bool satLow = raw <= 0.0 && ev < 0.0;
            if (!satHigh && !satLow)
                SpeedIntegral = ControlMath.Clamp(SpeedIntegral + ki * ev * dt, -0.5, 0.5);
            return Approach(u, ThrottleSlewPerS * dt);
        }

        private void Lateral(in Input x, bool hold, ref double bank, ref double heading)
        {
            double desiredTrack = x.NavValid ? x.NavBearingDeg : x.HeadingTargetDeg;
            if (hold)
            {
                // Orbit the reached waypoint: track tangent to the hold circle, opening the
                // tangent when too far out and closing it when too close.
                double errR = ControlMath.Clamp(0.08 * (x.NavDistanceM - NavHoldRadiusM), -30.0, 60.0);
                desiredTrack = ControlMath.NormalizeHeading(x.NavBearingDeg + (90.0 - errR));
            }
            double bankTarget = 0.0;
            if (x.SpeedMS >= 15.0)
            {
                double err = ControlMath.DeltaAngle(x.TrackHeadingDeg, desiredTrack);
                double cap = Math.Min(BankCapDeg, 10.0 + 0.12 * x.SpeedMS);
                bankTarget = ControlMath.Clamp(1.5 * err, -cap, cap);
            }
            double maxStep = BankSlewDegPerS * Math.Max(0.001, x.DeltaTime);
            BankCmdDeg = BankCmdDeg + ControlMath.Clamp(bankTarget - BankCmdDeg, -maxStep, maxStep);
            bank = BankCmdDeg;
            // Bank-to-turn: the nose follows the velocity by weathervane stability. Commanding
            // the nose onto the track (as the first version did) saturates the yaw axis on a
            // plane with weak rudder authority -> 13 deg sideslip -> uncommanded roll.
            heading = x.NoseHeadingDeg;
        }

        private double Approach(double target, double maxStep)
        {
            double d = target - ThrottleState;
            if (d > maxStep) d = maxStep;
            if (d < -maxStep) d = -maxStep;
            return ThrottleState + d;
        }
    }
}
