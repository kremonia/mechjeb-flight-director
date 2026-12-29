using System;

namespace MuMech.FlightDirector
{
    /// <summary>
    /// Measured passive deceleration model for NAV braking (v2 core calculator).
    /// 24 bins of 25 m/s with EMA learning; a bin becomes valid only after several
    /// consistent samples, so a single transient during acceleration cannot corrupt it.
    /// Unmeasured bins are extrapolated from the nearest measured one with the V^2 law of
    /// drag; with nothing measured the model falls back to a conservative drag seed.
    /// Pure: no UnityEngine types (covered by tools/regression/ControlSim.cs).
    /// </summary>
    public sealed class NavIdleModel
    {
        public const int BinCount = 24;
        public const double BinWidthMS = 25.0;
        private const int MinBinSamples = 5;

        private readonly double[] bins = new double[BinCount];
        private readonly bool[] valid = new bool[BinCount];
        private readonly int[] counts = new int[BinCount];

        public void Reset()
        {
            Array.Clear(bins, 0, bins.Length);
            Array.Clear(valid, 0, valid.Length);
            Array.Clear(counts, 0, counts.Length);
        }

        public bool IsBinValid(int index)
        {
            return index >= 0 && index < BinCount && valid[index];
        }

        /// <summary>For telemetry: how many bins are valid and the value of a bin (NaN if not).</summary>
        public int ValidCount
        {
            get
            {
                int n = 0;
                for (int i = 0; i < BinCount; i++) if (valid[i]) n++;
                return n;
            }
        }

        public double BinValue(int index)
        {
            return IsBinValid(index) ? bins[index] : double.NaN;
        }

        public readonly struct SeedContext
        {
            public readonly double SpeedMS;
            public readonly double GravityMS2;
            public readonly double AtmDensity;
            public readonly double MassT;
            public readonly double SeedCdA;
            public readonly double FloorMS2;

            public SeedContext(double speedMS, double gravityMS2, double atmDensity,
                double massT, double seedCdA, double floorMS2)
            {
                SpeedMS = speedMS;
                GravityMS2 = gravityMS2;
                AtmDensity = atmDensity;
                MassT = massT;
                SeedCdA = seedCdA;
                FloorMS2 = floorMS2;
            }
        }

        public static double SeedDecel(in SeedContext c)
        {
            double v = Math.Max(0.1, c.SpeedMS);
            double g = c.GravityMS2 < 1e-3 ? 9.81 : c.GravityMS2;
            double massT = Math.Max(0.1, c.MassT);
            double rho = Math.Max(0.0001, c.AtmDensity);
            double cda = Math.Max(0.2, c.SeedCdA);
            double q = 0.5 * rho * v * v / 1000.0; // kPa
            double cdaBrake = Math.Min(2.2, Math.Max(0.55, cda * 0.55));
            double aDrag = cdaBrake * q / massT;
            double safeDeg = Clamp(1.15 / Math.Max(q, 0.02) * 180.0 / Math.PI, 1.5, 15.0);
            double aTilt = g * Math.Tan(safeDeg * Math.PI / 180.0) * 0.25;
            double seed = 0.85 * aDrag + aTilt + 0.25;
            double floor = Clamp(c.FloorMS2, 0.5, 4.0);
            if (seed < floor) seed = floor;
            return Clamp(seed, 0.35, 60.0);
        }

        public readonly struct ObserveContext
        {
            public readonly double SpeedMS;
            public readonly double VerticalSpeedMS;
            public readonly double GravityMS2;
            public readonly double AccelMS2;
            public readonly double DeltaTime;
            public readonly double LiftThrustKN;
            public readonly double CruiseThrustKN;
            public readonly double MassT;
            public readonly double CruiseLimiterPct;
            public readonly double SeedCdA;
            public readonly double FloorMS2;
            public readonly double AtmDensity;
            public readonly bool RcsBrakeActive;
            public readonly double RcsDecelMS2;      // deceleration the RCS brake delivers now
            public readonly bool PitchBrakeActive;
            public readonly bool AirbrakesDeployed;

            public ObserveContext(double speedMS, double verticalSpeedMS, double gravityMS2,
                double accelMS2, double deltaTime, double liftThrustKN, double cruiseThrustKN,
                double massT, double cruiseLimiterPct, double seedCdA, double floorMS2,
                double atmDensity, bool rcsBrakeActive, double rcsDecelMS2, bool pitchBrakeActive,
                bool airbrakesDeployed)
            {
                SpeedMS = speedMS;
                VerticalSpeedMS = verticalSpeedMS;
                GravityMS2 = gravityMS2;
                AccelMS2 = accelMS2;
                DeltaTime = deltaTime;
                LiftThrustKN = liftThrustKN;
                CruiseThrustKN = cruiseThrustKN;
                MassT = massT;
                CruiseLimiterPct = cruiseLimiterPct;
                SeedCdA = seedCdA;
                FloorMS2 = floorMS2;
                AtmDensity = atmDensity;
                RcsBrakeActive = rcsBrakeActive;
                RcsDecelMS2 = rcsDecelMS2;
                PitchBrakeActive = pitchBrakeActive;
                AirbrakesDeployed = airbrakesDeployed;
            }
        }

        public void Observe(in ObserveContext c)
        {
            if (c.SpeedMS < 30.0) return;
            // The RCS brake is a known force: take it out of the measured deceleration and
            // keep learning, otherwise the low-speed bins never see a sample (Ranger
            // 20261219_010836: braking with the RCS latch on from 340 m/s down, no bin below
            // 325 m/s ever learned).
            double rcsDecel = 0.0;
            if (c.RcsBrakeActive)
            {
                if (c.RcsDecelMS2 <= 0.05) return;
                rcsDecel = c.RcsDecelMS2;
            }
            if (c.PitchBrakeActive || c.AirbrakesDeployed) return;
            double massT = Math.Max(0.1, c.MassT);
            double g = c.GravityMS2 < 1e-3 ? 9.81 : c.GravityMS2;
            double weight = Math.Max(1.0, massT * g);
            // Only wing-borne bins are clean (lift engines may tilt and add horizontal thrust).
            if (c.LiftThrustKN > 0.10 * weight) return;
            double thrustAccel = c.CruiseThrustKN / massT;
            // Accept either a near-idle throttle (the deceleration itself is passive) or a
            // steady thrust-balanced cruise (|dV/dt| small, so finalThrust matches the
            // physical thrust). Transients with high throttle corrupt the estimate because
            // finalThrust lags the physics tick.
            bool idleThrottle = c.CruiseLimiterPct < 6.0;
            bool steady = Math.Abs(c.AccelMS2) < 0.8;
            if (!idleThrottle && !steady) return;
            double aObs = -c.AccelMS2 + thrustAccel - rcsDecel
                          - g * c.VerticalSpeedMS / Math.Max(c.SpeedMS, 10.0);
            if (double.IsNaN(aObs) || double.IsInfinity(aObs) || aObs < 0.0 || aObs > 60.0) return;
            int idx = Math.Min(BinCount - 1, Math.Max(0, (int)(c.SpeedMS / BinWidthMS)));
            double value = Math.Max(0.2, aObs);
            double alpha = Math.Min(0.5, Math.Max(0.01, c.DeltaTime / 3.0));
            if (counts[idx] == 0)
                bins[idx] = SeedDecel(new SeedContext(c.SpeedMS, g, c.AtmDensity, c.MassT, c.SeedCdA, c.FloorMS2));
            counts[idx]++;
            bins[idx] += alpha * (value - bins[idx]);
            if (!valid[idx] && counts[idx] >= MinBinSamples)
                valid[idx] = true;
        }

        public double Decel(double v, in SeedContext seed)
        {
            if (v < 0.1) v = 0.1;
            int idx = Math.Min(BinCount - 1, Math.Max(0, (int)(v / BinWidthMS)));
            if (valid[idx]) return bins[idx];
            int lo = -1;
            for (int i = idx - 1; i >= 0; i--)
                if (valid[i]) { lo = i; break; }
            int hi = -1;
            for (int i = idx + 1; i < BinCount; i++)
                if (valid[i]) { hi = i; break; }
            if (lo >= 0 && hi >= 0)
            {
                double vlo = (lo + 0.5) * BinWidthMS, vhi = (hi + 0.5) * BinWidthMS;
                double t = (v - vlo) / Math.Max(1.0, vhi - vlo);
                return Clamp(bins[lo] + t * (bins[hi] - bins[lo]), 0.3, 60.0);
            }
            if (lo >= 0 || hi >= 0)
            {
                // Drag scales with V^2: scale the nearest measured bin instead of holding
                // its value (Ranger 20261219_010836: 18 m/s^2 from the 337 m/s bin assumed
                // down to 150 m/s, real 6-7 m/s^2 at 200 -> brake 4.5 km late, fly-past).
                int i = lo >= 0 ? lo : hi;
                double vRef = (i + 0.5) * BinWidthMS;
                double k = v / vRef;
                return Clamp(bins[i] * k * k, 0.3, 60.0);
            }
            return SeedDecel(seed);
        }

        private static double Clamp(double v, double lo, double hi)
        {
            return v < lo ? lo : (v > hi ? hi : v);
        }
    }
}
