using System;

namespace MuMech.FlightDirector.Control
{
    /// <summary>
    /// Which actuator layout the vehicle has. The guidance layer is scheme-agnostic; each
    /// scheme maps the generic guidance command onto its own actuators.
    /// </summary>
    public enum ControlSchemeKind
    {
        None = 0,
        VtolLift = 1,   // lift-role ModuleEngines (Ranger): legacy QP + tilt-thrust scheme
        WingJet = 2,    // wings + cruise engines, no lift engines (classic plane)
        WingRotor = 3,  // wings + horizontal rotors (prop plane)
        RotorVtol = 4   // vertical rotors (quad / helicopter), no lift engines
    }

    /// <summary>
    /// How a rotor VTOL changes its lift thrust. Detected by the scheme layer at spool time:
    /// stock rotors ignore the throttle unless a KAL controller maps it (stock Quadtaxi).
    /// </summary>
    public enum RotorCollectiveActuator
    {
        Unknown = 0,
        RpmThrottle = 1,   // main throttle -> rotor torque (and blade pitch through a KAL)
        BladeInput = 2,    // input-driven blades: the stock stick channel is the collective
        BladeDeploy = 3    // fixed-torque rotors: FD writes the blade deploy angle
    }

    public static class SchemeSelector
    {
        public static ControlSchemeKind Select(bool hasLiftEngines, bool hasCruiseEngines,
            int rotorLiftCount, int rotorCruiseCount)
        {
            if (hasLiftEngines) return ControlSchemeKind.VtolLift;
            if (rotorLiftCount > 0) return ControlSchemeKind.RotorVtol;
            if (hasCruiseEngines) return ControlSchemeKind.WingJet;
            if (rotorCruiseCount > 0) return ControlSchemeKind.WingRotor;
            return ControlSchemeKind.None;
        }
    }

    /// <summary>Shared math helpers for the pure control laws (no UnityEngine dependency).</summary>
    public static class ControlMath
    {
        public const double Deg2Rad = Math.PI / 180.0;
        public const double Rad2Deg = 180.0 / Math.PI;

        public static double Clamp(double v, double lo, double hi)
        {
            return v < lo ? lo : (v > hi ? hi : v);
        }

        /// <summary>Shortest signed angular difference to - target, degrees in (-180, 180].</summary>
        public static double DeltaAngle(double from, double to)
        {
            double d = (to - from) % 360.0;
            if (d > 180.0) d -= 360.0;
            if (d <= -180.0) d += 360.0;
            return d;
        }

        public static double NormalizeHeading(double h)
        {
            h %= 360.0;
            if (h < 0.0) h += 360.0;
            return h;
        }
    }
}
