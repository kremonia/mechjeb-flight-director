using System.Collections.Generic;
using UnityEngine;

namespace MuMech.FlightDirector
{
    /// <summary>
    /// Available retro-thrust acceleration from RCS (v2 core calculator). Scans
    /// ModuleRCS transforms, applies pressure-dependent Isp, per-axis enable masks and
    /// the actual thruster orientations, and projects the result on the desired force
    /// direction ( MechJeb RCSController sign convention is applied by the caller).
    /// </summary>
    public static class RcsBrakeModel
    {
        public static double ComputeRetroAccel(Vessel vessel, Vector3d worldForceDir)
        {
            if (vessel == null || worldForceDir.sqrMagnitude < 1e-8) return 0.0;
            Transform vt = vessel.GetTransform();
            if (vt == null) return 0.0;
            Vector3d localDir = Quaternion.Inverse(vt.rotation) * (Vector3)worldForceDir.normalized;
            List<Part> parts = vessel.parts;
            if (parts == null) return 0.0;
            double sum = 0.0;
            for (int pi = 0; pi < parts.Count; pi++)
            {
                Part part = parts[pi];
                if (part == null || part.Modules == null) continue;
                float pressure = (float)part.staticPressureAtm;
                for (int mi = 0; mi < part.Modules.Count; mi++)
                {
                    ModuleRCS rcs = part.Modules[mi] as ModuleRCS;
                    if (rcs == null) continue;
                    if ((part.ShieldedFromAirstream && !rcs.shieldedCanThrust) ||
                        !rcs.rcsEnabled || !rcs.isEnabled || rcs.isJustForShow || rcs.flameout)
                        continue;
                    double vacuumIsp = rcs.atmosphereCurve.Evaluate(0f);
                    double ispFactor = vacuumIsp > 0.0
                        ? rcs.atmosphereCurve.Evaluate(pressure) / vacuumIsp * rcs.ispMult
                        : 0.0;
                    if (ispFactor <= 0.0) continue;
                    double power = rcs.thrusterPower * rcs.thrustPercentage * 0.01
                                   * rcs.flowMult * ispFactor;
                    if (power <= 1e-9 || rcs.thrusterTransforms == null) continue;
                    Vector3 axisMask = new Vector3(rcs.enableX ? 1f : 0f,
                        rcs.enableZ ? 1f : 0f, rcs.enableY ? 1f : 0f);
                    for (int ti = 0; ti < rcs.thrusterTransforms.Count; ti++)
                    {
                        Transform t = rcs.thrusterTransforms[ti];
                        if (t == null || !t.gameObject.activeInHierarchy) continue;
                        Vector3 td = rcs.useZaxis ? -t.forward : -t.up;
                        Vector3 localThrust = vt.InverseTransformDirection(td * (float)power);
                        localThrust = Vector3.Scale(localThrust, axisMask);
                        double proj = Vector3d.Dot((Vector3d)localThrust, localDir);
                        if (proj > 0.0) sum += proj;
                    }
                }
            }
            if (sum < 1e-6 || vessel.totalMass < 0.01) return 0.0;
            return sum / vessel.totalMass;
        }
    }
}
