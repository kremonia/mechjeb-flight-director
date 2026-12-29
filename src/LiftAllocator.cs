using System;
using System.Collections.Generic;
using UnityEngine;

namespace MuMech
{
    public enum FlightDirectorEngineRole
    {
        Auto = 0,
        Lift = 1,
        Cruise = 2,
        Manual = 3
    }

    public class FlightDirectorEngine
    {
        public Part part;
        public ModuleEngines engine;
        public ModuleGimbal gimbal;
        public string title;
        public int moduleIndex;
        public FlightDirectorEngineRole suggestedRole = FlightDirectorEngineRole.Manual;
        public double maxThrustKN;
        public double effectiveMaxThrustKN;
        public double observedThrustRatio = 1.0;
    }

    /// <summary>
    /// Small quadratic-programming allocator for lift engines.
    /// It chooses per-engine thrust fractions in [0,1] that best match
    /// a target force (and optionally a target torque).
    /// </summary>
    public static class LiftAllocator
    {
        public sealed class Workspace
        {
            private int n;
            private double[,] a;
            private double[] b;

            internal alglib.minqpstate state;

            internal void Ensure(int count)
            {
                if (count == n) return;
                n = count;
                a = new double[count, count];
                b = new double[count];
                state = null;
            }

            internal double[,] A { get { return a; } }
            internal double[] B { get { return b; } }
        }

        public static bool Solve(
            List<FlightDirectorEngine> engines,
            List<Vector3d> forces,
            List<Vector3d> torques,
            Vector3d targetForce,
            Vector3d targetTorque,
            out double[] fractions)
        {
            int n = engines.Count;
            fractions = new double[n];
            return SolveInto(engines, forces, torques, targetForce, targetTorque, fractions, null);
        }

        public static bool SolveInto(
            List<FlightDirectorEngine> engines,
            List<Vector3d> forces,
            List<Vector3d> torques,
            Vector3d targetForce,
            Vector3d targetTorque,
            double[] fractions,
            Workspace workspace)
        {
            int n = engines.Count;
            if (fractions == null || fractions.Length < n)
                return false;
            for (int i = 0; i < n; i++) fractions[i] = 0.0;
            if (n == 0 || forces.Count != n || torques.Count != n)
                return false;

            // With a single lift engine there is no throttling degree of freedom to
            // change torque: asking the QP to minimize torque error as well as force
            // error would return half the required thrust. Match the target force
            // directly; attitude control (SmartASS / gimbal / RCS / reaction wheel)
            // handles the resulting torque.
            if (n == 1)
            {
                double ff = Vector3d.Dot(forces[0], forces[0]);
                fractions[0] = ff > 1e-12 ? Mathf.Clamp01((float)(Vector3d.Dot(forces[0], targetForce) / ff)) : 0.0;
                return true;
            }

            double forceScale = 0.0;
            double torqueScale = 0.0;
            for (int i = 0; i < n; i++)
            {
                forceScale += forces[i].magnitude;
                torqueScale += torques[i].magnitude;
            }
            if (forceScale < 1e-9) forceScale = 1.0;
            if (torqueScale < 1e-9) torqueScale = 1.0;

            double wf = 1.0;
            double wt = 1.0;
            double reg = 1e-4;
            double f2 = forceScale * forceScale;
            double t2 = torqueScale * torqueScale;

            Workspace ws = workspace ?? new Workspace();
            ws.Ensure(n);
            double[,] a = ws.A;
            double[] b = ws.B;

            for (int i = 0; i < n; i++)
            {
                b[i] = -wf * Vector3d.Dot(forces[i], targetForce) / f2
                       - wt * Vector3d.Dot(torques[i], targetTorque) / t2;
                for (int j = 0; j < n; j++)
                {
                    a[i, j] = wf * Vector3d.Dot(forces[i], forces[j]) / f2
                              + wt * Vector3d.Dot(torques[i], torques[j]) / t2;
                    if (i == j) a[i, j] += reg;
                }
            }

            try
            {
                alglib.minqpstate state = ws.state;
                if (state == null)
                {
                    alglib.minqpcreate(n, out state);
                    ws.state = state;
                }
                alglib.minqpsetquadraticterm(state, a, false);
                alglib.minqpsetlinearterm(state, b);
                alglib.minqpsetbcall(state, 0.0, 1.0);
                alglib.minqpsetalgodensegenipm(state, 0.0);
                alglib.minqpoptimize(state);
                double[] x;
                alglib.minqpreport rep;
                alglib.minqpresults(state, out x, out rep);
                if (x == null || x.Length != n)
                {
                    ws.state = null;
                    return false;
                }
                for (int i = 0; i < n; i++)
                {
                    if (double.IsNaN(x[i]) || double.IsInfinity(x[i]))
                    {
                        ws.state = null;
                        return false;
                    }
                    fractions[i] = Mathf.Clamp01((float)x[i]);
                }
                return true;
            }
            catch (Exception)
            {
                ws.state = null;
                return false;
            }
        }

        public static void UniformFallback(List<FlightDirectorEngine> engines, double fraction, double[] fractions)
        {
            double f = Mathf.Clamp01((float)fraction);
            for (int i = 0; i < engines.Count && i < fractions.Length; i++)
                fractions[i] = f;
        }
    }
}
