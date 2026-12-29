using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using UnityEngine;

namespace MuMech
{
    public partial class MechJebModuleFlightDirector : DisplayModule
    {
private void UpdateNavAirbrakes(bool wantDeploy)
        {
            if (Vessel == null) return;
            int vid = Vessel.GetInstanceID();
            if (wantDeploy)
            {
                if (navAirbrakesDeployed) return;
                if (navAirbrakeScannedId != vid)
                {
                    navAirbrakes.Clear();
                    navAirbrakePrev.Clear();
                    navAirbrakeScannedId = vid;
                    List<Part> parts = Vessel.parts;
                    if (parts != null)
                    {
                        for (int i = 0; i < parts.Count; i++)
                        {
                            Part part = parts[i];
                            if (part == null || part.Modules == null) continue;
                            for (int j = 0; j < part.Modules.Count; j++)
                            {
                                ModuleAeroSurface aero = part.Modules[j] as ModuleAeroSurface;
                                if (aero != null)
                                    navAirbrakes.Add(aero);
                            }
                        }
                    }
                }
                navAirbrakesDeployed = true;
                for (int i = 0; i < navAirbrakes.Count; i++)
                {
                    ModuleAeroSurface aero = navAirbrakes[i];
                    if (aero == null) continue;
                    if (!navAirbrakePrev.ContainsKey(aero))
                        navAirbrakePrev[aero] = aero.deploy;
                    aero.deploy = true;
                }
            }
            else
            {
                if (!navAirbrakesDeployed && navAirbrakes.Count == 0) return;
                for (int i = 0; i < navAirbrakes.Count; i++)
                {
                    ModuleAeroSurface aero = navAirbrakes[i];
                    if (aero == null) continue;
                    bool prev;
                    if (navAirbrakePrev.TryGetValue(aero, out prev))
                        aero.deploy = prev;
                }
                navAirbrakesDeployed = false;
                navAirbrakes.Clear();
                navAirbrakePrev.Clear();
            }
        }

        
private void ComputeDefaultEngineVectors(FlightDirectorEngine fe, Vector3d com, out Vector3d force, out Vector3d torque)
        {
            force = Vector3d.zero;
            torque = Vector3d.zero;
            ModuleEngines me = fe.engine;
            if (me == null || me.thrustTransforms == null) return;

            ModuleGimbal gimbal = fe.gimbal;

            List<Transform> trs = me.thrustTransforms;
            List<float> mults = me.thrustTransformMultipliers;
            double maxThrust = fe.effectiveMaxThrustKN > 1e-6 ? fe.effectiveMaxThrustKN : me.maxThrust;
            for (int j = 0; j < trs.Count; j++)
            {
                Transform tr = trs[j];
                if (tr == null) continue;
                double mult = (mults != null && j < mults.Count) ? mults[j] : 1.0;

                // Default exhaust direction: undo current gimbal deflection using initRots,
                // like TCA EngineWrapper.defaultThrustDir (static balance ignores gimbals).
                Vector3 exhaust = tr.forward;
                if (gimbal != null && gimbal.gimbalTransforms != null && gimbal.initRots != null)
                {
                    int count = Math.Min(gimbal.gimbalTransforms.Count, gimbal.initRots.Count);
                    for (int gi = 0; gi < count; gi++)
                    {
                        Transform gt = gimbal.gimbalTransforms[gi];
                        if (gt == null) continue;
                        if (tr != gt && !tr.IsChildOf(gt)) continue;
                        Vector3 localThrust = tr == gt
                            ? Vector3.forward
                            : gt.InverseTransformDirection(tr.forward);
                        Vector3 defExhaust = gt.TransformDirection(
                            Quaternion.Inverse(gt.localRotation) * gimbal.initRots[gi] * localThrust);
                        if (defExhaust.sqrMagnitude > 1e-8f)
                            exhaust = defExhaust.normalized * tr.forward.magnitude;
                        break;
                    }
                }

                Vector3d dir = -(Vector3d)exhaust;
                Vector3d f = dir * (maxThrust * mult);
                Vector3d r = (Vector3d)tr.position - com;
                force += f;
                torque += Vector3d.Cross(r, f);
            }
        }

        
private double ComputeVerticalTWR()
        {
            if (Vessel == null) return 0.0;
            Vector3d worldUp = GetWorldUp();
            double totalUpThrust = 0.0;
            for (int i = 0; i < engineList.Count; i++)
            {
                FlightDirectorEngine fe = engineList[i];
                if (fe.engine == null || EffectiveRole(fe) != FlightDirectorEngineRole.Lift) continue;
                if (fe.engine.thrustTransforms == null) continue;
                List<Transform> trs = fe.engine.thrustTransforms;
                List<float> mults = fe.engine.thrustTransformMultipliers;
                for (int j = 0; j < trs.Count; j++)
                {
                    Transform tr = trs[j];
                    if (tr == null) continue;
                    double mult = (mults != null && j < mults.Count) ? mults[j] : 1.0;
                    Vector3d dir = -(Vector3d)tr.forward;
                    double up = Vector3d.Dot(dir, worldUp);
                    if (up > 0.0)
                        totalUpThrust += (fe.effectiveMaxThrustKN > 1e-6 ? fe.effectiveMaxThrustKN : fe.engine.maxThrust) * mult * up;
                }
            }
            double g = FlightGlobals.getGeeForceAtPosition(Vessel.CoMD).magnitude;
            if (g < 1e-6 || Vessel.totalMass < 1e-6) return 0.0;
            return totalUpThrust / (Vessel.totalMass * g);
        }

        
private double ComputeOperationalVerticalTWR()
        {
            if (Vessel == null) return 0.0;
            Vector3d worldUp = GetWorldUp();
            double totalUpThrust = 0.0;
            for (int i = 0; i < engineList.Count; i++)
            {
                FlightDirectorEngine fe = engineList[i];
                if (fe.engine == null || EffectiveRole(fe) != FlightDirectorEngineRole.Lift) continue;
                if (!fe.engine.isOperational || !fe.engine.EngineIgnited) continue;
                if (fe.engine.thrustTransforms == null) continue;
                List<Transform> trs = fe.engine.thrustTransforms;
                List<float> mults = fe.engine.thrustTransformMultipliers;
                for (int j = 0; j < trs.Count; j++)
                {
                    Transform tr = trs[j];
                    if (tr == null) continue;
                    double mult = (mults != null && j < mults.Count) ? mults[j] : 1.0;
                    Vector3d dir = -(Vector3d)tr.forward;
                    double up = Vector3d.Dot(dir, worldUp);
                    if (up > 0.0)
                        totalUpThrust += (fe.effectiveMaxThrustKN > 1e-6 ? fe.effectiveMaxThrustKN : fe.engine.maxThrust) * mult * up;
                }
            }
            double g = FlightGlobals.getGeeForceAtPosition(Vessel.CoMD).magnitude;
            if (g < 1e-6 || Vessel.totalMass < 1e-6) return 0.0;
            return totalUpThrust / (Vessel.totalMass * g);
        }

        
private double SumEffectiveMaxThrust(FlightDirectorEngineRole role)
        {
            double sum = 0.0;
            for (int i = 0; i < engineList.Count; i++)
            {
                FlightDirectorEngine fe = engineList[i];
                if (fe == null || fe.engine == null || EffectiveRole(fe) != role) continue;
                sum += fe.effectiveMaxThrustKN > 1e-6 ? fe.effectiveMaxThrustKN : fe.engine.maxThrust;
            }
            return sum;
        }

        
private void UpdateObservedMaxThrust(double dt)
        {
            // Universal environment/flow-limited full-thrust estimate: compare the actual
            // finalThrust with the nominal maxThrust scaled by the last commanded limiter.
            // Runs before UpdateVTOLControl changes thrustPercentage this tick, so the
            // limiter still corresponds to the physics tick that produced finalThrust.
            if (Vessel == null || engineList == null) return;
            double alpha = Math.Min(0.5, Math.Max(0.01, dt / 1.5));
            for (int i = 0; i < engineList.Count; i++)
            {
                FlightDirectorEngine fe = engineList[i];
                if (fe == null || fe.engine == null || fe.maxThrustKN <= 1e-6) continue;
                ModuleEngines me = fe.engine;
                if (!me.EngineIgnited || !me.isOperational) continue;
                double frac = me.thrustPercentage * 0.01;
                if (frac < 0.08 || frac > 1.05) continue;
                double thrust = me.finalThrust;
                if (double.IsNaN(thrust) || double.IsInfinity(thrust) || thrust <= 0.0) continue;
                double ratio = thrust / (fe.maxThrustKN * frac);
                if (double.IsNaN(ratio) || double.IsInfinity(ratio) || ratio <= 0.02) continue;
                ratio = ClampD(ratio, 0.2, 1.0);
                fe.observedThrustRatio += alpha * (ratio - fe.observedThrustRatio);
                fe.observedThrustRatio = ClampD(fe.observedThrustRatio, 0.2, 1.0);
                fe.effectiveMaxThrustKN = fe.maxThrustKN * fe.observedThrustRatio;
            }
        }

        
private double SumFinalThrust(FlightDirectorEngineRole role)
        {
            double sum = 0.0;
            for (int i = 0; i < engineList.Count; i++)
            {
                FlightDirectorEngine fe = engineList[i];
                if (fe.engine == null || EffectiveRole(fe) != role) continue;
                sum += fe.engine.finalThrust;
            }
            return sum;
        }

        
private bool TryGetLiftThrustAxisAbstract(out Vector3d axis)
        {
            axis = Vector3d.zero;
            if (Vessel == null || Vessel.ReferenceTransform == null) return false;
            Vector3d com = (Vector3d)Vessel.CoMD;
            Vector3d sum = Vector3d.zero;
            for (int i = 0; i < engineList.Count; i++)
            {
                FlightDirectorEngine fe = engineList[i];
                if (fe == null || fe.engine == null ||
                    EffectiveRole(fe) != FlightDirectorEngineRole.Lift) continue;
                Vector3d f, t;
                ComputeDefaultEngineVectors(fe, com, out f, out t);
                sum += f;
            }
            if (sum.sqrMagnitude < 1e-8) return false;
            // ReferenceTransform local axes: x right, y nose, z forward (dorsal = -z).
            // Abstract attitude frame at heading 0: x east/right, y up/dorsal, z north/nose.
            Vector3 local = Vessel.ReferenceTransform.InverseTransformDirection((Vector3)sum.normalized);
            axis = new Vector3d(local.x, -local.z, local.y);
            if (axis.sqrMagnitude < 1e-8) return false;
            axis.Normalize();
            return true;
        }

        
private double SumVerticalLiftThrust(Vector3d worldUp)
        {
            double sum = 0.0;
            for (int i = 0; i < engineList.Count; i++)
            {
                FlightDirectorEngine fe = engineList[i];
                if (fe.engine == null || EffectiveRole(fe) != FlightDirectorEngineRole.Lift) continue;
                double thrust = fe.engine.finalThrust;
                if (thrust <= 1e-9 || fe.engine.thrustTransforms == null || fe.engine.thrustTransforms.Count == 0)
                    continue;
                List<Transform> trs = fe.engine.thrustTransforms;
                List<float> mults = fe.engine.thrustTransformMultipliers;
                double weightedUp = 0.0;
                double totalMult = 0.0;
                for (int j = 0; j < trs.Count; j++)
                {
                    Transform tr = trs[j];
                    if (tr == null) continue;
                    double mult = (mults != null && j < mults.Count) ? mults[j] : 1.0;
                    double up = Vector3d.Dot(-(Vector3d)tr.forward, worldUp);
                    if (up > 0.0) weightedUp += up * mult;
                    totalMult += mult;
                }
                if (totalMult > 1e-9)
                    sum += thrust * (weightedUp / totalMult);
            }
            return sum;
        }

        
private int CountOperational(FlightDirectorEngineRole role, bool requireIgnited, bool requireOperational)
        {
            int n = 0;
            for (int i = 0; i < engineList.Count; i++)
            {
                FlightDirectorEngine fe = engineList[i];
                if (fe.engine == null || EffectiveRole(fe) != role) continue;
                if (requireIgnited && !fe.engine.EngineIgnited) continue;
                if (requireOperational && !fe.engine.isOperational) continue;
                n++;
            }
            return n;
        }

        
private static double Fraction01(double value)
        {
            if (value < 0.0) return 0.0;
            if (value > 1.0) return 1.0;
            return value;
        }

        
private List<Part> GetPartsList()
        {
            if (HighLogic.LoadedSceneIsEditor)
            {
                EditorLogic ed = EditorLogic.fetch;
                if (ed == null || ed.ship == null || ed.ship.parts == null) return null;
                return ed.ship.parts;
            }
            return Vessel != null ? Vessel.parts : null;
        }

        
private bool IsEditorScene()
        {
            return HighLogic.LoadedSceneIsEditor && EditorLogic.fetch != null && EditorLogic.fetch.ship != null;
        }

        
private void ScanEngines(bool forceSuggestions)
        {
            List<Part> parts = GetPartsList();
            if (parts == null)
            {
                engineList = new List<FlightDirectorEngine>();
                return;
            }

            Vector3d worldUp = HighLogic.LoadedSceneIsFlight ? GetWorldUp() : Vector3d.up;
            Transform vt = null;
            if (HighLogic.LoadedSceneIsFlight && Vessel != null)
            {
                vt = Vessel.GetTransform();
            }
            else
            {
                // Editor: use the root part reference axes like Vessel.GetTransform() in flight;
                // editor world Y is up, so a level SPH craft has nose horizontal and a VAB
                // rocket vertical, matching launchpad/runway classification.
                for (int pi = 0; pi < parts.Count; pi++)
                {
                    Part rp = parts[pi];
                    if (rp != null && rp.parent == null) { vt = rp.transform; break; }
                }
                if (vt == null && parts.Count > 0 && parts[0] != null) vt = parts[0].transform;
            }
            Vector3 nose = vt != null ? vt.up : Vector3.up;
            List<FlightDirectorEngine> fresh = new List<FlightDirectorEngine>();

            for (int pi = 0; pi < parts.Count; pi++)
            {
                Part p = parts[pi];
                if (p == null || p.Modules == null) continue;
                for (int mi = 0; mi < p.Modules.Count; mi++)
                {
                    ModuleEngines me = p.Modules[mi] as ModuleEngines;
                    if (me == null || me.thrustTransforms == null || me.thrustTransforms.Count == 0) continue;

                    Vector3d dirSum = Vector3d.zero;
                    List<Transform> trs = me.thrustTransforms;
                    List<float> mults = me.thrustTransformMultipliers;
                    int count = 0;
                    for (int j = 0; j < trs.Count; j++)
                    {
                        Transform tr = trs[j];
                        if (tr == null) continue;
                        double mult = (mults != null && j < mults.Count) ? mults[j] : 1.0;
                        dirSum += (-(Vector3d)tr.forward) * mult;
                        count++;
                    }
                    if (count == 0) continue;
                    Vector3d dir = dirSum.normalized;

                    double dotUp = Vector3d.Dot(dir, worldUp);
                    double dotNose = Vector3d.Dot(dir, (Vector3d)nose);
                    FlightDirectorEngineRole suggested;
                    if (dotUp > 0.55) suggested = FlightDirectorEngineRole.Lift;
                    else if (dotNose > 0.55) suggested = FlightDirectorEngineRole.Cruise;
                    else suggested = FlightDirectorEngineRole.Manual;

                    uint pid = p.persistentId;
                    if (forceSuggestions || !suggestedRoles.ContainsKey(pid))
                        suggestedRoles[pid] = suggested;

                    FlightDirectorEngine fe = new FlightDirectorEngine();
                    fe.part = p;
                    fe.engine = me;
                    for (int gi = 0; gi < p.Modules.Count; gi++)
                    {
                        fe.gimbal = p.Modules[gi] as ModuleGimbal;
                        if (fe.gimbal != null) break;
                    }
                    fe.moduleIndex = mi;
                    fe.title = p.partInfo != null && !string.IsNullOrEmpty(p.partInfo.title) ? p.partInfo.title : p.name;
                    fe.suggestedRole = suggestedRoles[pid];
                    fe.maxThrustKN = me.maxThrust;
                    fe.effectiveMaxThrustKN = me.maxThrust;
                    for (int oi = 0; oi < engineList.Count; oi++)
                    {
                        FlightDirectorEngine oldFe = engineList[oi];
                        if (oldFe != null && oldFe.engine == me)
                        {
                            fe.observedThrustRatio = oldFe.observedThrustRatio;
                            fe.effectiveMaxThrustKN = me.maxThrust * oldFe.observedThrustRatio;
                            break;
                        }
                    }
                    fresh.Add(fe);
                }
            }
            engineList = fresh;
            v2CraftDirty = true;
            ScanRotors(parts, worldUp);
        }


        
private FlightDirectorEngineRole EffectiveRole(FlightDirectorEngine fe)
        {
            if (fe == null || fe.part == null) return FlightDirectorEngineRole.Manual;
            uint pid = fe.part.persistentId;
            FlightDirectorEngineRole ov;
            if (roleOverrides.TryGetValue(pid, out ov) && ov != FlightDirectorEngineRole.Auto)
                return ov;
            return fe.suggestedRole;
        }

        
private int CountRole(FlightDirectorEngineRole role)
        {
            int n = 0;
            for (int i = 0; i < engineList.Count; i++)
                if (EffectiveRole(engineList[i]) == role) n++;
            return n;
        }

        
private bool HasWings()
        {
            List<Part> parts = GetPartsList();
            if (parts == null) return false;
            for (int pi = 0; pi < parts.Count; pi++)
            {
                Part p = parts[pi];
                if (p == null || p.Modules == null) continue;
                for (int mi = 0; mi < p.Modules.Count; mi++)
                {
                    PartModule pm = p.Modules[mi];
                    if (pm is ModuleLiftingSurface || pm is ModuleControlSurface)
                        return true;
                }
            }
            return false;
        }

        
private FlightDirectorClass GetEffectiveClass()
        {
            if (ClassOverride != FlightDirectorClass.Auto)
                return ClassOverride;
            bool wings = HasWings();
            bool lift = CountRole(FlightDirectorEngineRole.Lift) > 0;
            if (wings) return lift ? FlightDirectorClass.SSTO : FlightDirectorClass.Plane;
            return lift ? FlightDirectorClass.VTOL : FlightDirectorClass.Rocket;
        }

        
private bool CanTransition()
        {
            return GetEffectiveClass() == FlightDirectorClass.SSTO
                   && HasWings()
                   && CountRole(FlightDirectorEngineRole.Lift) > 0
                   && CountRole(FlightDirectorEngineRole.Cruise) > 0;
        }

        

    }
}
