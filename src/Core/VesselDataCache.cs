using System;
using System.Collections.Generic;
using UnityEngine;

namespace MuMech.FlightDirector
{
    /// <summary>Immutable per-tick snapshot of the vessel state shared by all services.</summary>
    public readonly struct VesselSnapshot
    {
        public readonly bool Valid;
        public readonly Vector3d CoMD;
        public readonly Vector3d SrfVelocity;
        public readonly Vector3d WorldUp;
        public readonly Vector3d Nose;
        public readonly Vector3d Right;
        public readonly double SrfSpeed;
        public double HorizontalSpeed
        {
            get
            {
                double vUp = Vector3d.Dot(SrfVelocity, WorldUp);
                return Math.Sqrt(Math.Max(0.0, SrfVelocity.sqrMagnitude - vUp * vUp));
            }
        }
        public double VerticalSpeed => Vector3d.Dot(SrfVelocity, WorldUp);
        public readonly double AslM;
        public readonly double AglM;
        public readonly double MassT;
        public readonly double GravityMS2;
        public readonly double AtmDensity;
        public readonly double DynamicPressureKPa;
        public readonly Transform VesselTransform;

        public VesselSnapshot(bool valid, Vector3d coMD, Vector3d srfVelocity, Vector3d worldUp,
            Vector3d nose, Vector3d right, double srfSpeed, double aslM, double aglM,
            double massT, double gravityMS2, double atmDensity, double dynamicPressureKPa,
            Transform vesselTransform)
        {
            Valid = valid;
            CoMD = coMD;
            SrfVelocity = srfVelocity;
            WorldUp = worldUp;
            Nose = nose;
            Right = right;
            SrfSpeed = srfSpeed;
            AslM = aslM;
            AglM = aglM;
            MassT = massT;
            GravityMS2 = gravityMS2;
            AtmDensity = atmDensity;
            DynamicPressureKPa = dynamicPressureKPa;
            VesselTransform = vesselTransform;
        }

        public static VesselSnapshot Invalid => new VesselSnapshot(
            false, Vector3d.zero, Vector3d.zero, Vector3d.up, Vector3d.forward, Vector3d.right,
            0.0, 0.0, 0.0, 0.0, 9.81, 0.0, 0.0, null);
    }

    /// <summary>
    /// Sensors-phase service: one authoritative per-tick snapshot of the vessel and the
    /// engine list. The host supplies the engine collector until the v2 scanner replaces
    /// the v1 ScanEngines walk; consumers must read only this snapshot, never the scene.
    /// </summary>
    public sealed class VesselDataCache : IFlightDirectorService
    {
        private readonly List<EngineInfo> engines = new List<EngineInfo>(8);

        public FlightDirectorDomain Domain => FlightDirectorDomain.Shared;
        public string ServiceId => "core.vessel-cache";
        public ServicePhase Phase => ServicePhase.Sensors;
        public ServiceCadence Cadence => ServiceCadence.Fixed;

        /// <summary>Host-provided engine collector (transitional until the v2 scanner lands).</summary>
        public Action<List<EngineInfo>> CollectEngines;

        public VesselSnapshot Vessel { get; private set; } = VesselSnapshot.Invalid;
        public IReadOnlyList<EngineInfo> Engines => engines;

        public void Tick(in FrameContext frame)
        {
            Vessel v = frame.Vessel;
            if (v == null || v.parts == null || v.parts.Count == 0)
            {
                Vessel = VesselSnapshot.Invalid;
                engines.Clear();
                return;
            }
            Transform vt = v.GetTransform();
            Vector3d up = vt != null ? (Vector3d)vt.up : Vector3d.up;
            Vector3d nose = vt != null ? (Vector3d)vt.up : Vector3d.forward;
            Vector3d right = vt != null ? (Vector3d)vt.right : Vector3d.right;
            Vector3d sv = (Vector3d)v.srf_velocity;
            double asl = v.mainBody != null ? v.mainBody.GetAltitude(v.CoMD) : v.altitude;
            double agl = v.radarAltitude;
            double g = v.mainBody != null ? FlightGlobals.getGeeForceAtPosition(v.CoMD).magnitude : 9.81;
            Vessel = new VesselSnapshot(
                true,
                (Vector3d)v.CoMD,
                sv,
                up,
                nose,
                right,
                v.srfSpeed,
                asl,
                agl,
                v.totalMass * 0.001,
                g,
                v.atmDensity,
                v.dynamicPressurekPa,
                vt);
            engines.Clear();
            if (CollectEngines != null) CollectEngines(engines);
        }
    }
}
