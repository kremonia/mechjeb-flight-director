using UnityEngine;

namespace MuMech.FlightDirector
{
    /// <summary>
    /// Cached construction-domain snapshot. One owner service produces it on CraftRevision
    /// changes; editor UI and flight Diagnostics only read it.
    /// </summary>
    public readonly struct ConstructionSnapshot
    {
        public readonly bool Valid;
        public readonly int CraftRevision;
        public readonly int PartCount;
        public readonly double WetMassT;
        public readonly double DryMassT;
        public readonly Vector3d CenterOfMassWorld;
        public readonly Vector3d CenterOfDragWorld;
        public readonly bool HasCenterOfDrag;
        public readonly double LiftMaxThrustKN;
        public readonly double CruiseMaxThrustKN;
        public readonly Vector3d LiftForceWorldKN;
        public readonly Vector3d LiftTorqueWorldKNm;
        public readonly Vector3d CruiseForceWorldKN;
        public readonly Vector3d CruiseTorqueWorldKNm;
        public readonly double LiftTwr;
        public readonly double RcsThrustKN;
        public readonly double TotalDeltaVMS;
        public readonly double StageTwr;

        public ConstructionSnapshot(
            bool valid,
            int craftRevision,
            int partCount,
            double wetMassT,
            double dryMassT,
            Vector3d centerOfMassWorld,
            Vector3d centerOfDragWorld,
            bool hasCenterOfDrag,
            double liftMaxThrustKN,
            double cruiseMaxThrustKN,
            Vector3d liftForceWorldKN,
            Vector3d liftTorqueWorldKNm,
            Vector3d cruiseForceWorldKN,
            Vector3d cruiseTorqueWorldKNm,
            double liftTwr,
            double rcsThrustKN,
            double totalDeltaVMS,
            double stageTwr)
        {
            Valid = valid;
            CraftRevision = craftRevision;
            PartCount = partCount;
            WetMassT = wetMassT;
            DryMassT = dryMassT;
            CenterOfMassWorld = centerOfMassWorld;
            CenterOfDragWorld = centerOfDragWorld;
            HasCenterOfDrag = hasCenterOfDrag;
            LiftMaxThrustKN = liftMaxThrustKN;
            CruiseMaxThrustKN = cruiseMaxThrustKN;
            LiftForceWorldKN = liftForceWorldKN;
            LiftTorqueWorldKNm = liftTorqueWorldKNm;
            CruiseForceWorldKN = cruiseForceWorldKN;
            CruiseTorqueWorldKNm = cruiseTorqueWorldKNm;
            LiftTwr = liftTwr;
            RcsThrustKN = rcsThrustKN;
            TotalDeltaVMS = totalDeltaVMS;
            StageTwr = stageTwr;
        }
    }
}
