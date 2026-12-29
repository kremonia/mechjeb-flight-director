using System.Collections.Generic;
using UnityEngine;

namespace MuMech.FlightDirector
{
    [System.Flags]
    public enum FlightDirectorDomain
    {
        None = 0,
        Control = 1,
        Construction = 2,
        Shared = Control | Construction
    }

    public enum FlightDirectorScene
    {
        Flight = 0,
        Editor = 1
    }

    public enum ServicePhase
    {
        Sensors = 0,
        Planning = 1,
        Control = 2,
        Construction = 3,
        Telemetry = 4
    }

    public enum ServiceCadence
    {
        Fixed = 0,
        Fast10Hz = 1,
        Medium5Hz = 2,
        Slow2Hz = 3,
        EditorDirty = 4,
        OnDemand = 5
    }

    public enum ControlAuthority
    {
        Off = 0,
        FlightDirector = 1,
        MechJebDocking = 2,
        MechJebManeuver = 3,
        Manual = 4
    }

    public enum TargetKind
    {
        None = 0,
        StockWaypoint = 1,
        FinePrintWaypoint = 2,
        Vessel = 3,
        Flag = 4,
        PredictedImpact = 5,
        OrbitMarker = 6,
        ManualCoordinate = 7
    }

    public enum TrajectoryFreshness
    {
        Unavailable = 0,
        Warmup = 1,
        Fresh = 2,
        Stale = 3
    }

    public enum RouteArrivalMode
    {
        FlyThrough = 0,
        HoverArrival = 1
    }

    /// <summary>
    /// Immutable view of one simulation step. All services receive the same context;
    /// none of them queries a second clock or scans the scene on its own.
    /// </summary>
    public readonly struct FrameContext
    {
        public readonly FlightDirectorScene Scene;
        public readonly double FixedTime;
        public readonly double DeltaTime;
        public readonly double UniversalTime;
        public readonly int Frame;
        public readonly int CraftRevision;
        public readonly Vessel Vessel;
        public readonly IReadOnlyList<Part> Parts;

        public FrameContext(
            FlightDirectorScene scene,
            double fixedTime,
            double deltaTime,
            double universalTime,
            int frame,
            int craftRevision,
            Vessel vessel,
            IReadOnlyList<Part> parts)
        {
            Scene = scene;
            FixedTime = fixedTime;
            DeltaTime = deltaTime;
            UniversalTime = universalTime;
            Frame = frame;
            CraftRevision = craftRevision;
            Vessel = vessel;
            Parts = parts;
        }
    }

    public interface IFlightDirectorService
    {
        FlightDirectorDomain Domain { get; }
        string ServiceId { get; }
        ServicePhase Phase { get; }
        ServiceCadence Cadence { get; }
        void Tick(in FrameContext frame);
    }

    /// <summary>Stable reference to any navigation target owned by FD or stock KSP.</summary>
    public readonly struct TargetRef
    {
        public readonly TargetKind Kind;
        public readonly string Id;
        public readonly int BodyIndex;
        public readonly double LatitudeDeg;
        public readonly double LongitudeDeg;
        public readonly double AltitudeAslM;

        public TargetRef(TargetKind kind, string id, int bodyIndex, double latitudeDeg, double longitudeDeg, double altitudeAslM)
        {
            Kind = kind;
            Id = id;
            BodyIndex = bodyIndex;
            LatitudeDeg = latitudeDeg;
            LongitudeDeg = longitudeDeg;
            AltitudeAslM = altitudeAslM;
        }

        public static TargetRef None => new TargetRef(TargetKind.None, string.Empty, 0, 0.0, 0.0, 0.0);
        public bool IsNone => Kind == TargetKind.None;
        public bool HasCoordinates => Kind == TargetKind.StockWaypoint || Kind == TargetKind.FinePrintWaypoint ||
                                      Kind == TargetKind.PredictedImpact || Kind == TargetKind.ManualCoordinate;
    }

    public readonly struct NavigationTargetSnapshot
    {
        public readonly TargetRef Target;
        public readonly bool Valid;
        public readonly int Revision;
        public readonly string Name;
        public readonly Vector3d WorldPosition;
        public readonly double HorizontalDistanceM;
        public readonly double BearingDeg;
        public readonly double AltitudeAslM;

        public NavigationTargetSnapshot(
            TargetRef target,
            bool valid,
            int revision,
            string name,
            Vector3d worldPosition,
            double horizontalDistanceM,
            double bearingDeg,
            double altitudeAslM)
        {
            Target = target;
            Valid = valid;
            Revision = revision;
            Name = name ?? string.Empty;
            WorldPosition = worldPosition;
            HorizontalDistanceM = horizontalDistanceM;
            BearingDeg = bearingDeg;
            AltitudeAslM = altitudeAslM;
        }
    }

    public readonly struct RouteLeg
    {
        public readonly int Index;
        public readonly TargetRef Target;
        public readonly string Name;
        public readonly RouteArrivalMode Arrival;
        public readonly double ArrivalRadiusM;

        public RouteLeg(int index, TargetRef target, string name, RouteArrivalMode arrival, double arrivalRadiusM)
        {
            Index = index;
            Target = target;
            Name = name ?? string.Empty;
            Arrival = arrival;
            ArrivalRadiusM = arrivalRadiusM;
        }
    }

    public readonly struct TrajectorySnapshot
    {
        public readonly bool Available;
        public readonly TrajectoryFreshness Freshness;
        public readonly string ProviderId;
        public readonly int Revision;
        public readonly int BodyIndex;
        public readonly int VesselId;
        public readonly double ImpactUtSeconds;
        public readonly double TimeToImpactS;
        public readonly double ImpactLatitudeDeg;
        public readonly double ImpactLongitudeDeg;
        public readonly double ImpactAltitudeAslM;
        public readonly double ImpactSpeedMS;
        public readonly double ImpactVerticalSpeedMS;
        public readonly Vector3d ImpactVelocityWorld;
        public readonly bool HasCorrectedDirection;
        public readonly Vector3d CorrectedDirectionWorld;

        public TrajectorySnapshot(
            bool available,
            TrajectoryFreshness freshness,
            string providerId,
            int revision,
            int bodyIndex,
            int vesselId,
            double impactUtSeconds,
            double timeToImpactS,
            double impactLatitudeDeg,
            double impactLongitudeDeg,
            double impactAltitudeAslM,
            double impactSpeedMS,
            double impactVerticalSpeedMS,
            Vector3d impactVelocityWorld,
            bool hasCorrectedDirection,
            Vector3d correctedDirectionWorld)
        {
            Available = available;
            Freshness = freshness;
            ProviderId = providerId ?? string.Empty;
            Revision = revision;
            BodyIndex = bodyIndex;
            VesselId = vesselId;
            ImpactUtSeconds = impactUtSeconds;
            TimeToImpactS = timeToImpactS;
            ImpactLatitudeDeg = impactLatitudeDeg;
            ImpactLongitudeDeg = impactLongitudeDeg;
            ImpactAltitudeAslM = impactAltitudeAslM;
            ImpactSpeedMS = impactSpeedMS;
            ImpactVerticalSpeedMS = impactVerticalSpeedMS;
            ImpactVelocityWorld = impactVelocityWorld;
            HasCorrectedDirection = hasCorrectedDirection;
            CorrectedDirectionWorld = correctedDirectionWorld;
        }
    }

    public readonly struct DockingSnapshot
    {
        public readonly bool Available;
        public readonly int Revision;
        public readonly string SourcePortId;
        public readonly string TargetPortId;
        public readonly string SourcePartName;
        public readonly string TargetPartName;
        public readonly double DistanceM;
        public readonly double LateralOffsetM;
        public readonly double VerticalOffsetM;
        public readonly double RollErrorDeg;
        public readonly double PitchErrorDeg;
        public readonly double YawErrorDeg;
        public readonly double ClosureRateMS;
        public readonly double TransverseVelocityMS;

        public DockingSnapshot(
            bool available,
            int revision,
            string sourcePortId,
            string targetPortId,
            string sourcePartName,
            string targetPartName,
            double distanceM,
            double lateralOffsetM,
            double verticalOffsetM,
            double rollErrorDeg,
            double pitchErrorDeg,
            double yawErrorDeg,
            double closureRateMS,
            double transverseVelocityMS)
        {
            Available = available;
            Revision = revision;
            SourcePortId = sourcePortId ?? string.Empty;
            TargetPortId = targetPortId ?? string.Empty;
            SourcePartName = sourcePartName ?? string.Empty;
            TargetPartName = targetPartName ?? string.Empty;
            DistanceM = distanceM;
            LateralOffsetM = lateralOffsetM;
            VerticalOffsetM = verticalOffsetM;
            RollErrorDeg = rollErrorDeg;
            PitchErrorDeg = pitchErrorDeg;
            YawErrorDeg = yawErrorDeg;
            ClosureRateMS = closureRateMS;
            TransverseVelocityMS = transverseVelocityMS;
        }
    }

    public readonly struct ManeuverObjectiveSnapshot
    {
        public readonly bool Available;
        public readonly int Revision;
        public readonly int BodyIndex;
        public readonly double BurnUtSeconds;
        public readonly double SuggestedUtSeconds;
        public readonly Vector3d ExcessVelocityWorld;
        public readonly double ExcessSpeedMS;
        public readonly double ResidualExcessVMS;
        public readonly bool HasEscapePatch;

        public ManeuverObjectiveSnapshot(
            bool available,
            int revision,
            int bodyIndex,
            double burnUtSeconds,
            double suggestedUtSeconds,
            Vector3d excessVelocityWorld,
            double excessSpeedMS,
            double residualExcessVMS,
            bool hasEscapePatch)
        {
            Available = available;
            Revision = revision;
            BodyIndex = bodyIndex;
            BurnUtSeconds = burnUtSeconds;
            SuggestedUtSeconds = suggestedUtSeconds;
            ExcessVelocityWorld = excessVelocityWorld;
            ExcessSpeedMS = excessSpeedMS;
            ResidualExcessVMS = residualExcessVMS;
            HasEscapePatch = hasEscapePatch;
        }
    }

    public interface ITargetSource
    {
        bool TryResolve(in TargetRef target, out NavigationTargetSnapshot snapshot);
    }

    public interface IRouteStore
    {
        int Count { get; }
        int ActiveIndex { get; }
        bool TryGetLeg(int index, out RouteLeg leg);
    }

    public interface ITrajectoryProvider
    {
        string ProviderId { get; }
        bool IsAvailable { get; }
        bool TryGetSnapshot(out TrajectorySnapshot snapshot);
    }

    public interface IDockingAdvisor
    {
        bool IsAvailable { get; }
        bool TryGetSnapshot(out DockingSnapshot snapshot);
    }

    public interface IManeuverObjectiveSource
    {
        bool IsAvailable { get; }
        bool TryGetSnapshot(out ManeuverObjectiveSnapshot snapshot);
    }
}
