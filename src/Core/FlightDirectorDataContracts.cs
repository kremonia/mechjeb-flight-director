using UnityEngine;

namespace MuMech.FlightDirector
{
    public enum EngineRole
    {
        Auto = 0,
        Lift = 1,
        Cruise = 2,
        Manual = 3
    }

    /// <summary>
    /// One engine entry from the shared VesselDataCache. DefaultThrustDirWorld is the
    /// gimbal-neutral thrust direction (TCA-style static balance), not the live gimbal pose.
    /// </summary>
    public readonly struct EngineInfo
    {
        public readonly Part Part;
        public readonly ModuleEngines Engine;
        public readonly int ModuleIndex;
        public readonly uint PersistentId;
        public readonly string Title;
        public readonly double MaxThrustKN;
        public readonly Vector3d PositionWorld;
        public readonly Vector3d DefaultThrustDirWorld;
        public readonly EngineRole Role;

        public EngineInfo(
            Part part,
            ModuleEngines engine,
            int moduleIndex,
            uint persistentId,
            string title,
            double maxThrustKN,
            Vector3d positionWorld,
            Vector3d defaultThrustDirWorld,
            EngineRole role)
        {
            Part = part;
            Engine = engine;
            ModuleIndex = moduleIndex;
            PersistentId = persistentId;
            Title = title ?? string.Empty;
            MaxThrustKN = maxThrustKN;
            PositionWorld = positionWorld;
            DefaultThrustDirWorld = defaultThrustDirWorld;
            Role = role;
        }
    }
}
