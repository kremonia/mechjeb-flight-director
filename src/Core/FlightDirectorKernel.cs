using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace MuMech.FlightDirector
{
    /// <summary>
    /// Single scheduler for both domains. Services never own MonoBehaviours or timers:
    /// the kernel invokes them in deterministic phase order and applies cadence from the
    /// shared FrameContext clock. Exceptions are isolated per service.
    /// </summary>
    public sealed class FlightDirectorKernel
    {
        private sealed class ServiceSlot
        {
            public IFlightDirectorService Service;
            public double LastRunTime = double.NegativeInfinity;
            public int LastCraftRevision = -1;
            public long TickCount;
        }

        private const int PhaseCount = 5;
        private readonly List<ServiceSlot>[] buckets = new List<ServiceSlot>[PhaseCount];
        private readonly List<IFlightDirectorService> registered = new List<IFlightDirectorService>();

        public int CraftRevision { get; private set; }
        public long TickCount { get; private set; }
        public long ErrorCount { get; private set; }
        public int LastTickMicroseconds { get; private set; }
        public string LastErrorServiceId { get; private set; } = string.Empty;
        public Exception LastError { get; private set; }

        public FlightDirectorKernel()
        {
            for (int i = 0; i < PhaseCount; i++)
                buckets[i] = new List<ServiceSlot>(4);
        }

        public int ServiceCount => registered.Count;

        public bool Register(IFlightDirectorService service)
        {
            if (service == null) throw new ArgumentNullException(nameof(service));
            if (string.IsNullOrEmpty(service.ServiceId)) throw new ArgumentException("ServiceId is required", nameof(service));

            for (int i = 0; i < registered.Count; i++)
            {
                if (ReferenceEquals(registered[i], service) ||
                    string.Equals(registered[i].ServiceId, service.ServiceId, StringComparison.Ordinal))
                    return false;
            }

            var slot = new ServiceSlot { Service = service };
            buckets[(int)service.Phase].Add(slot);
            registered.Add(service);
            return true;
        }

        public bool Unregister(IFlightDirectorService service)
        {
            if (service == null) return false;
            for (int p = 0; p < PhaseCount; p++)
            {
                List<ServiceSlot> bucket = buckets[p];
                for (int i = 0; i < bucket.Count; i++)
                {
                    if (ReferenceEquals(bucket[i].Service, service))
                    {
                        bucket.RemoveAt(i);
                        registered.Remove(service);
                        return true;
                    }
                }
            }
            return false;
        }

        /// <summary>Call from the host when the craft/vessel part list really changed.</summary>
        public void MarkCraftDirty()
        {
            CraftRevision = unchecked(CraftRevision + 1);
        }

        public void Tick(in FrameContext frame)
        {
            long startTicks = Stopwatch.GetTimestamp();
            long frequency = Stopwatch.Frequency;
            TickCount++;

            for (int phase = 0; phase < PhaseCount; phase++)
            {
                List<ServiceSlot> bucket = buckets[phase];
                for (int i = 0; i < bucket.Count; i++)
                {
                    ServiceSlot slot = bucket[i];
                    IFlightDirectorService service = slot.Service;
                    if (!IsDue(service, slot, in frame)) continue;

                    slot.LastRunTime = frame.FixedTime;
                    slot.LastCraftRevision = frame.CraftRevision;
                    slot.TickCount++;
                    try
                    {
                        service.Tick(in frame);
                    }
                    catch (Exception e)
                    {
                        ErrorCount++;
                        LastErrorServiceId = service.ServiceId;
                        LastError = e;
                    }
                }
            }

            long elapsedTicks = Stopwatch.GetTimestamp() - startTicks;
            LastTickMicroseconds = (int)Math.Min(int.MaxValue, elapsedTicks * 1000000L / frequency);
        }

        private bool IsDue(IFlightDirectorService service, ServiceSlot slot, in FrameContext frame)
        {
            switch (service.Cadence)
            {
                case ServiceCadence.Fixed:
                    return true;
                case ServiceCadence.Fast10Hz:
                    return frame.FixedTime - slot.LastRunTime >= 0.1 - 1e-6;
                case ServiceCadence.Medium5Hz:
                    return frame.FixedTime - slot.LastRunTime >= 0.2 - 1e-6;
                case ServiceCadence.Slow2Hz:
                    return frame.FixedTime - slot.LastRunTime >= 0.5 - 1e-6;
                case ServiceCadence.EditorDirty:
                    return frame.Scene == FlightDirectorScene.Editor &&
                           slot.LastCraftRevision != frame.CraftRevision;
                case ServiceCadence.OnDemand:
                default:
                    return false;
            }
        }
    }
}
