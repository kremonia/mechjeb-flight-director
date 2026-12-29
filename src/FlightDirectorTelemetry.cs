using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEngine;

namespace MuMech
{
    /// <summary>
    /// CSV telemetry recorder for Flight Director.
    /// Writes per-flight folder under GameData/MechJebFlightDirector/telemetry/:
    ///   state.csv   - vessel/control/QP state at ~25 Hz
    ///   engines.csv - one row per engine per sample (long format)
    ///   rotors.csv  - one row per Breaking Ground rotor per sample (RPM, motor, blades)
    ///   events.csv  - mode changes and messages
    /// </summary>
    public class FlightDirectorTelemetry : IDisposable
    {
        private StreamWriter stateWriter;
        private StreamWriter engineWriter;
        private StreamWriter rotorWriter;
        private StreamWriter eventWriter;
        private List<string> stateColumns;
        private List<string> engineColumns;
        private List<string> rotorColumns;
        private float lastFlushTime;

        public string DirectoryPath { get; private set; }
        public bool IsOpen => stateWriter != null;

        public void EnsureStarted(Vessel vessel)
        {
            if (stateWriter != null || vessel == null) return;
            try
            {
                string root = Path.Combine(KSPUtil.ApplicationRootPath, "GameData", "MechJebFlightDirector", "telemetry");
                string stamp = DateTime.Now.ToString("yyyyMMdd_HHmmss", CultureInfo.InvariantCulture);
                string vesselName = SanitizeFileName(vessel.vesselName);
                DirectoryPath = Path.Combine(root, stamp + "_" + vesselName);
                Directory.CreateDirectory(DirectoryPath);

                stateWriter = new StreamWriter(Path.Combine(DirectoryPath, "state.csv"), false, new UTF8Encoding(false));
                engineWriter = new StreamWriter(Path.Combine(DirectoryPath, "engines.csv"), false, new UTF8Encoding(false));
                rotorWriter = new StreamWriter(Path.Combine(DirectoryPath, "rotors.csv"), false, new UTF8Encoding(false));
                eventWriter = new StreamWriter(Path.Combine(DirectoryPath, "events.csv"), false, new UTF8Encoding(false));
                eventWriter.WriteLine("t_s,ut_s,mode,event,message");
                lastFlushTime = Time.time;
                Debug.Log("[FlightDirector] telemetry started: " + DirectoryPath);
            }
            catch (Exception e)
            {
                Debug.LogError("[FlightDirector] telemetry start failed: " + e);
                Dispose();
            }
        }

        public void WriteEvent(string mode, string evt, string message)
        {
            if (eventWriter == null) return;
            try
            {
                string line = string.Join(",",
                    Format(Time.time, "F3"),
                    Format(Planetarium.GetUniversalTime(), "F3"),
                    Csv(mode),
                    Csv(evt),
                    Csv(message));
                eventWriter.WriteLine(line);
                eventWriter.Flush();
            }
            catch (Exception e)
            {
                Debug.LogError("[FlightDirector] telemetry event write failed: " + e);
            }
        }

        public void WriteSample(List<KeyValuePair<string, string>> state, List<List<KeyValuePair<string, string>>> engines)
        {
            WriteSample(state, engines, null);
        }

        public void WriteSample(List<KeyValuePair<string, string>> state, List<List<KeyValuePair<string, string>>> engines,
            List<List<KeyValuePair<string, string>>> rotors)
        {
            if (stateWriter == null) return;
            try
            {
                if (stateColumns == null)
                {
                    stateColumns = new List<string>();
                    for (int i = 0; i < state.Count; i++)
                        stateColumns.Add(state[i].Key);
                    stateWriter.WriteLine(string.Join(",", stateColumns.ToArray()));
                }
                WriteRow(stateWriter, state);

                if (engines != null && engines.Count > 0)
                {
                    if (engineColumns == null)
                    {
                        engineColumns = new List<string>();
                        for (int i = 0; i < engines[0].Count; i++)
                            engineColumns.Add(engines[0][i].Key);
                        engineWriter.WriteLine(string.Join(",", engineColumns.ToArray()));
                    }
                    for (int r = 0; r < engines.Count; r++)
                        WriteRow(engineWriter, engines[r]);
                }

                if (rotors != null && rotors.Count > 0)
                {
                    if (rotorColumns == null)
                    {
                        rotorColumns = new List<string>();
                        for (int i = 0; i < rotors[0].Count; i++)
                            rotorColumns.Add(rotors[0][i].Key);
                        rotorWriter.WriteLine(string.Join(",", rotorColumns.ToArray()));
                    }
                    for (int r = 0; r < rotors.Count; r++)
                        WriteRow(rotorWriter, rotors[r]);
                }

                if (Time.time - lastFlushTime > 1f)
                {
                    Flush();
                    lastFlushTime = Time.time;
                }
            }
            catch (Exception e)
            {
                Debug.LogError("[FlightDirector] telemetry sample write failed: " + e);
                Dispose();
            }
        }

        private static void WriteRow(StreamWriter writer, List<KeyValuePair<string, string>> row)
        {
            for (int i = 0; i < row.Count; i++)
            {
                if (i > 0) writer.Write(',');
                writer.Write(Csv(row[i].Value));
            }
            writer.WriteLine();
        }

        public void Flush()
        {
            try
            {
                if (stateWriter != null) stateWriter.Flush();
                if (engineWriter != null) engineWriter.Flush();
                if (rotorWriter != null) rotorWriter.Flush();
                if (eventWriter != null) eventWriter.Flush();
            }
            catch (Exception) { }
        }

        public void Dispose()
        {
            try
            {
                if (stateWriter != null) { stateWriter.Flush(); stateWriter.Dispose(); }
                if (engineWriter != null) { engineWriter.Flush(); engineWriter.Dispose(); }
                if (rotorWriter != null) { rotorWriter.Flush(); rotorWriter.Dispose(); }
                if (eventWriter != null) { eventWriter.Flush(); eventWriter.Dispose(); }
            }
            catch (Exception) { }
            stateWriter = null;
            engineWriter = null;
            rotorWriter = null;
            eventWriter = null;
            stateColumns = null;
            engineColumns = null;
            rotorColumns = null;
        }

        private static readonly char[] CsvSpecials = new[] { ',', '"', '\r', '\n' };

        private static string Csv(string value)
        {
            if (string.IsNullOrEmpty(value)) return "";
            if (value.IndexOfAny(CsvSpecials) < 0) return value;
            return "\"" + value.Replace("\"", "\"\"") + "\"";
        }

        private static string Format(double value, string format)
        {
            if (double.IsNaN(value) || double.IsInfinity(value)) return "";
            return value.ToString(format, CultureInfo.InvariantCulture);
        }

        private static string SanitizeFileName(string name)
        {
            if (string.IsNullOrEmpty(name)) return "vessel";
            char[] invalid = Path.GetInvalidFileNameChars();
            var sb = new StringBuilder(name.Length);
            for (int i = 0; i < name.Length; i++)
            {
                char c = name[i];
                bool bad = c < 32;
                for (int j = 0; j < invalid.Length && !bad; j++)
                    if (c == invalid[j]) bad = true;
                sb.Append(bad ? '_' : c);
            }
            string result = sb.ToString().Trim();
            return result.Length == 0 ? "vessel" : result;
        }
    }
}
