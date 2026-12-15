using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;

namespace Engam.Sim
{
    public enum EventSeverity { Info, Warning, Failure }

    /// <summary>
    /// Something that happened. Observable events are what a person standing next to the rig would notice
    /// (a bang, smoke, the wheel leaving). Hidden events are the simulation's ground truth (fatigue at 80%,
    /// bolt preload dropping) and are only shown in debug mode: in the game you find those out from your sensors.
    /// </summary>
    public struct SimEvent
    {
        public double Time;
        public EventSeverity Severity;
        public string Source;
        public string Message;
        public bool Observable;

        public override string ToString()
        {
            return string.Format(CultureInfo.InvariantCulture, "t={0,8:0.000}s  {1,-8} {2,-12} {3}{4}",
                Time, Severity, Source, Message, Observable ? "" : "  [hidden]");
        }
    }

    public struct Sample
    {
        public double Time;
        public float Value;
        public bool Saturated;
    }

    /// <summary>The flight recorder: every sensor sample and every event, exportable to CSV for the post-mortem.</summary>
    public sealed class DataLog
    {
        public readonly List<SimEvent> Events = new List<SimEvent>();
        readonly Dictionary<string, List<Sample>> _channels = new Dictionary<string, List<Sample>>();
        readonly Dictionary<string, string> _units = new Dictionary<string, string>();
        readonly List<string> _channelOrder = new List<string>();

        /// <summary>Oldest samples are dropped past this many per channel (100 Hz for ~33 minutes).</summary>
        public int MaxSamplesPerChannel = 200000;

        public IReadOnlyList<string> Channels { get { return _channelOrder; } }

        public void AddChannel(string name, string unit)
        {
            if (_channels.ContainsKey(name)) return;
            _channels[name] = new List<Sample>();
            _units[name] = unit;
            _channelOrder.Add(name);
        }

        public void Add(string channel, double time, float value, bool saturated)
        {
            List<Sample> list;
            if (!_channels.TryGetValue(channel, out list)) return;
            if (list.Count >= MaxSamplesPerChannel) list.RemoveRange(0, MaxSamplesPerChannel / 10);
            list.Add(new Sample { Time = time, Value = value, Saturated = saturated });
        }

        public IReadOnlyList<Sample> Get(string channel)
        {
            List<Sample> list;
            return _channels.TryGetValue(channel, out list) ? list : (IReadOnlyList<Sample>)Array.Empty<Sample>();
        }

        public string UnitOf(string channel)
        {
            string u;
            return _units.TryGetValue(channel, out u) ? u : "";
        }

        public void AddEvent(double time, EventSeverity severity, string source, string message, bool observable)
        {
            Events.Add(new SimEvent { Time = time, Severity = severity, Source = source, Message = message, Observable = observable });
        }

        /// <summary>Writes samples.csv (long format: time, channel, value, unit, saturated) and events.csv into a folder.</summary>
        public void ExportCsv(string folder, bool includeHiddenEvents)
        {
            Directory.CreateDirectory(folder);
            var ci = CultureInfo.InvariantCulture;

            var sb = new StringBuilder();
            sb.AppendLine("time_s,channel,value,unit,saturated");
            foreach (var name in _channelOrder)
            {
                string unit = _units[name];
                foreach (var s in _channels[name])
                {
                    sb.Append(s.Time.ToString("0.0000", ci)).Append(',')
                      .Append(Csv(name)).Append(',')
                      .Append(float.IsNaN(s.Value) ? "" : s.Value.ToString("0.###", ci)).Append(',')
                      .Append(unit).Append(',')
                      .Append(s.Saturated ? "1" : "0").AppendLine();
                }
            }
            File.WriteAllText(Path.Combine(folder, "samples.csv"), sb.ToString());

            sb.Length = 0;
            sb.AppendLine("time_s,severity,source,message,observable");
            foreach (var e in Events)
            {
                if (!e.Observable && !includeHiddenEvents) continue;
                sb.Append(e.Time.ToString("0.0000", ci)).Append(',')
                  .Append(e.Severity).Append(',')
                  .Append(Csv(e.Source)).Append(',')
                  .Append(Csv(e.Message)).Append(',')
                  .Append(e.Observable ? "1" : "0").AppendLine();
            }
            File.WriteAllText(Path.Combine(folder, "events.csv"), sb.ToString());
        }

        static string Csv(string s)
        {
            if (s.IndexOfAny(new[] { ',', '"', '\n' }) < 0) return s;
            return "\"" + s.Replace("\"", "\"\"") + "\"";
        }
    }
}
