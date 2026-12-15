using System;
using System.Collections.Generic;

namespace Engam.Sim
{
    public enum SensorKind
    {
        Tachometer,     // rpm
        TorqueMeter,    // Nm through the shaft
        Thermocouple,   // degC
        Accelerometer,  // g (vibration amplitude)
        StrainGauge,    // MPa equivalent stress at the shaft surface
        Ammeter,        // A into the motor
        Voltmeter,      // V at the motor terminals
    }

    /// <summary>Where a sensor is bolted on. If that part flies off, the sensor goes with it.</summary>
    public enum SensorMount { Supply, Motor, Shaft, Wheel, MotorJoint, WheelJoint }

    [Serializable]
    public sealed class SensorConfig
    {
        public string Name = "Sensor";
        public SensorKind Kind = SensorKind.Tachometer;
        public SensorMount Mount = SensorMount.Motor;
        public float SampleRateHz = 50f;
        /// <summary>Gaussian noise, in the sensor's own units.</summary>
        public float Noise = 0f;
        /// <summary>Readings clip at +/- this value and are flagged as saturated.</summary>
        public float Range = 1e9f;

        public static List<SensorConfig> DefaultSet()
        {
            return new List<SensorConfig>
            {
                new SensorConfig { Name = "Supply V",     Kind = SensorKind.Voltmeter,     Mount = SensorMount.Supply,     SampleRateHz = 50,  Noise = 0.2f, Range = 1000 },
                new SensorConfig { Name = "Motor A",      Kind = SensorKind.Ammeter,       Mount = SensorMount.Supply,     SampleRateHz = 50,  Noise = 0.5f, Range = 5000 },
                new SensorConfig { Name = "Motor rpm",    Kind = SensorKind.Tachometer,    Mount = SensorMount.Motor,      SampleRateHz = 50,  Noise = 2f,   Range = 30000 },
                new SensorConfig { Name = "Wheel rpm",    Kind = SensorKind.Tachometer,    Mount = SensorMount.Wheel,      SampleRateHz = 50,  Noise = 2f,   Range = 30000 },
                new SensorConfig { Name = "Shaft Nm",     Kind = SensorKind.TorqueMeter,   Mount = SensorMount.Shaft,      SampleRateHz = 100, Noise = 1f,   Range = 5000 },
                new SensorConfig { Name = "Shaft MPa",    Kind = SensorKind.StrainGauge,   Mount = SensorMount.Shaft,      SampleRateHz = 100, Noise = 0.5f, Range = 2000 },
                new SensorConfig { Name = "Motor C",      Kind = SensorKind.Thermocouple,  Mount = SensorMount.Motor,      SampleRateHz = 10,  Noise = 0.3f, Range = 1200 },
                new SensorConfig { Name = "Wheel hub C",  Kind = SensorKind.Thermocouple,  Mount = SensorMount.WheelJoint, SampleRateHz = 10,  Noise = 0.3f, Range = 1200 },
                new SensorConfig { Name = "Bearing g",    Kind = SensorKind.Accelerometer, Mount = SensorMount.Motor,      SampleRateHz = 100, Noise = 0.02f, Range = 50 },
            };
        }

        public string Unit
        {
            get
            {
                switch (Kind)
                {
                    case SensorKind.Tachometer: return "rpm";
                    case SensorKind.TorqueMeter: return "Nm";
                    case SensorKind.Thermocouple: return "C";
                    case SensorKind.Accelerometer: return "g";
                    case SensorKind.StrainGauge: return "MPa";
                    case SensorKind.Ammeter: return "A";
                    case SensorKind.Voltmeter: return "V";
                    default: return "";
                }
            }
        }
    }

    /// <summary>A live sensor. It only knows what its own measurement tells it, with noise, limited range and a sample rate.</summary>
    public sealed class Sensor
    {
        public readonly SensorConfig Config;
        public float LastValue;
        public bool Saturated;
        /// <summary>No signal: the part it was mounted on is gone.</summary>
        public bool Dead;
        public int SampleCount;

        double _nextSampleTime;

        public Sensor(SensorConfig config)
        {
            Config = config;
        }

        public string Name { get { return Config.Name; } }

        internal bool Due(double time)
        {
            if (time + 1e-9 < _nextSampleTime) return false;
            _nextSampleTime = time + 1.0 / Math.Max(0.1, Config.SampleRateHz);
            return true;
        }

        internal void Record(float trueValue, DeterministicRandom rng)
        {
            if (Dead)
            {
                LastValue = float.NaN;
                Saturated = false;
                return;
            }
            float v = trueValue + Config.Noise * rng.NextGaussian();
            Saturated = Math.Abs(v) >= Config.Range;
            if (Saturated) v = Math.Sign(v) * Config.Range;
            LastValue = v;
            SampleCount++;
        }
    }

    /// <summary>Small, fast, reproducible PRNG (xorshift). Same seed gives the same run on every machine.</summary>
    public sealed class DeterministicRandom
    {
        uint _state;
        bool _hasSpare;
        float _spare;

        public DeterministicRandom(int seed)
        {
            _state = (uint)seed;
            if (_state == 0) _state = 0x9E3779B9u;
        }

        public uint NextUInt()
        {
            uint x = _state;
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            _state = x;
            return x;
        }

        /// <summary>Uniform in [0, 1).</summary>
        public float NextFloat() { return (NextUInt() >> 8) * (1f / 16777216f); }

        public float Range(float min, float max) { return min + (max - min) * NextFloat(); }

        public float NextGaussian()
        {
            if (_hasSpare) { _hasSpare = false; return _spare; }
            float u, v, s;
            do
            {
                u = NextFloat() * 2f - 1f;
                v = NextFloat() * 2f - 1f;
                s = u * u + v * v;
            } while (s >= 1f || s == 0f);
            float m = (float)Math.Sqrt(-2.0 * Math.Log(s) / s);
            _spare = v * m;
            _hasSpare = true;
            return u * m;
        }
    }
}
