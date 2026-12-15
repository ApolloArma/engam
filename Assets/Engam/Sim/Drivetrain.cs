using System;
using System.Collections.Generic;

namespace Engam.Sim
{
    /// <summary>
    /// The whole machine: motor -> joint -> shaft -> joint -> wheel, plus sensors and the flight recorder.
    ///
    /// Model (deliberately simple, all in plain C# with no Unity dependency so it is testable and deterministic):
    ///  * Rotation: two inertias (motor side, wheel side) linked by the shaft as a torsional spring-damper,
    ///    integrated with small fixed sub-steps. When something breaks, the link is removed and pieces coast.
    ///  * Vibration: the wheel's off-centre mass whirls the shaft. Amplitude follows the classic
    ///    single-degree-of-freedom resonance curve around the shaft's critical speed, with a lag so you can
    ///    accelerate through resonance but not sit on it.
    ///  * Stress: torsion + bending at the shaft's critical section, hoop stress in the wheel, loads on each joint.
    ///    Static overload, yielding (permanent bend/twist) and fatigue (Miner's rule) are all tracked.
    ///  * Heat: lumped temperatures for motor, shaft and wheel, with conduction between them, cooling to air,
    ///    and heat from motor current, bearing friction, air drag and slipping joints. Hot metal is weaker.
    /// </summary>
    public sealed class Drivetrain
    {
        public const float Gravity = 9.81f;
        const float FrameMass = 150f;
        const float WindageCoefficient = 0.004f;

        public readonly RigConfig Config;
        public readonly Motor Motor;
        public readonly Shaft Shaft;
        public readonly Wheel Wheel;
        public readonly Joint MotorJoint;
        public readonly Joint WheelJoint;
        public readonly List<Sensor> Sensors = new List<Sensor>();
        public readonly DataLog Log = new DataLog();

        public double Time;
        /// <summary>Voltage the operator asks for.</summary>
        public float SupplyVoltage;
        /// <summary>Kill switch: power off, the machine coasts.</summary>
        public bool PowerCut;
        /// <summary>A brake on the wheel (Nm), like a dynamometer. Use it to load the motor.</summary>
        public float BrakeTorque;

        // Rotating bodies (ground truth)
        public float MotorOmega, MotorAngle;
        /// <summary>The body on the far side of the shaft's elastic twist (shaft end + wheel).</summary>
        public float LoadOmega, LoadAngle;

        // Vibration (ground truth)
        public float WhirlAmplitude;
        public float CriticalSpeed;
        public float TransverseForce;
        public float VibrationG;

        public float MaxSubstep = 1f / 4000f;
        public bool AnyFailure { get; private set; }

        readonly DeterministicRandom _rng;
        readonly float _ambient;
        double _heatMotor, _heatShaft, _heatWheel;
        bool _warnedHot, _warnedShaking, _warnedBent, _warnedWheelYield;
        int _shaftFatigueStage;

        public Drivetrain(RigConfig config)
        {
            Config = config;
            _ambient = config.AmbientTempC;
            _rng = new DeterministicRandom(config.Seed);

            Motor = new Motor(config.Motor, _ambient);
            Shaft = new Shaft(config.Shaft, _ambient);
            Wheel = new Wheel(config.Wheel, Shaft.OuterRadius, _ambient);
            MotorJoint = BuildJoint("Motor joint", config.MotorJoint);
            WheelJoint = BuildJoint("Wheel joint", config.WheelJoint);

            foreach (var sc in config.Sensors)
            {
                var s = new Sensor(sc);
                Sensors.Add(s);
                Log.AddChannel(sc.Name, sc.Unit);
            }

            Log.AddEvent(0, EventSeverity.Info, "Rig", string.Format(
                "Built: shaft {0} {1:0}mm{2}, wheel {3} r={4:0}mm {5:0.0}kg, motor joint {6}, wheel joint {7}. Critical speed ~{8:0} rpm, wheel burst ~{9:0} rpm",
                Shaft.Material.Name, Shaft.OuterDiameter * 1000, Shaft.InnerDiameter > 0 ? string.Format(" tube (bore {0:0}mm)", Shaft.InnerDiameter * 1000) : "",
                Wheel.Material.Name, Wheel.Radius * 1000, Wheel.Mass, config.MotorJoint.Type, config.WheelJoint.Type,
                ToRpm((float)Math.Sqrt(Shaft.BendingStiffness / (Wheel.Mass + 0.5f * Shaft.Mass))), ToRpm(Wheel.BurstSpeed(_ambient))), false);
        }

        Joint BuildJoint(string name, JointConfig c)
        {
            if (c.Type == ConnectionType.Weld)
                return new WeldJoint(name, c, Shaft.Material, Shaft.OuterRadius, _rng, _ambient);
            return new BoltedJoint(name, c, _ambient);
        }

        public static float ToRpm(float radPerSec) { return radPerSec * 60f / (2f * (float)Math.PI); }

        // ---- Topology: what is still attached to what -------------------------------------------------

        /// <summary>Motor and wheel are still linked through the shaft.</summary>
        public bool Linked { get { return !Shaft.Broken && !MotorJoint.Broken && !WheelJoint.Broken && Wheel.OnShaft; } }
        /// <summary>The shaft is still fixed to the motor.</summary>
        public bool ShaftOnMotor { get { return !MotorJoint.Broken && !Shaft.Broken; } }

        float MotorSideInertia
        {
            get
            {
                float j = Motor.RotorInertia;
                if (MotorJoint.Broken) return j;
                if (Shaft.Broken) return j + 0.5f * Shaft.Inertia;
                // Shaft intact and on the motor. If the wheel end is gone, the whole shaft rides with the motor.
                if (!Linked) return j + Shaft.Inertia;
                return j + 0.5f * Shaft.Inertia;
            }
        }

        /// <summary>Inertia of the free body beyond the shaft's twist, or 0 if there is none.</summary>
        float LoadSideInertia
        {
            get
            {
                if (Linked) return Wheel.Inertia + 0.5f * Shaft.Inertia;
                if (MotorJoint.Broken && !Shaft.Broken)
                    return Shaft.Inertia + (Wheel.OnShaft && !WheelJoint.Broken ? Wheel.Inertia : 0f);
                if (Shaft.Broken)
                    return 0.5f * Shaft.Inertia + (Wheel.OnShaft && !WheelJoint.Broken ? Wheel.Inertia : 0f);
                return 0f;
            }
        }

        bool WheelOnLoadBody { get { return Wheel.OnShaft && !WheelJoint.Broken && (Linked || MotorJoint.Broken || Shaft.Broken); } }

        // ---- Stepping ----------------------------------------------------------------------------------

        /// <summary>Advance the simulation by dt seconds (e.g. Unity's fixed timestep).</summary>
        public void Step(float dt)
        {
            if (dt <= 0f) return;
            float k = Shaft.TorsionalStiffness;
            float jA = MotorSideInertia;
            float jB = Math.Max(1e-6f, LoadSideInertia);
            float wn = (float)Math.Sqrt(k * (1f / jA + 1f / jB));
            float hMax = Math.Min(MaxSubstep, 0.3f / wn);
            int n = (int)Math.Ceiling(dt / hMax);
            if (n > 4000) n = 4000;
            float h = dt / n;
            for (int i = 0; i < n; i++) Substep(h);

            UpdateThermal(dt);
            SampleSensors();
        }

        void Substep(float h)
        {
            bool linked = Linked;
            float jA = MotorSideInertia;
            float jB = LoadSideInertia;
            bool hasLoadBody = jB > 0f;

            // Motor electrics
            float v = PowerCut || Motor.Broken ? 0f : Clamp(SupplyVoltage, 0f, Motor.Config.MaxVoltage);
            Motor.Voltage = v;
            float kt = Motor.Config.TorqueConstant;
            float current = 0f;
            if (!Motor.Broken && !PowerCut)
            {
                current = (v - kt * MotorOmega) / Motor.Config.WindingResistance;
                current = Clamp(current, -Motor.Config.CurrentLimit, Motor.Config.CurrentLimit);
            }
            Motor.Current = current;
            Motor.Torque = kt * current;
            _heatMotor += (current * current * Motor.Config.WindingResistance + 5e-4f * MotorOmega * MotorOmega) * h;

            // Vibration first, because bearing friction depends on the sideways load.
            UpdateWhirl(h, linked);
            float radial = TransverseForce + (Wheel.OnShaft ? Wheel.Mass : 0f) * Gravity;
            float bearingFrictionPerSide = 0.3f + 0.002f * radial * Shaft.OuterRadius;

            // Shaft twist
            float springTorque = 0f;
            if (linked)
            {
                float kS = Shaft.TorsionalStiffness;
                float jRed = jA * jB / (jA + jB);
                float zeta = 0.02f + Shaft.Material.DampingRatio;
                float c = 2f * zeta * (float)Math.Sqrt(kS * jRed);
                float twist = MotorAngle - LoadAngle - Shaft.PermanentTwistRad;
                springTorque = kS * twist + c * (MotorOmega - LoadOmega);
            }
            Shaft.Torque = springTorque;

            // Motor side
            float fA = Friction(MotorOmega, bearingFrictionPerSide) + 1e-3f * MotorOmega;
            float alphaA = (Motor.Torque - springTorque - fA) / jA;
            MotorOmega += alphaA * h;
            MotorAngle += MotorOmega * h;
            _heatShaft += Math.Abs(fA * MotorOmega) * h * 0.5f;

            // Load side
            if (hasLoadBody)
            {
                float windage = WheelOnLoadBody ? WindageCoefficient * LoadOmega * Math.Abs(LoadOmega) * Pow5(Wheel.Radius) : 0f;
                float brake = WheelOnLoadBody ? Friction(LoadOmega, Math.Max(0f, BrakeTorque)) : 0f;
                float fB = Friction(LoadOmega, bearingFrictionPerSide) + windage + brake;
                float alphaB = (springTorque - fB) / jB;
                LoadOmega += alphaB * h;
                LoadAngle += LoadOmega * h;
                _heatShaft += Math.Abs(Friction(LoadOmega, bearingFrictionPerSide) * LoadOmega) * h;
                _heatWheel += (Math.Abs(windage * LoadOmega) * 0.3f + Math.Abs(brake * LoadOmega)) * h;
            }
            else
            {
                LoadOmega = MotorOmega;
                LoadAngle = MotorAngle;
            }

            // The wheel: riding on the load body, or detached and coasting on its own.
            if (WheelOnLoadBody)
            {
                Wheel.Omega = LoadOmega;
                Wheel.Angle = LoadAngle;
            }
            else if (!Wheel.Broken)
            {
                Wheel.Omega -= Math.Sign(Wheel.Omega) * Math.Min(Math.Abs(Wheel.Omega), 2f * h);
                Wheel.Angle += Wheel.Omega * h;
            }

            CheckShaft(h);
            CheckWheel();
            CheckMotor();
            UpdateJoints(h, springTorque);

            Time += h;
        }

        void UpdateWhirl(float h, bool linked)
        {
            bool wheelOn = Wheel.OnShaft && !WheelJoint.Broken && !Shaft.Broken;
            float omega = Math.Abs(wheelOn ? Wheel.Omega : MotorOmega);
            if (Shaft.Broken)
            {
                WhirlAmplitude = 0f;
                TransverseForce = 0f;
                VibrationG = 0f;
                return;
            }
            float mass = (wheelOn ? Wheel.Mass : 0f) + 0.5f * Shaft.Mass;
            float k = Shaft.BendingStiffness;
            float wc = (float)Math.Sqrt(k / mass);
            CriticalSpeed = wc;

            float e = Shaft.PermanentBend + MotorJoint.ExtraEccentricity * 0.5f;
            if (wheelOn) e += Wheel.BalanceError + Wheel.Deformation + WheelJoint.ExtraEccentricity;

            float zeta = Config.BearingDamping + Shaft.Material.DampingRatio + (wheelOn ? Wheel.Material.DampingRatio : 0f);
            float r = omega / wc;
            float r2 = r * r;
            float steady = e * r2 / (float)Math.Sqrt((1f - r2) * (1f - r2) + (2f * zeta * r) * (2f * zeta * r));
            // The vibration envelope takes ~1/(zeta wc) seconds to build up, so you can sprint through resonance.
            float tau = 1f / (zeta * wc);
            WhirlAmplitude += (steady - WhirlAmplitude) * (1f - (float)Math.Exp(-h / tau));
            TransverseForce = k * WhirlAmplitude;
            VibrationG = TransverseForce / FrameMass / Gravity;

            if (!_warnedShaking && VibrationG > 3f)
            {
                _warnedShaking = true;
                Log.AddEvent(Time, EventSeverity.Warning, "Rig", "The whole rig is shaking hard", true);
                Log.AddEvent(Time, EventSeverity.Warning, "Rig", string.Format("Whirl {0:0.00} mm at {1:0} rpm, critical speed {2:0} rpm",
                    WhirlAmplitude * 1000, ToRpm(omega), ToRpm(wc)), false);
            }
            if (VibrationG < 1.5f) _warnedShaking = false;
        }

        void CheckShaft(float h)
        {
            if (Shaft.Broken) return;
            var m = Shaft.Material;
            float c = Shaft.OuterRadius;
            float weight = (Wheel.OnShaft && !WheelJoint.Broken ? Wheel.Mass : 0f) * Gravity + 0.5f * Shaft.Mass * Gravity;
            float mGrav = weight * Shaft.MomentArm;
            float mVib = TransverseForce * Shaft.MomentArm;
            float sigmaGrav = mGrav * c / Shaft.AreaMoment;
            float sigmaVib = mVib * c / Shaft.AreaMoment;
            float tau = Math.Abs(Shaft.Torque) * c / Shaft.PolarMoment;

            Shaft.TorsionStress = tau;
            Shaft.BendingStress = sigmaGrav + sigmaVib;
            Shaft.EquivalentStress = (float)Math.Sqrt(Shaft.BendingStress * Shaft.BendingStress + 3f * tau * tau);

            float T = Shaft.TempC;
            float uts = m.UltimateAt(T);
            if (Shaft.EquivalentStress > uts || tau > m.ShearUltimateAt(T))
            {
                bool torsion = 3f * tau * tau > Shaft.BendingStress * Shaft.BendingStress;
                BreakShaft(string.Format("Shaft overload ({0}): {1:0} MPa vs {2:0} MPa ultimate at {3:0} C",
                    torsion ? "twisted off" : "bent off", Shaft.EquivalentStress / 1e6f, uts / 1e6f, T));
                return;
            }

            if (!m.Brittle)
            {
                float sy = m.YieldAt(T);
                if (Shaft.BendingStress > sy)
                {
                    float strain = (Shaft.BendingStress - sy) / m.YoungsModulus;
                    float bend = strain / c * Shaft.MomentArm * Shaft.Length * 0.25f;
                    if (bend > Shaft.PermanentBend) Shaft.PermanentBend = bend;
                    if (!_warnedBent && Shaft.PermanentBend > 5e-5f)
                    {
                        _warnedBent = true;
                        Log.AddEvent(Time, EventSeverity.Warning, "Shaft", string.Format("Shaft yielded in bending, now bent {0:0.00} mm", Shaft.PermanentBend * 1000), false);
                    }
                }
                float tauY = m.ShearYieldAt(T);
                if (tau > tauY)
                {
                    float twist = (tau - tauY) / m.ShearModulus * Shaft.Length / c * h * 50f;
                    Shaft.PermanentTwistRad += Math.Sign(Shaft.Torque) * twist;
                }
            }

            // Fatigue: gravity bending reverses every revolution; treat half the whirl bending as reversing too.
            float omega = Math.Abs(LoadOmega);
            double cycles = omega * h / (2.0 * Math.PI);
            float sa = sigmaGrav + 0.5f * sigmaVib;
            float mean = 1.732f * tau;
            float goodman = Math.Max(0.05f, 1f - mean / uts);
            float saEff = sa / goodman;
            Shaft.AlternatingStress = saEff;
            float componentFatigue = 0.6f * m.FatigueStrength * m.StrengthFactor(T);
            double life = m.CyclesToFailure(saEff, componentFatigue);
            if (!double.IsInfinity(life))
            {
                Shaft.FatigueDamage += cycles / life;
                int stage = (int)(Shaft.FatigueDamage * 4.0);
                if (stage > _shaftFatigueStage && stage < 4)
                {
                    _shaftFatigueStage = stage;
                    Log.AddEvent(Time, EventSeverity.Warning, "Shaft", string.Format("Shaft fatigue damage {0:0}%", Shaft.FatigueDamage * 100), false);
                }
                if (Shaft.FatigueDamage >= 1.0)
                    BreakShaft(string.Format("Shaft fatigue fracture (alternating {0:0} MPa vs fatigue strength {1:0} MPa)", saEff / 1e6f, componentFatigue / 1e6f));
            }
        }

        void BreakShaft(string reason)
        {
            Shaft.Broken = true;
            Shaft.BrokenReason = reason;
            AnyFailure = true;
            Log.AddEvent(Time, EventSeverity.Failure, "Shaft", "BANG! The shaft snapped.", true);
            Log.AddEvent(Time, EventSeverity.Failure, "Shaft", reason, false);
        }

        void CheckWheel()
        {
            if (Wheel.Broken) return;
            var m = Wheel.Material;
            float omega = Math.Abs(Wheel.Omega);
            Wheel.HoopStress = Wheel.HoopStressAt(omega);
            float T = Wheel.TempC;
            if (Wheel.HoopStress > m.UltimateAt(T))
            {
                Wheel.Broken = true;
                AnyFailure = true;
                Wheel.BrokenReason = string.Format("Wheel burst at {0:0} rpm: hoop stress {1:0} MPa vs {2:0} MPa ultimate{3}",
                    ToRpm(omega), Wheel.HoopStress / 1e6f, m.UltimateAt(T) / 1e6f, m.Brittle ? " (brittle, no warning)" : "");
                Log.AddEvent(Time, EventSeverity.Failure, "Wheel", string.Format("BOOM! The wheel exploded ({0:0} kJ released).", Wheel.KineticEnergy / 1000f), true);
                Log.AddEvent(Time, EventSeverity.Failure, "Wheel", Wheel.BrokenReason, false);
                return;
            }
            if (!m.Brittle && Wheel.HoopStress > m.YieldAt(T))
            {
                float stretch = (Wheel.HoopStress - m.YieldAt(T)) / m.YoungsModulus * Wheel.Radius;
                if (stretch > Wheel.Deformation) Wheel.Deformation = stretch;
                if (!_warnedWheelYield)
                {
                    _warnedWheelYield = true;
                    Log.AddEvent(Time, EventSeverity.Warning, "Wheel", string.Format("Wheel rim yielding at {0:0} rpm ({1:0} MPa)", ToRpm(omega), Wheel.HoopStress / 1e6f), false);
                }
            }
        }

        void CheckMotor()
        {
            if (Motor.Broken) return;
            if (!_warnedHot && Motor.TempC > Motor.Config.MaxWindingTempC - 30f)
            {
                _warnedHot = true;
                Log.AddEvent(Time, EventSeverity.Warning, "Motor", "Smell of hot insulation", true);
            }
            if (Motor.TempC > Motor.Config.MaxWindingTempC)
            {
                Motor.Broken = true;
                AnyFailure = true;
                Motor.BrokenReason = string.Format("Winding insulation failed at {0:0} C", Motor.TempC);
                Log.AddEvent(Time, EventSeverity.Failure, "Motor", "Smoke pours out of the motor. It's dead.", true);
                Log.AddEvent(Time, EventSeverity.Failure, "Motor", Motor.BrokenReason, false);
            }
        }

        void UpdateJoints(float h, float springTorque)
        {
            double cycles = Math.Abs(LoadOmega) * h / (2.0 * Math.PI);
            float weight = (Wheel.OnShaft ? Wheel.Mass : 0f) * Gravity;

            // Motor joint: carries the full shaft torque. With an overhung wheel it also carries the full bending moment.
            if (!MotorJoint.Broken && !Shaft.Broken)
            {
                bool overhung = Shaft.Support == ShaftSupport.Overhung;
                float arm = overhung ? Shaft.Length : 0.03f;
                var load = new JointLoad
                {
                    Torque = springTorque,
                    TransverseForce = overhung ? TransverseForce + weight : 0.5f * (TransverseForce + weight),
                    BendingMoment = (TransverseForce + weight) * arm,
                    AlternatingMoment = (weight + 0.5f * TransverseForce) * arm,
                    Cycles = Math.Abs(MotorOmega) * h / (2.0 * Math.PI),
                    Dt = h,
                };
                bool was = MotorJoint.Broken;
                MotorJoint.Update(load, this);
                if (!was && MotorJoint.Broken) AnyFailure = true;
            }

            // Wheel joint: carries the shaft torque plus the full sideways load of the whirling wheel.
            if (!WheelJoint.Broken && Wheel.OnShaft && !Shaft.Broken)
            {
                float arm = Wheel.Thickness * 0.5f + 0.02f;
                var load = new JointLoad
                {
                    Torque = springTorque,
                    TransverseForce = TransverseForce + weight,
                    BendingMoment = (TransverseForce + weight) * arm,
                    AlternatingMoment = (weight + 0.5f * TransverseForce) * arm,
                    Cycles = cycles,
                    Dt = h,
                };
                WheelJoint.Update(load, this);
                var bolted = WheelJoint as BoltedJoint;
                if (bolted != null && bolted.Slipping)
                    _heatWheel += Math.Abs(Shaft.Torque) * 0.05f * Math.Abs(LoadOmega) * h * 0.01f + TransverseForce * 1e-4f * Math.Abs(LoadOmega) * h;
                if (WheelJoint.Broken)
                {
                    AnyFailure = true;
                    Wheel.Detached = true;
                }
            }
        }

        // ---- Heat ------------------------------------------------------------------------------------

        void UpdateThermal(float dt)
        {
            float amb = _ambient;
            float qMotor = (float)_heatMotor, qShaft = (float)_heatShaft, qWheel = (float)_heatWheel;
            _heatMotor = _heatShaft = _heatWheel = 0;

            // Motor cooling: housing plus a fan on the rotor.
            float coolM = (Motor.Config.CoolingWPerK + Motor.Config.FanCoolingWPerKPerRadS * Math.Abs(MotorOmega)) * (Motor.TempC - amb) * dt;
            qMotor -= coolM;

            // Conduction along the shaft (two half-lengths) and across the joints.
            float kA = Shaft.Material.ThermalConductivity * Shaft.Area / (0.5f * Shaft.Length);
            float gMS = Shaft.Broken ? 0f : (MotorJoint.Broken ? 0f : kA * MotorJoint.ThermalContactFactor + 0.5f);
            float gSW = Shaft.Broken || !Wheel.OnShaft || WheelJoint.Broken ? 0f : kA * WheelJoint.ThermalContactFactor;
            float flowMS = gMS * (Motor.TempC - Shaft.TempC) * dt;
            float flowSW = gSW * (Shaft.TempC - Wheel.TempC) * dt;
            qMotor -= flowMS;
            qShaft += flowMS - flowSW;
            qWheel += flowSW;

            // Air cooling. The spinning wheel fans itself.
            qShaft -= 10f * Shaft.SurfaceArea * (Shaft.TempC - amb) * dt;
            float tip = Math.Abs(Wheel.Omega) * Wheel.Radius;
            float hWheel = 10f + 3f * (float)Math.Pow(tip, 0.8);
            qWheel -= hWheel * Wheel.SurfaceArea * (Wheel.TempC - amb) * dt;

            Motor.TempC += qMotor / Motor.HeatCapacity;
            Shaft.TempC += qShaft / Shaft.HeatCapacity;
            Wheel.TempC += qWheel / Wheel.HeatCapacity;

            MotorJoint.TempC = 0.5f * (Motor.TempC + Shaft.TempC);
            WheelJoint.TempC = 0.5f * (Shaft.TempC + Wheel.TempC);
        }

        // ---- Sensors ---------------------------------------------------------------------------------

        void SampleSensors()
        {
            foreach (var s in Sensors)
            {
                if (!s.Due(Time)) continue;
                s.Dead = !MountIntact(s.Config.Mount);
                s.Record(TrueValue(s.Config), _rng);
                Log.Add(s.Name, Time, s.LastValue, s.Saturated);
            }
        }

        bool MountIntact(SensorMount mount)
        {
            switch (mount)
            {
                case SensorMount.Wheel:
                case SensorMount.WheelJoint:
                    return !Wheel.Broken && !Wheel.Detached;
                case SensorMount.Shaft:
                    return !Shaft.Broken;
                case SensorMount.MotorJoint:
                    return !MotorJoint.Broken;
                default:
                    return true;
            }
        }

        /// <summary>What a perfect instrument would read. Sensors add noise, clipping and sample rate on top.</summary>
        public float TrueValue(SensorConfig s)
        {
            switch (s.Kind)
            {
                case SensorKind.Voltmeter: return Motor.Voltage;
                case SensorKind.Ammeter: return Motor.Current;
                case SensorKind.Tachometer:
                    switch (s.Mount)
                    {
                        case SensorMount.Wheel:
                        case SensorMount.WheelJoint: return ToRpm(Wheel.Omega);
                        case SensorMount.Shaft: return ToRpm(LoadOmega);
                        default: return ToRpm(MotorOmega);
                    }
                case SensorKind.TorqueMeter: return Shaft.Torque;
                case SensorKind.StrainGauge: return Shaft.EquivalentStress / 1e6f;
                case SensorKind.Thermocouple:
                    switch (s.Mount)
                    {
                        case SensorMount.Shaft: return Shaft.TempC;
                        case SensorMount.Wheel: return Wheel.TempC;
                        case SensorMount.MotorJoint: return MotorJoint.TempC;
                        case SensorMount.WheelJoint: return WheelJoint.TempC;
                        case SensorMount.Supply: return _ambient;
                        default: return Motor.TempC;
                    }
                case SensorKind.Accelerometer:
                    switch (s.Mount)
                    {
                        case SensorMount.Wheel:
                        case SensorMount.WheelJoint:
                        case SensorMount.Shaft:
                            return WhirlAmplitude * Wheel.Omega * Wheel.Omega / Gravity;
                        default:
                            return VibrationG;
                    }
                default: return 0f;
            }
        }

        public Sensor FindSensor(string name)
        {
            foreach (var s in Sensors) if (s.Name == name) return s;
            return null;
        }

        static float Friction(float omega, float torque)
        {
            // Smooth Coulomb friction: tanh avoids chattering around zero speed.
            return torque * (float)Math.Tanh(omega / 0.5f);
        }

        static float Pow5(float x) { return x * x * x * x * x; }
        static float Clamp(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
    }
}
