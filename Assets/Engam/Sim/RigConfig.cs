using System;
using System.Collections.Generic;

namespace Engam.Sim
{
    public enum ConnectionType { Weld, Bolts }
    public enum ShaftSupport { BetweenBearings, Overhung }

    /// <summary>A whole test rig as plain data: what the player designed. Serializable so Unity can show it in the Inspector.</summary>
    [Serializable]
    public sealed class RigConfig
    {
        public MotorConfig Motor = new MotorConfig();
        public ShaftConfig Shaft = new ShaftConfig();
        public WheelConfig Wheel = new WheelConfig();
        public JointConfig MotorJoint = new JointConfig { Type = ConnectionType.Weld };
        public JointConfig WheelJoint = new JointConfig { Type = ConnectionType.Bolts };
        public List<SensorConfig> Sensors = SensorConfig.DefaultSet();

        /// <summary>Damping from bearings and the frame, as a fraction of critical damping.</summary>
        public float BearingDamping = 0.03f;
        public float AmbientTempC = 20f;
        /// <summary>Seed for sensor noise and hidden weld defects. Same seed + same inputs = same run.</summary>
        public int Seed = 12345;
    }

    [Serializable]
    public sealed class MotorConfig
    {
        /// <summary>Torque constant (Nm/A). Also the back-EMF constant (V per rad/s).</summary>
        public float TorqueConstant = 0.5f;
        public float WindingResistance = 0.15f;
        public float RotorInertia = 0.08f;
        /// <summary>Mass that soaks up winding heat (kg of steel and copper).</summary>
        public float ThermalMass = 35f;
        /// <summary>Insulation class H is ~180 C. Above this the windings short out.</summary>
        public float MaxWindingTempC = 180f;
        /// <summary>Cooling (W/K) at standstill; the fan adds more with speed.</summary>
        public float CoolingWPerK = 12f;
        public float FanCoolingWPerKPerRadS = 0.04f;
        /// <summary>The drive refuses to push more current than this (A). Turn it up to break things faster.</summary>
        public float CurrentLimit = 300f;
        public float MaxVoltage = 800f;
    }

    [Serializable]
    public sealed class ShaftConfig
    {
        public MaterialId Material = MaterialId.MildSteel;
        public float Length = 0.5f;
        public float OuterDiameter = 0.04f;
        /// <summary>Wall thickness of a tube. 0 (or anything >= radius) means a solid bar.</summary>
        public float WallThickness = 0f;
        public ShaftSupport Support = ShaftSupport.BetweenBearings;
    }

    [Serializable]
    public sealed class WheelConfig
    {
        public MaterialId Material = MaterialId.MildSteel;
        public float Radius = 0.3f;
        /// <summary>Axial thickness of the disc.</summary>
        public float Thickness = 0.05f;
        /// <summary>How far the centre of mass sits off the axis, in micrometres. A sloppy wheel is 100+.</summary>
        public float BalanceErrorMicrons = 20f;
    }

    public enum BoltGrade { Grade4_6, Grade8_8, Grade10_9 }

    [Serializable]
    public sealed class JointConfig
    {
        public ConnectionType Type = ConnectionType.Bolts;

        // Weld
        /// <summary>Fillet weld throat thickness (m).</summary>
        public float WeldThroat = 0.006f;
        /// <summary>0..1, how good the welder was. Multiplied by the material's weldability and a hidden defect roll.</summary>
        public float WeldSkill = 0.9f;

        // Bolted flange
        public int BoltCount = 4;
        public float BoltDiameter = 0.012f;
        public BoltGrade BoltGrade = BoltGrade.Grade8_8;
        public float BoltCircleRadius = 0.06f;
        /// <summary>Preload as a fraction of bolt proof load. 0.75 is "torqued to spec"; 0.2 is "hand tight".</summary>
        public float Tightness = 0.75f;
        /// <summary>Radial play in the bolt holes (m). A loose wheel can wobble this far off-centre.</summary>
        public float HoleClearance = 0.0005f;
    }
}
