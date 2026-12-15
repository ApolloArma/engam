using System.Collections.Generic;
using Engam.Sim;
using UnityEngine;

namespace Engam.Prototype
{
    /// <summary>
    /// Runs the drivetrain simulation and shows it: a motor, a shaft and a heavy wheel on a test stand.
    /// The simulation (Engam.Sim) knows nothing about Unity; this component steps it in FixedUpdate,
    /// draws the parts, and turns failures into flying debris.
    /// </summary>
    public sealed class MotorTestRig : MonoBehaviour
    {
        [Tooltip("The machine design. Edit here or in the in-game Design panel, then Rebuild.")]
        public RigConfig Config = new RigConfig();

        [Tooltip("Visual exaggeration of shaft whirl. Real whirl is fractions of a millimetre.")]
        public float WhirlExaggeration = 40f;

        [Tooltip("Debris speed cap (m/s). Real fragments leave at hundreds of m/s, which Unity physics and your eyes both miss.")]
        public float MaxDebrisSpeed = 40f;

        public Drivetrain Rig { get; private set; }
        public int Generation { get; private set; }

        const float AxisHeight = 0.7f;

        Transform _root, _motorSpinner, _loadSpinner, _wheelSpinner, _shaftA, _shaftB, _cameraTransform;
        Renderer _motorBody, _shaftARenderer, _shaftBRenderer, _wheelRenderer;
        readonly List<GameObject> _boltHeads = new List<GameObject>();
        readonly List<GameObject> _debris = new List<GameObject>();
        Vector3 _wheelHome, _cameraHome;
        bool _seenWheelBroken, _seenWheelDetached, _seenShaftBroken, _seenMotorBroken, _seenMotorJointBroken;
        int _seenBolts;

        static readonly Color SteelColor = new Color(0.62f, 0.64f, 0.68f);

        void Start()
        {
            EnsureCameraAndFloor();
            Rebuild();
        }

        /// <summary>Throw away the current machine and build a fresh one from Config.</summary>
        public void Rebuild()
        {
            Rig = new Drivetrain(Config);
            Generation++;
            BuildVisuals();
        }

        void FixedUpdate()
        {
            if (Rig == null) return;
            Rig.Step(Time.fixedDeltaTime);
        }

        void Update()
        {
            if (Rig == null) return;
            UpdateVisuals();
            ReactToFailures();
        }

        // ---- Visuals -----------------------------------------------------------------------------

        void BuildVisuals()
        {
            if (_root != null) Destroy(_root.gameObject);
            foreach (var d in _debris) if (d != null) Destroy(d);
            _debris.Clear();
            _boltHeads.Clear();

            _root = new GameObject("Rig Visuals").transform;
            _root.SetParent(transform, false);

            var shaft = Rig.Shaft;
            var wheel = Rig.Wheel;
            float L = shaft.Length;
            float wheelX = shaft.Support == ShaftSupport.Overhung ? L - wheel.Thickness * 0.5f : L * 0.5f;

            // Stand
            Box("Bed", _root, new Vector3(L * 0.5f - 0.1f, 0.05f, 0f), new Vector3(L + 0.9f, 0.1f, 0.7f), new Color(0.25f, 0.27f, 0.3f));
            Box("Motor mount", _root, new Vector3(-0.25f, (AxisHeight - 0.2f) * 0.5f + 0.1f, 0f), new Vector3(0.36f, AxisHeight - 0.3f, 0.3f), new Color(0.3f, 0.32f, 0.35f));
            Pedestal(new Vector3(0.03f, 0, 0));
            if (shaft.Support == ShaftSupport.BetweenBearings) Pedestal(new Vector3(L - 0.03f, 0, 0));

            // Motor (static housing + spinning rotor end)
            var motor = Cylinder("Motor", _root, new Vector3(-0.25f, AxisHeight, 0f), 0.34f, 0.4f, new Color(0.15f, 0.35f, 0.6f));
            _motorBody = motor.GetComponent<Renderer>();
            _motorSpinner = new GameObject("Motor rotor").transform;
            _motorSpinner.SetParent(_root, false);
            _motorSpinner.localPosition = new Vector3(0f, AxisHeight, 0f);

            // The shaft is drawn as two halves so it can snap in the middle.
            _shaftA = Cylinder("Shaft (motor half)", _motorSpinner, new Vector3(L * 0.25f, 0, 0), shaft.OuterDiameter, L * 0.5f, SteelColor).transform;
            _shaftARenderer = _shaftA.GetComponent<Renderer>();
            Box("Coupling", _motorSpinner, new Vector3(0.015f, 0, 0), new Vector3(0.03f, shaft.OuterDiameter * 2.2f, shaft.OuterDiameter * 0.6f), Config.MotorJoint.Type == ConnectionType.Weld ? new Color(0.55f, 0.45f, 0.3f) : SteelColor);

            _loadSpinner = new GameObject("Load side").transform;
            _loadSpinner.SetParent(_root, false);
            _loadSpinner.localPosition = new Vector3(0f, AxisHeight, 0f);
            _shaftB = Cylinder("Shaft (wheel half)", _loadSpinner, new Vector3(L * 0.75f, 0, 0), shaft.OuterDiameter, L * 0.5f, SteelColor).transform;
            _shaftBRenderer = _shaftB.GetComponent<Renderer>();

            // Wheel
            _wheelSpinner = new GameObject("Wheel").transform;
            _wheelSpinner.SetParent(_loadSpinner, false);
            _wheelHome = new Vector3(wheelX, 0, 0);
            _wheelSpinner.localPosition = _wheelHome;
            var disc = Cylinder("Disc", _wheelSpinner, Vector3.zero, wheel.Radius * 2f, wheel.Thickness, MaterialColor(wheel.Material.Id));
            _wheelRenderer = disc.GetComponent<Renderer>();
            // A painted stripe so you can see it turn
            Box("Stripe", _wheelSpinner, new Vector3(0, wheel.Radius * 0.55f, 0), new Vector3(wheel.Thickness * 1.02f, wheel.Radius * 0.9f, wheel.Radius * 0.08f), new Color(0.9f, 0.75f, 0.1f));

            var wj = Config.WheelJoint;
            if (wj.Type == ConnectionType.Bolts)
            {
                for (int i = 0; i < Mathf.Max(1, wj.BoltCount); i++)
                {
                    float a = i * Mathf.PI * 2f / wj.BoltCount;
                    var p = new Vector3(-wheel.Thickness * 0.5f - 0.006f, Mathf.Cos(a) * wj.BoltCircleRadius, Mathf.Sin(a) * wj.BoltCircleRadius);
                    _boltHeads.Add(Cylinder("Bolt", _wheelSpinner, p, wj.BoltDiameter * 1.6f, 0.012f, new Color(0.2f, 0.2f, 0.22f)));
                }
            }
            else
            {
                Cylinder("Weld bead", _wheelSpinner, new Vector3(-wheel.Thickness * 0.5f - 0.004f, 0, 0), shaft.OuterDiameter + Config.WheelJoint.WeldThroat * 2.8f, 0.008f, new Color(0.55f, 0.45f, 0.3f));
            }

            _shaftARenderer.material.color = MaterialColor(shaft.Material.Id);
            _shaftBRenderer.material.color = MaterialColor(shaft.Material.Id);

            _seenWheelBroken = _seenWheelDetached = _seenShaftBroken = _seenMotorBroken = _seenMotorJointBroken = false;
            _seenBolts = wj.Type == ConnectionType.Bolts ? wj.BoltCount : 0;
        }

        void Pedestal(Vector3 at)
        {
            Box("Bearing pedestal", _root, at + new Vector3(0, (AxisHeight - 0.1f) * 0.5f + 0.1f - 0.03f, 0), new Vector3(0.06f, AxisHeight - 0.16f, 0.16f), new Color(0.3f, 0.32f, 0.35f));
            Cylinder("Bearing", _root, at + new Vector3(0, AxisHeight, 0), Rig.Shaft.OuterDiameter * 2.2f, 0.05f, new Color(0.2f, 0.2f, 0.22f));
        }

        void UpdateVisuals()
        {
            var rig = Rig;
            _motorSpinner.localRotation = Quaternion.AngleAxis(rig.MotorAngle * Mathf.Rad2Deg, Vector3.right);
            _loadSpinner.localRotation = Quaternion.AngleAxis(rig.LoadAngle * Mathf.Rad2Deg, Vector3.right);

            // Whirl: the wheel centre orbits the axis. Shown in the spinner's own frame, so it orbits in sync with rotation.
            float a = Mathf.Min(rig.WhirlAmplitude * WhirlExaggeration, 0.04f);
            if (!_seenWheelBroken && !_seenWheelDetached) _wheelSpinner.localPosition = _wheelHome + new Vector3(0, a, 0);

            // Heat glow: 20 C looks normal, 500 C glows dull red.
            Tint(_motorBody, rig.Motor.Broken ? new Color(0.05f, 0.05f, 0.05f) : new Color(0.15f, 0.35f, 0.6f), rig.Motor.TempC);
            Tint(_shaftARenderer, MaterialColor(rig.Shaft.Material.Id), rig.Shaft.TempC);
            Tint(_shaftBRenderer, MaterialColor(rig.Shaft.Material.Id), rig.Shaft.TempC);
            if (_wheelRenderer != null) Tint(_wheelRenderer, MaterialColor(rig.Wheel.Material.Id), rig.Wheel.TempC);

            // Shake the camera when the rig shakes.
            if (_cameraTransform != null)
            {
                float s = Mathf.Clamp(rig.VibrationG * 0.002f, 0f, 0.03f);
                _cameraTransform.position = _cameraHome + Random.insideUnitSphere * s;
            }
        }

        static void Tint(Renderer r, Color baseColor, float tempC)
        {
            if (r == null) return;
            float glow = Mathf.Clamp01((tempC - 150f) / 450f);
            r.material.color = Color.Lerp(baseColor, new Color(1f, 0.25f, 0.05f), glow);
        }

        public static Color MaterialColor(MaterialId id)
        {
            switch (id)
            {
                case MaterialId.AlloySteel: return new Color(0.45f, 0.47f, 0.52f);
                case MaterialId.Aluminium: return new Color(0.82f, 0.84f, 0.87f);
                case MaterialId.CastIron: return new Color(0.28f, 0.28f, 0.29f);
                case MaterialId.Titanium: return new Color(0.6f, 0.58f, 0.66f);
                default: return SteelColor;
            }
        }

        // ---- Failures become debris ---------------------------------------------------------------

        void ReactToFailures()
        {
            var rig = Rig;
            if (rig.Wheel.Broken && !_seenWheelBroken)
            {
                _seenWheelBroken = true;
                BurstWheel();
            }
            if (rig.Wheel.Detached && !_seenWheelDetached && !rig.Wheel.Broken)
            {
                _seenWheelDetached = true;
                ReleaseWheel();
            }
            if (rig.Shaft.Broken && !_seenShaftBroken)
            {
                _seenShaftBroken = true;
                // The break is in the middle: shorten both halves a touch so a gap opens.
                _shaftA.localScale = new Vector3(_shaftA.localScale.x, _shaftA.localScale.y * 0.96f, _shaftA.localScale.z);
                _shaftB.localScale = new Vector3(_shaftB.localScale.x, _shaftB.localScale.y * 0.96f, _shaftB.localScale.z);
            }
            if (rig.MotorJoint.Broken && !_seenMotorJointBroken)
            {
                _seenMotorJointBroken = true;
                // Coupling gone: the whole shaft now turns with the load side.
                _shaftA.SetParent(_loadSpinner, true);
            }
            if (rig.Motor.Broken && !_seenMotorBroken)
            {
                _seenMotorBroken = true;
            }
            var bolted = rig.WheelJoint as BoltedJoint;
            if (bolted != null && bolted.BoltCount < _seenBolts)
            {
                while (_seenBolts > bolted.BoltCount && _boltHeads.Count > 0)
                {
                    _seenBolts--;
                    var b = _boltHeads[_boltHeads.Count - 1];
                    _boltHeads.RemoveAt(_boltHeads.Count - 1);
                    Fling(b, b.transform.position - _wheelSpinner.position);
                }
            }
        }

        void BurstWheel()
        {
            var wheel = Rig.Wheel;
            Vector3 centre = _wheelSpinner.position;
            float omega = Rig.LoadOmega;
            int pieces = wheel.Material.Brittle ? 6 : 3;
            for (int i = 0; i < pieces; i++)
            {
                float ang = (i + 0.5f) * Mathf.PI * 2f / pieces + Rig.LoadAngle;
                var dir = new Vector3(0, Mathf.Cos(ang), Mathf.Sin(ang));
                var go = GameObject.CreatePrimitive(PrimitiveType.Cube);
                go.name = "Wheel fragment";
                float arc = 2f * Mathf.PI * wheel.Radius * 0.6f / pieces;
                go.transform.localScale = new Vector3(wheel.Thickness, wheel.Radius * 0.7f, arc);
                go.transform.position = centre + dir * wheel.Radius * 0.55f;
                go.transform.rotation = Quaternion.LookRotation(Vector3.Cross(Vector3.right, dir), dir);
                go.GetComponent<Renderer>().material.color = MaterialColor(wheel.Material.Id);
                var rb = go.AddComponent<Rigidbody>();
                rb.mass = wheel.Mass / pieces;
                rb.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;
                // Tangential velocity of the fragment's centre, capped so you can actually watch it.
                Vector3 tangential = Vector3.Cross(Vector3.right * omega, dir * wheel.Radius * 0.55f);
                SetVelocity(rb, Vector3.ClampMagnitude(tangential, MaxDebrisSpeed));
                rb.angularVelocity = Vector3.right * Mathf.Clamp(omega, -50f, 50f);
                _debris.Add(go);
            }
            Destroy(_wheelSpinner.gameObject);
            _wheelRenderer = null;
            _boltHeads.Clear();
        }

        void ReleaseWheel()
        {
            _wheelSpinner.SetParent(null, true);
            // Give the disc a proper round collider so it can roll away across the floor.
            if (_wheelRenderer != null)
            {
                var disc = _wheelRenderer.gameObject;
                var capsule = disc.GetComponent<Collider>();
                if (capsule != null) Destroy(capsule);
                var mc = disc.AddComponent<MeshCollider>();
                mc.convex = true;
            }
            var rb = _wheelSpinner.gameObject.AddComponent<Rigidbody>();
            rb.mass = Rig.Wheel.Mass;
            rb.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;
            rb.maxAngularVelocity = 200f;
            rb.angularVelocity = _wheelSpinner.right * Rig.Wheel.Omega;
            SetVelocity(rb, Vector3.up * 0.5f);
            _debris.Add(_wheelSpinner.gameObject);
            _wheelRenderer = null;
        }

        void Fling(GameObject go, Vector3 outward)
        {
            go.transform.SetParent(null, true);
            var col = go.GetComponent<Collider>();
            if (col != null) col.enabled = true;
            var rb = go.AddComponent<Rigidbody>();
            rb.mass = 0.05f;
            float speed = Mathf.Min(Mathf.Abs(Rig.LoadOmega) * 0.06f, MaxDebrisSpeed);
            SetVelocity(rb, (outward.normalized + Vector3.up * 0.3f) * speed);
            _debris.Add(go);
        }

        static void SetVelocity(Rigidbody rb, Vector3 v)
        {
#if UNITY_6000_0_OR_NEWER
            rb.linearVelocity = v;
#else
            rb.velocity = v;
#endif
        }

        // ---- Scene helpers ------------------------------------------------------------------------

        void EnsureCameraAndFloor()
        {
            var cam = Camera.main;
            if (cam == null)
            {
                var go = new GameObject("Main Camera");
                go.tag = "MainCamera";
                cam = go.AddComponent<Camera>();
            }
            _cameraTransform = cam.transform;
            _cameraTransform.position = new Vector3(-0.9f, 1.5f, -2.4f);
            _cameraTransform.LookAt(new Vector3(0.2f, AxisHeight, 0f));
            _cameraHome = _cameraTransform.position;

            if (GameObject.Find("Floor") == null)
            {
                var floor = GameObject.CreatePrimitive(PrimitiveType.Plane);
                floor.name = "Floor";
                floor.transform.localScale = new Vector3(6f, 1f, 6f);
                floor.GetComponent<Renderer>().material.color = new Color(0.18f, 0.19f, 0.2f);
            }
            if (Object.FindFirstObjectByType<Light>() == null)
            {
                var l = new GameObject("Sun").AddComponent<Light>();
                l.type = LightType.Directional;
                l.transform.rotation = Quaternion.Euler(50f, -30f, 0f);
            }
        }

        static GameObject Box(string name, Transform parent, Vector3 localPos, Vector3 size, Color c)
        {
            var go = GameObject.CreatePrimitive(PrimitiveType.Cube);
            go.name = name;
            go.transform.SetParent(parent, false);
            go.transform.localPosition = localPos;
            go.transform.localScale = size;
            go.GetComponent<Renderer>().material.color = c;
            DisableColliderIfSpinning(go, parent);
            return go;
        }

        /// <summary>Spinning parts don't need colliders; debris gets them back when it becomes a rigidbody.</summary>
        static void DisableColliderIfSpinning(GameObject go, Transform parent)
        {
            if (parent == null || parent.name == "Rig Visuals") return;
            var col = go.GetComponent<Collider>();
            if (col != null) col.enabled = false;
        }

        /// <summary>A cylinder lying along the X axis (Unity's primitive stands on Y and is 2 units tall).</summary>
        static GameObject Cylinder(string name, Transform parent, Vector3 localPos, float diameter, float length, Color c)
        {
            var go = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            go.name = name;
            go.transform.SetParent(parent, false);
            go.transform.localPosition = localPos;
            go.transform.localRotation = Quaternion.Euler(0f, 0f, 90f);
            go.transform.localScale = new Vector3(diameter, length * 0.5f, diameter);
            go.GetComponent<Renderer>().material.color = c;
            DisableColliderIfSpinning(go, parent);
            return go;
        }
    }
}
