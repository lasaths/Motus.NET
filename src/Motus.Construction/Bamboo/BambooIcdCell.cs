using System.Globalization;
using System.Xml.Linq;
using Motus.Core;
using Motus.Geometry;
using Motus.Presets;

namespace Motus.Construction;

/// <summary>
/// The ICD/LIS bamboo work cell as Motus.NET sees it: the hung arm loaded from <c>bamboo_icd.urdf</c>
/// (link frames == viewer Three.js groups; collision boxes == drawn boxes) plus a <see cref="CollisionScene"/>
/// with the support pole, the strut, the ground slab and the fixed pole mount (base tube + L-grip).
/// Motus is the only collision authority: every answer comes from <see cref="RobotMeshCollisionChecker"/>
/// (exact OBB / triangle narrow phase) via <see cref="ICollisionContactReporter.FindContacts"/>.
/// <para>
/// Frames: viewer is Y-up, Motus is Z-up; <c>Motus = Rx(+90°) · viewer</c>, i.e. viewer (x, y, z) → Motus (x, −z, y).
/// The URDF's fixed <c>pole_hang</c> joint carries that rotation plus the hang at viewer y = 0.40, so Motus FK
/// link poses are the drawn poses — no separate "visual" kinematics for collision.
/// </para>
/// </summary>
public sealed class BambooIcdCell
{
    // Environment geometry (viewer metres). viewer.js draws pole / strut / ground from these same numbers (CellJson).
    public const double PoleRadius = 0.012;
    public const double PoleLength = 0.66;
    public const int PoleSegments = 24;
    public const double StrutRadius = 0.007;
    public const double StrutLength = 0.30;
    public const int StrutSegments = 20;
    public const double GroundSize = 2.2;
    public const double GroundThickness = 0.05;
    /// <summary>Only directly-jointed links skip self checks; every other arm part pair is tested.</summary>
    public const int SelfCollisionMinLinkGap = 2;

    public const string Pole = "pole";
    public const string Strut = "strut";
    public const string Ground = "ground";

    /// <summary>R / L jaw plate part names of the current robot (<see cref="RobotDefinition.Current"/>).</summary>
    public static string[] RGripPlates => RobotDefinition.Current.R.Plates;
    public static string[] LGripPlates => RobotDefinition.Current.L.Plates;

    /// <summary>Motus world ← viewer world (Rx(+90°)).</summary>
    public static readonly double[] ViewerToMotus = Transforms.FromAxisAngle(1, 0, 0, Math.PI / 2);

    public UrdfRobot Urdf { get; }
    public RobotModel Model { get; }
    public SerialJointChain Chain { get; }
    public IFkSolver Fk { get; }
    /// <summary>Motus world pose of the mount link (URDF <c>pole_hang</c>, optionally relocated by <see cref="SetHang"/>).</summary>
    public double[] MountWorld { get; private set; } = null!;
    /// <summary>Current L-grip hang in viewer coordinates (pole by default).</summary>
    public BambooIcdMotion.HangPose Hang { get; private set; } = BambooIcdMotion.HangPose.Pole;
    double[] _defaultMountWorld = null!;
    /// <summary>Box parts per URDF link (mount + link_1..link_5), for drawing and reporting.</summary>
    public IReadOnlyList<CellPart> Parts { get; }
    /// <summary>Joint offsets along viewer −Y (pole→θ1, θ1→θ2, …, θ5→jaw) read from the URDF.</summary>
    public double[] Seg { get; }
    /// <summary>Joint limits (degrees) read from the URDF.</summary>
    public (double Min, double Max)[] LimitsDeg { get; }
    /// <summary>Robot (grippers, chain) this cell was loaded with.</summary>
    public RobotDefinition Robot { get; }
    /// <summary>Length of the strut (bamboo cane) this cell picks, holds and places (metres).</summary>
    public double StrutLen { get; }

    private readonly IReadOnlyList<LinkCollisionGeometry> _mountGeometry;
    private readonly List<double[]> _strutVerts;
    private readonly List<int> _strutIdx;
    private readonly CollisionObject _poleObj;
    private readonly CollisionObject _groundObj;
    private readonly List<CollisionObject> _groundPads = new();
    /// <summary>When non-empty, Motus uses these pads instead of the full ground slab (bridge void).</summary>
    public IReadOnlyList<(double X, double Z, double Half)> AnchorPads { get; private set; } = Array.Empty<(double, double, double)>();
    /// <summary>
    /// When false, Motus omits the horizontal support-pole collider ( /bamboo-truss: start dock only,
    /// no hang rod). Default true for /bamboo.
    /// </summary>
    public bool IncludePole { get; set; } = true;
    private readonly Dictionary<(int gR, bool held, (double, double, double, double, double, double, double) off, double len), RobotMeshCollisionChecker> _checkers = new();
    private readonly System.Collections.Concurrent.ConcurrentDictionary<double, (List<double[]> Verts, List<int> Idx)> _strutMeshes = new();

    public sealed record CellPart(string Name, string Link, double[] Size, double[] Pos);

    /// <summary>
    /// Strut placement in viewer coordinates: centre, pitch about X, then yaw about viewer Y (degrees).
    /// Pose = T(p)·Ry(yaw)·Rx(pitch); the strut axis is local Z, i.e. Ry(yaw)·(0, −sin pitch, cos pitch).
    /// </summary>
    public readonly record struct StrutPlacement(double X, double Y, double Z, double PitchDeg, double YawDeg = 0)
    {
        /// <summary>Unit strut axis in viewer coordinates.</summary>
        public (double X, double Y, double Z) Axis => BambooIcdMotion.StrutAxis(PitchDeg, YawDeg);
    }

    private BambooIcdCell(UrdfRobot urdf, XElement root, double strutLength, RobotDefinition robot)
    {
        if (!(strutLength > 2 * StrutRadius)) throw new ArgumentOutOfRangeException(nameof(strutLength));
        StrutLen = strutLength;
        Urdf = urdf;
        Model = urdf.ToModel();
        Chain = urdf.Chain;
        Fk = KinematicsResolver.CreateFkSolver(urdf.Preset, urdf.Chain);

        var tree = urdf.Tree ?? throw new InvalidOperationException("bamboo URDF: kinematic tree missing.");
        KinematicJoint? hang = null;
        foreach (var j in tree.Joints)
            if (string.Equals(tree.Links[j.ChildLinkIndex].Name, robot.L.Link, StringComparison.OrdinalIgnoreCase)) hang = j;
        if (hang is null) throw new InvalidOperationException($"bamboo URDF: no joint into '{robot.L.Link}'.");
        _defaultMountWorld = Transforms.FromRpy(hang.OriginX, hang.OriginY, hang.OriginZ, hang.Roll, hang.Pitch, hang.Yaw);
        MountWorld = (double[])_defaultMountWorld.Clone();
        Hang = BambooIcdMotion.HangPose.Pole;
        _mountKey = MountKeyOf(MountWorld);

        _mountGeometry = UrdfCollisionLoader.Load(root, new[] { robot.L.Link }, ".")?.Links
                         ?? throw new InvalidOperationException("bamboo URDF: mount has no collision.");

        var parts = new List<CellPart>();
        foreach (var g in _mountGeometry) parts.Add(ToPart(g.LocalGeometry, robot.L.Link));
        foreach (var g in Model.CollisionModel?.Links ?? Array.Empty<LinkCollisionGeometry>())
            parts.Add(ToPart(g.LocalGeometry, g.LinkName));
        Parts = parts;

        Robot = robot;
        (Seg, LimitsDeg) = robot.ReadChain(tree);

        (_strutVerts, _strutIdx) = CylinderMesh(StrutRadius, StrutLen, StrutSegments, alongZ: true);
        var (pv, pi) = CylinderMesh(PoleRadius, PoleLength, PoleSegments, alongZ: false);
        // viewer: pole.rotation.z = 90°, position (0, POLE_Y, 0)
        var poleViewer = Transforms.Multiply(
            Transforms.FromFrame(new Frame(0, BambooIcdMotion.PoleY, 0)),
            Transforms.FromAxisAngle(0, 0, 1, Math.PI / 2));
        _poleObj = CollisionObject.Mesh(Pole, ViewerPoseToMotus(poleViewer), pv, pi);
        _groundObj = CollisionObject.Box(Ground, new Frame(0, 0, -GroundThickness / 2),
            GroundSize / 2, GroundSize / 2, GroundThickness / 2);
    }

    /// <param name="urdfXml">bamboo_icd.urdf contents.</param>
    /// <param name="strutLength">Strut (cane) length for this cell; defaults to the ICD strut (<see cref="StrutLength"/>).</param>
    /// <param name="robot">Grippers and chain (default <see cref="RobotDefinition.Current"/>).</param>
    public static BambooIcdCell Load(string urdfXml, double strutLength = StrutLength, RobotDefinition? robot = null)
    {
        robot ??= RobotDefinition.Current;
        var doc = XDocument.Parse(urdfXml);
        var urdf = UrdfRobotLoader.Load(doc, new UrdfLoadOptions { BaseLink = robot.BaseLink, TipLink = robot.R.Link });
        return new BambooIcdCell(urdf, doc.Root!, strutLength, robot) { _urdfXml = urdfXml };
    }

    public static BambooIcdCell LoadFile(string path, double strutLength = StrutLength) =>
        Load(File.ReadAllText(path), strutLength);

    /// <summary>
    /// Relocate the L-grip hang in viewer space (translation only, /bamboo pole hang). Updates mount collision and
    /// the Motus base so FK/collision match <see cref="BambooIcdMotion.FkJaw"/> with the same hang.
    /// </summary>
    public void SetHang(BambooIcdMotion.HangPose hang)
    {
        // Scan / viewer call this per sample; an unchanged hang must keep the Motus scene + checker caches.
        if (hang == Hang && _mountIsHang) return;
        Hang = hang;
        _mountIsHang = true;
        // Motus delta: viewer (x,y,z) → Motus (x,−z,y); default hang Motus (0,0,PoleY).
        var dx = hang.X;
        var dy = -hang.Z;
        var dz = hang.Y - BambooIcdMotion.PoleY;
        var delta = Transforms.FromFrame(new Frame(dx, dy, dz));
        MountWorld = Transforms.Multiply(delta, _defaultMountWorld);
        _mountKey = MountKeyOf(MountWorld);
        // Scenes and checkers are keyed by mount pose, so cached entries for other poses stay valid.
    }

    bool _mountIsHang = true;
    int _mountKey;

    /// <summary>Per-hold-state setup of <see cref="BambooTrussCollision.Contacts"/> on this cell (one thread per cell).</summary>
    internal BambooTrussCollision.MarginCache? MarginCache;

    /// <summary>
    /// Full-pose L-grip (URDF <c>mount</c>) frame in viewer coordinates (4×4 row-major; origin = L grasp centre,
    /// local Z = L slot axis). Brachiation: the mount is wherever the L-grip is — clamped on a fixed object (L-base)
    /// or carried by the arm (R-base, <c>W_R · T_LR(q)⁻¹</c>). Motus base, FK, mount collision and drawing all follow it.
    /// </summary>
    public void SetMountViewer(double[] viewerMount)
    {
        var m = Transforms.Multiply(ViewerToMotus, viewerMount);
        var key = MountKeyOf(m);
        if (!_mountIsHang && key == _mountKey && MountWorld is not null)
        {
            MountWorld = m; // within rounding: keep caches, but use the exact pose
            return;
        }
        _mountIsHang = false;
        MountWorld = m;
        _mountKey = key;
    }

    /// <summary>Current L-grip frame in viewer coordinates (inverse of <see cref="SetMountViewer"/>).</summary>
    public double[] MountViewer => Transforms.Multiply(Transforms.FromAxisAngle(1, 0, 0, -Math.PI / 2), MountWorld);

    static int MountKeyOf(double[] m)
    {
        var h = new HashCode();
        for (var i = 0; i < 12; i++) h.Add(Math.Round(m[i], i % 4 == 3 ? 6 : 7));
        return h.ToHashCode();
    }

    /// <summary>
    /// Use discrete ground pads (viewer XZ centres + half-extent) instead of the full slab — for
    /// /bamboo-truss so Motus has no earth between the two bridge anchors. Empty restores the slab.
    /// </summary>
    public void SetAnchorPads(IReadOnlyList<(double X, double Z, double Half)>? pads)
    {
        _groundPads.Clear();
        AnchorPads = pads ?? Array.Empty<(double, double, double)>();
        foreach (var (x, z, half) in AnchorPads)
        {
            // Viewer (x, 0, z) pad on y=0 → Motus box centred at (x, -z, -thickness/2).
            var (mx, my, mz) = ViewerToMotusPoint(x, -GroundThickness / 2, z);
            _groundPads.Add(CollisionObject.Box(
                $"{Ground}-pad-{_groundPads.Count}",
                new Frame(mx, my, mz),
                half, half, GroundThickness / 2));
        }
        _scenes.Clear();
        _checkers.Clear();
    }

    /// <summary>
    /// Motus <see cref="BaseFrame"/> that places the URDF <c>mount</c> at <see cref="MountWorld"/>
    /// (base = MountWorld · pole_hang⁻¹). Full pose: rotation included when the L-grip is not on the pole.
    /// </summary>
    public BaseFrame HangBaseFrame => new(Transforms.ToFrame(Transforms.Multiply(MountWorld, Transforms.Inverse(_defaultMountWorld))));

    private static CellPart ToPart(CollisionObject g, string link) =>
        new(g.Name, link,
            new[] { g.ExtentX * 2, g.ExtentY * 2, g.ExtentZ * 2 },
            new[] { g.Pose.X, g.Pose.Y, g.Pose.Z });

    public static Frame ViewerPoseToMotus(double[] viewerM) => Transforms.ToFrame(Transforms.Multiply(ViewerToMotus, viewerM));

    /// <summary>Viewer point → Motus point.</summary>
    public static (double X, double Y, double Z) ViewerToMotusPoint(double x, double y, double z) => (x, -z, y);

    /// <summary>Jaw-plate centre offset along jaw X for an opening in mm.</summary>
    public static double PlateShift(double openingMm) => openingMm / 1000.0 / 2 + 0.002;

    public static double[] RadFromDeg(IReadOnlyList<double> deg)
    {
        var q = new double[deg.Count];
        for (var i = 0; i < q.Length; i++) q[i] = deg[i] * Math.PI / 180.0;
        return q;
    }

    /// <summary>Three.js CylinderGeometry tessellation (side + fan caps); along local Y, or along Z after rotateX(90°).</summary>
    /// <param name="rings">
    /// Lengthwise subdivisions of the side wall (same surface, shorter triangles). A single 0.5 m sliver per facet
    /// defeats the BVH (every facet's box overlaps a nearby cane's), so long canes/posts use ~25 mm rings.
    /// </param>
    public static (List<double[]> Verts, List<int> Idx) CylinderMesh(double r, double h, int seg, bool alongZ, int rings = 0)
    {
        if (rings <= 0) rings = Math.Max(1, (int)Math.Ceiling(h / 0.025));
        var verts = new List<double[]>();
        var idx = new List<int>();
        double[] V(double x, double y, double z) => alongZ ? new[] { x, -z, y } : new[] { x, y, z };
        // Ring k (0 = top, rings = bottom), facet s: vertex index k * seg + s.
        for (var k = 0; k <= rings; k++)
        {
            var y = h / 2 - h * k / rings;
            for (var s = 0; s < seg; s++)
            {
                var th = 2 * Math.PI * s / seg;
                verts.Add(V(r * Math.Sin(th), y, r * Math.Cos(th)));
            }
        }
        var top = verts.Count; verts.Add(V(0, h / 2, 0));
        var bot = verts.Count; verts.Add(V(0, -h / 2, 0));
        for (var s = 0; s < seg; s++)
        {
            var s1 = (s + 1) % seg;
            for (var k = 0; k < rings; k++)
            {
                int a = k * seg + s, b = k * seg + s1, a1 = (k + 1) * seg + s, b1 = (k + 1) * seg + s1;
                idx.AddRange(new[] { a, a1, b1, a, b1, b });
            }
            idx.AddRange(new[] { top, s, s1 });
            idx.AddRange(new[] { bot, rings * seg + s1, rings * seg + s });
        }
        return (verts, idx);
    }

    /// <summary>Viewer pose T(p)·Ry(yaw)·Rx(pitch) of a strut placement → Motus world matrix.</summary>
    public static double[] PlacementWorld(StrutPlacement p) =>
        Transforms.Multiply(ViewerToMotus, Transforms.Multiply(
            Transforms.FromFrame(new Frame(p.X, p.Y, p.Z)),
            Transforms.Multiply(
                Transforms.FromAxisAngle(0, 1, 0, p.YawDeg * Math.PI / 180.0),
                Transforms.FromAxisAngle(1, 0, 0, p.PitchDeg * Math.PI / 180.0))));

    /// <summary>Strut mesh (scene obstacle) of <c>length</c> metres (null = <see cref="StrutLen"/>) at a Motus world pose.</summary>
    public CollisionObject StrutAt(double[] motusWorld, string? name = null, double? length = null) =>
        StrutShape(name ?? Strut, Transforms.ToFrame(motusWorld), length);

    CollisionObject StrutShape(string name, Frame pose, double? length = null)
    {
        if (length is not { } len || len == StrutLen) return CollisionObject.Mesh(name, pose, _strutVerts, _strutIdx);
        var (v, i) = _strutMeshes.GetOrAdd(len, l => CylinderMesh(StrutRadius, l, StrutSegments, alongZ: true));
        return CollisionObject.Mesh(name, pose, v, i);
    }

    /// <summary>Strut held in the R-grip at its true jaw-local offset (captured when the jaws close).</summary>
    public AttachedBody HeldStrut(Frame tcpLocal, double? length = null) =>
        new(Strut, tcpLocal, StrutShape(Strut, Frame.Identity, length), Strut);

    /// <summary>Motus world TCP (jaw) matrix from Motus FK.</summary>
    public double[] JawWorld(IReadOnlyList<double> qDeg) =>
        Fk.ComputeTcpTransform(RadFromDeg(qDeg), HangBaseFrame.Frame, Model.Preset.ToolFrame.Frame);

    /// <summary>
    /// Where the strut physically is through a motion. It rests on the ground at the pick object's location
    /// (the grasp plane's un-nudged origin — nudging a task plane moves the robot's aim, not the object).
    /// When the jaws close it is captured at its real jaw-local offset (no snapping to the jaw origin); when
    /// they open it stays exactly where the jaw left it. If the closed jaws would not enclose it, the grasp
    /// misses and the strut never leaves the ground.
    /// </summary>
    public sealed class StrutTrack
    {
        public required double[] Rest { get; init; }
        public Frame? HeldOffset { get; init; }
        public double[]? Released { get; init; }
        public string? Miss { get; init; }
        public bool Captured => HeldOffset is not null;
    }

    public StrutTrack TrackStrut(IReadOnlyList<BambooIcdMotion.MotionKey> keys, StrutPlacement rest)
    {
        var restM = PlacementWorld(rest);
        var close = keys.FirstOrDefault(k => k.Hold == 1);
        if (close is null) return new StrutTrack { Rest = restM };
        var jaw = JawWorld(close.Q);
        var offsetM = Transforms.Multiply(Transforms.Inverse(jaw), restM);
        // Offset in jaw frame (== viewer jaw group frame): plates span jaw-y [-5, +15] mm, jaw x ±(inner gap).
        var ox = offsetM[3]; var oy = offsetM[7]; var oz = offsetM[11];
        var axisZ = Math.Abs(offsetM[10]); // strut axis (local Z) · jaw Z
        var openInner = PlateShift(BambooIcdMotion.OpenJawMm(keys)) - 0.00225;
        string? miss = null;
        if (oy - StrutRadius > 0.015 || oy + StrutRadius < -0.005)
            miss = $"grasp misses strut (strut axis {oy * 1000:F1} mm from jaw along jaw Y)";
        else if (Math.Abs(ox) + StrutRadius > openInner)
            miss = $"grasp misses strut (strut {ox * 1000:F1} mm off jaw centre)";
        else if (axisZ < Math.Cos(20 * Math.PI / 180) || Math.Abs(oz) > StrutLen / 2)
            miss = "grasp misses strut (jaw not across the strut)";
        if (miss is not null) return new StrutTrack { Rest = restM, Miss = miss };

        var offset = Transforms.ToFrame(offsetM);
        var open = keys.FirstOrDefault(k => k.Hold == 2);
        var released = open is null ? null : Transforms.Multiply(JawWorld(open.Q), offsetM);
        return new StrutTrack { Rest = restM, HeldOffset = offset, Released = released };
    }

    /// <summary>Motus world strut pose for one sample.</summary>
    public double[] StrutWorld(StrutTrack track, int hold, IReadOnlyList<double> qDeg)
    {
        if (hold == 1 && track.HeldOffset is { } off)
            return Transforms.Multiply(JawWorld(qDeg), Transforms.FromFrame(off));
        if (hold == 2 && track.Released is { } rel) return rel;
        return track.Rest;
    }

    /// <summary>Motus world matrix → viewer position + quaternion (x, y, z, qx, qy, qz, qw) for viewer.js.</summary>
    public static double[] ToViewerPose(double[] motusWorld)
    {
        var v = Transforms.Multiply(Transforms.FromAxisAngle(1, 0, 0, -Math.PI / 2), motusWorld);
        var f = Transforms.ToFrame(v);
        return new[] { f.X, f.Y, f.Z, f.Qx, f.Qy, f.Qz, f.Qw };
    }

    /// <summary>Fixed mount parts (base tube, L-grip body/rail/jaws at <paramref name="gLmm"/>) as world scene boxes.</summary>
    public IEnumerable<CollisionObject> MountObjects(double gLmm)
    {
        foreach (var g in _mountGeometry)
        {
            var local = g.LocalGeometry;
            var pose = local.Pose;
            var li = Array.IndexOf(LGripPlates, local.Name);
            if (li >= 0) pose = new Frame((li == 0 ? -1 : 1) * PlateShift(gLmm), pose.Y, pose.Z, pose.Qw, pose.Qx, pose.Qy, pose.Qz);
            var world = Transforms.ToFrame(Transforms.Multiply(MountWorld, Transforms.FromFrame(pose)));
            yield return CollisionObject.Box(local.Name, world, local.ExtentX, local.ExtentY, local.ExtentZ);
        }
    }

    /// <summary>
    /// Scene for one motion sample: pole, ground slab, mount parts, and the strut unless it is held
    /// (then it rides on the checker as an <see cref="AttachedBody"/>). <paramref name="gripping"/> allows only
    /// the two R-grip jaw plates to touch the strut (the clamp contact); neck, rail, carriage and links still collide.
    /// </summary>
    public CollisionScene Scene(StrutTrack track, int hold, bool gripping, double gLmm, IReadOnlyList<double> qDeg,
        IReadOnlyList<(string Name, StrutPlacement Pose)>? extras = null)
    {
        // Scenes only depend on (track, hold, gripping, gL, extras): the strut is static unless held, and held = attached.
        var extraKey = extras is null || extras.Count == 0
            ? 0
            : extras.Aggregate(0, (acc, e) => HashCode.Combine(acc, e.Name,
                Math.Round(e.Pose.X, 5), Math.Round(e.Pose.Y, 5), Math.Round(e.Pose.Z, 5), Math.Round(e.Pose.PitchDeg, 3), Math.Round(e.Pose.YawDeg, 3)));
        // Mount collision moves with the hang (brachiation), so the hang is part of the scene key.
        var key = (track, hold, gripping, (int)Math.Round(gLmm * 10), HashCode.Combine(extraKey, _mountKey));
        if (_scenes.TryGetValue(key, out var cached)) return cached;
        if (_scenes.Count > 64) _scenes.Clear();
        return _scenes[key] = BuildScene(track, hold, gripping, gLmm, qDeg, extras);
    }

    private readonly Dictionary<(StrutTrack, int, bool, int, int), CollisionScene> _scenes = new();

    private CollisionScene BuildScene(StrutTrack track, int hold, bool gripping, double gLmm, IReadOnlyList<double> qDeg,
        IReadOnlyList<(string Name, StrutPlacement Pose)>? extras)
    {
        var objects = new List<CollisionObject>();
        if (IncludePole) objects.Add(_poleObj);
        if (_groundPads.Count > 0) objects.AddRange(_groundPads);
        else objects.Add(_groundObj);
        objects.AddRange(MountObjects(gLmm));
        var held = hold == 1 && track.Captured;
        if (!held) objects.Add(StrutAt(StrutWorld(track, hold, qDeg)));
        if (extras is not null)
            foreach (var (name, pose) in extras)
                objects.Add(StrutAt(PlacementWorld(pose), name));

        var allowed = new List<(string, string)>
        {
            // θ1 housing is journaled in the base tube (the θ1 joint itself).
            ("θ1", "base tube"),
            // L-grip opened on one side (differs from the ICD URDF): its carriage sits in the joint-1 housing.
            ("θ1", "L-grip body"),
        };
        if (gripping)
        {
            foreach (var plate in RGripPlates) allowed.Add((plate, Strut));
            // Long uprights (truss 0.5 m) extend past the jaw plates into the grip body while clamped;
            // allow the grip-corridor (neck/rail/carriage) the same way the plates are allowed.
            if (StrutLen > 0.35)
            {
                allowed.Add(("neck", Strut));
                allowed.Add(("R-grip rail", Strut));
                allowed.Add(("R-grip carriage", Strut));
            }
        }
        return new CollisionScene(objects, allowed);
    }

    /// <summary>Checker for an R-grip opening (jaw plates moved to match the drawing) and optional held strut.</summary>
    public RobotMeshCollisionChecker Checker(double gRmm, Frame? heldOffset, double? heldLength = null)
    {
        // Keyed by the exact held offset, and the base is set to the exact current mount on every call: the checker's
        // geometry no longer depends on which pose first created it (was: rounded keys, first-seen base / offset).
        var offKey = heldOffset is { } o ? (o.X, o.Y, o.Z, o.Qw, o.Qx, o.Qy, o.Qz) : default;
        var key = ((int)Math.Round(gRmm * 10), heldOffset is not null, offKey, heldOffset is null ? 0 : heldLength ?? StrutLen);
        if (_checkers.TryGetValue(key, out var c)) { c.SetBase(HangBaseFrame); return c; }
        var baseModel = Model.CollisionModel!;
        var links = baseModel.Links.Select(l =>
        {
            var pi = Array.IndexOf(RGripPlates, l.LocalGeometry.Name);
            if (pi < 0) return l;
            var g = l.LocalGeometry;
            var p = g.Pose;
            var moved = CollisionObject.Box(g.Name,
                new Frame((pi == 0 ? -1 : 1) * PlateShift(key.Item1 / 10.0), p.Y, p.Z, p.Qw, p.Qx, p.Qy, p.Qz),
                g.ExtentX, g.ExtentY, g.ExtentZ);
            return new LinkCollisionGeometry(l.LinkIndex, l.LinkName, moved);
        }).ToList();
        var model = Model.WithTool(null, HangBaseFrame);
        model = new RobotModel(model.Preset, new RobotCollisionModel(links), Urdf.JointNames);
        var attached = heldOffset is { } off ? new[] { HeldStrut(off, heldLength) } : Array.Empty<AttachedBody>();
        c = new RobotMeshCollisionChecker(model, Chain, attached, SelfCollisionMinLinkGap);
        c.SetBase(HangBaseFrame);
        if (_checkers.Count > 512) _checkers.Clear();
        _checkers[key] = c;
        return c;
    }

    // ---------- Brachiation / general-pose queries (/bamboo-truss) ----------

    /// <summary>Ground collision objects currently in use (pads when set, else the full slab).</summary>
    public IReadOnlyList<CollisionObject> GroundObjects =>
        _groundPads.Count > 0 ? _groundPads : new[] { _groundObj };

    /// <summary>
    /// Ground pads as named rectangles (viewer XZ centre + half extents). Replaces <see cref="SetAnchorPads"/> pads;
    /// /bamboo-truss uses one pad per anchor (A, D), per stake and under the stock feed — no earth elsewhere.
    /// </summary>
    public void SetGroundPads(IReadOnlyList<(string Name, double X, double Z, double HalfX, double HalfZ)> pads)
    {
        _groundPads.Clear();
        AnchorPads = pads.Select(p => (p.X, p.Z, Math.Max(p.HalfX, p.HalfZ))).ToList();
        Pads = pads.ToList();
        foreach (var (name, x, z, hx, hz) in pads)
        {
            var (mx, my, mz) = ViewerToMotusPoint(x, -GroundThickness / 2, z);
            // viewer X half → Motus X, viewer Z half → Motus Y.
            _groundPads.Add(CollisionObject.Box(name, new Frame(mx, my, mz), hx, hz, GroundThickness / 2));
        }
        _scenes.Clear();
        _checkers.Clear();
    }

    /// <summary>Named ground pads (viewer) from <see cref="SetGroundPads"/>, for drawing.</summary>
    public IReadOnlyList<(string Name, double X, double Z, double HalfX, double HalfZ)> Pads { get; private set; } =
        Array.Empty<(string, double, double, double, double)>();

    /// <summary>Vertical post (cylinder along viewer Y from <paramref name="y0"/> to <paramref name="y1"/>) as a Motus mesh.</summary>
    public static CollisionObject PostAt(string name, double x, double z, double y0, double y1, double radius, int segments = StrutSegments)
    {
        var (v, i) = CylinderMesh(radius, y1 - y0, segments, alongZ: false);
        return CollisionObject.Mesh(name, ViewerPoseToMotus(Transforms.FromFrame(new Frame(x, (y0 + y1) / 2, z))), v, i);
    }

    /// <summary>Axis-aligned box (viewer centre + half extents) as a Motus object.</summary>
    public static CollisionObject BoxAt(string name, double x, double y, double z, double hx, double hy, double hz)
    {
        var (mx, my, mz) = ViewerToMotusPoint(x, y, z);
        // viewer X → Motus X, viewer Z → Motus Y, viewer Y → Motus Z.
        return CollisionObject.Box(name, new Frame(mx, my, mz), hx, hz, hy);
    }

    /// <summary>Strut mesh at a viewer placement (scene obstacle).</summary>
    public CollisionObject StrutAtPlacement(StrutPlacement p, string name) => StrutAt(PlacementWorld(p), name);

    /// <summary>
    /// All Motus contacts for one pose of the free-standing two-gripper arm at the current mount pose
    /// (<see cref="SetMountViewer"/>): robot links + R-grip + held cane vs <paramref name="environment"/> and the
    /// L-grip/mount parts, self, and — new for brachiation — the L-grip/mount parts vs <paramref name="environment"/>
    /// (Motus exact narrow phase), so a moving L-grip is checked as physically as the R-grip.
    /// <paramref name="allowed"/> lists the only permitted touches (a gripper's jaw plates on the object it clamps).
    /// </summary>
    public IReadOnlyList<CollisionContact> PoseContacts(
        IReadOnlyList<double> qDeg, double gRmm, double gLmm, Frame? heldOffset,
        IReadOnlyList<CollisionObject> environment, IReadOnlyList<(string A, string B)> allowed, int maxContacts = 32,
        double? heldLength = null)
    {
        // The scene (environment + mount parts at the current mount pose and jaw, allowed pairs) is rebuilt only when one
        // of those changes; with a static mount consecutive poses share it (same objects, so the same verdicts).
        // Two slots: the clearance-margin check alternates pass-1 and pass-2 environments on every pose, so the other
        // slot usually holds the scene it needs (same exact key match, so the same objects and verdicts).
        if (!RobotMeshCollisionChecker.ReferencePath && _sceneKey is not null && !_sceneKey.Matches(MountWorld, gLmm, environment, allowed, 0) &&
            _altSceneKey is not null && _altSceneKey.Matches(MountWorld, gLmm, environment, allowed, 0))
        {
            (_sceneKey, _altSceneKey) = (_altSceneKey, _sceneKey);
            (_scene, _altScene) = (_altScene, _scene);
            (_sceneAllow, _altSceneAllow) = (_altSceneAllow, _sceneAllow);
        }
        else if (RobotMeshCollisionChecker.ReferencePath || _sceneKey is null || !_sceneKey.Matches(MountWorld, gLmm, environment, allowed, 0))
        {
            (_altSceneKey, _altScene, _altSceneAllow) = (_sceneKey, _scene, _sceneAllow);
            var key = new MountMemoKey(MountWorld, gLmm, environment, allowed, 0);
            var objects = new List<CollisionObject>(environment.Count + 6);
            objects.AddRange(environment);
            objects.AddRange(MountObjects(gLmm));
            var allowList = new List<(string, string)>(allowed.Count + 2) { };
            allowList.AddRange(Robot.MechanismContacts);
            foreach (var a in allowed) allowList.Add((a.A, a.B));
            _scene = new CollisionScene(objects, allowList);
            _sceneAllow = allowList;
            _sceneKey = key;
        }
        var scene = _scene!;
        var allow = _sceneAllow!;
        var contacts = new List<CollisionContact>(Checker(gRmm, heldOffset, heldLength).FindContacts(new JointState(RadFromDeg(qDeg)), scene, maxContacts));
        if (contacts.Count < maxContacts)
            contacts.AddRange(MountEnvironmentContacts(gLmm, environment, allow));
        return contacts;
    }

    string? _urdfXml;

    /// <summary>
    /// An independent cell with the same robot, mount and strut (own collision caches), for checking poses on another
    /// thread with <see cref="BambooTrussCollision.Contacts"/>: the environment is passed in, so the answers are
    /// identical. Null when this cell was not loaded from URDF text.
    /// </summary>
    public BambooIcdCell? CollisionTwin() => _urdfXml is null ? null : Load(_urdfXml, StrutLen, Robot);

    MountMemoKey? _sceneKey;
    CollisionScene? _scene;
    List<(string, string)>? _sceneAllow;
    MountMemoKey? _altSceneKey;
    CollisionScene? _altScene;
    List<(string, string)>? _altSceneAllow;

    public bool PoseClear(IReadOnlyList<double> qDeg, double gRmm, double gLmm, Frame? heldOffset,
        IReadOnlyList<CollisionObject> environment, IReadOnlyList<(string A, string B)> allowed) =>
        PoseContacts(qDeg, gRmm, gLmm, heldOffset, environment, allowed, 1).Count == 0;

    sealed class NoInnerCollision : IBaseFrameCollisionChecker
    {
        public static readonly NoInnerCollision Instance = new();
        public bool IsCollisionFree(JointState state, CollisionScene scene) => true;
        public bool IsCollisionFree(JointState state, CollisionScene scene, BaseFrame baseFrame) => true;
        public bool SegmentCollisionFree(JointState from, JointState to, CollisionScene scene, double configurationStep) => true;
    }

    readonly Dictionary<(long gL, string part), BaseFrameAttachCollisionChecker> _mountPartCheckers = new();
    readonly Dictionary<CollisionObject, (double X, double Y, double Z, double R)> _objSpheres = new(ReferenceEqualityComparer.Instance);

    (double X, double Y, double Z, double R) BoundingSphere(CollisionObject o)
    {
        if (_objSpheres.TryGetValue(o, out var bs)) return bs;
        double r;
        if (o.Shape == CollisionShape.Mesh && o.MeshVertices is { } verts)
            r = verts.Max(v => Math.Sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]));
        else if (o.Shape == CollisionShape.Box)
            r = Math.Sqrt(o.ExtentX * o.ExtentX + o.ExtentY * o.ExtentY + o.ExtentZ * o.ExtentZ);
        else if (o.Shape == CollisionShape.Sphere) r = o.ExtentX;
        else if (o.Shape == CollisionShape.Capsule) r = o.ExtentX + o.ExtentY;
        else r = double.MaxValue;
        if (_objSpheres.Count > 4096) _objSpheres.Clear();
        return _objSpheres[o] = (o.Pose.X, o.Pose.Y, o.Pose.Z, r);
    }

    /// <summary>L-grip / base tube parts at <see cref="MountWorld"/> vs the environment (exact Motus narrow phase).</summary>
    public IReadOnlyList<CollisionContact> MountEnvironmentContacts(double gLmm, IReadOnlyList<CollisionObject> environment,
        IReadOnlyList<(string A, string B)> allowed)
    {
        // Exact memo: the answer is a pure function of the mount pose (bitwise), the jaw value (bitwise), the obstacle
        // instances (immutable, by reference), the allowed pairs and the part checkers in use (generation). While the
        // L-grip is the clamped base the mount does not move, so almost every pose reuses the previous answer.
        if (RobotMeshCollisionChecker.ReferencePath) return MountEnvironmentContactsCore(gLmm, environment, allowed);
        if (_lastMountKey is not null && _lastMountKey.Matches(MountWorld, gLmm, environment, allowed, _mountCheckerGeneration)) return _lastMountRes!;
        // Second slot: the clearance-margin check alternates the pass-1 and pass-2 environments (as in PoseContacts).
        if (_prevMountKey is not null && _prevMountKey.Matches(MountWorld, gLmm, environment, allowed, _mountCheckerGeneration))
        {
            (_lastMountKey, _prevMountKey) = (_prevMountKey, _lastMountKey);
            (_lastMountRes, _prevMountRes) = (_prevMountRes, _lastMountRes);
            return _lastMountRes!;
        }
        var key = new MountMemoKey(MountWorld, gLmm, environment, allowed, _mountCheckerGeneration);
        if (!_mountMemo.TryGetValue(key, out var res))
        {
            res = MountEnvironmentContactsCore(gLmm, environment, allowed).ToArray();
            if (_mountMemo.Count > 4096) _mountMemo.Clear();
            _mountMemo[key] = res;
        }
        (_prevMountKey, _prevMountRes) = (_lastMountKey, _lastMountRes);
        _lastMountKey = key; _lastMountRes = res;
        return res;
    }

    readonly Dictionary<MountMemoKey, CollisionContact[]> _mountMemo = new();
    MountMemoKey? _lastMountKey;
    CollisionContact[]? _lastMountRes;
    MountMemoKey? _prevMountKey;
    CollisionContact[]? _prevMountRes;
    int _mountCheckerGeneration;

    sealed class MountMemoKey : IEquatable<MountMemoKey>
    {
        readonly long[] _pose = new long[16];
        readonly long _g;
        readonly CollisionObject[] _env;
        readonly (string A, string B)[] _allowed;
        readonly int _gen, _hash;

        public MountMemoKey(double[] mount, double gLmm, IReadOnlyList<CollisionObject> env, IReadOnlyList<(string A, string B)> allowed, int gen)
        {
            var h = new HashCode();
            for (var i = 0; i < 16; i++) { _pose[i] = BitConverter.DoubleToInt64Bits(mount[i]); h.Add(_pose[i]); }
            _g = BitConverter.DoubleToInt64Bits(gLmm); h.Add(_g);
            _env = env.ToArray();
            foreach (var o in _env) h.Add(System.Runtime.CompilerServices.RuntimeHelpers.GetHashCode(o));
            _allowed = allowed.ToArray();
            foreach (var a in _allowed) { h.Add(a.A); h.Add(a.B); }
            _gen = gen; h.Add(gen);
            _hash = h.ToHashCode();
        }

        /// <summary>Same inputs as this key (no allocation): bitwise pose / jaw, same instances, same pair strings.</summary>
        public bool Matches(double[] mount, double gLmm, IReadOnlyList<CollisionObject> env, IReadOnlyList<(string A, string B)> allowed, int gen)
        {
            if (gen != _gen || BitConverter.DoubleToInt64Bits(gLmm) != _g || env.Count != _env.Length || allowed.Count != _allowed.Length) return false;
            for (var i = 0; i < 16; i++) if (BitConverter.DoubleToInt64Bits(mount[i]) != _pose[i]) return false;
            for (var i = 0; i < _env.Length; i++) if (!ReferenceEquals(env[i], _env[i])) return false;
            for (var i = 0; i < _allowed.Length; i++)
                if (!string.Equals(allowed[i].A, _allowed[i].A, StringComparison.Ordinal) || !string.Equals(allowed[i].B, _allowed[i].B, StringComparison.Ordinal)) return false;
            return true;
        }

        public override int GetHashCode() => _hash;
        public override bool Equals(object? obj) => obj is MountMemoKey k && Equals(k);
        public bool Equals(MountMemoKey? k)
        {
            if (k is null || k._hash != _hash || k._g != _g || k._gen != _gen || k._env.Length != _env.Length || k._allowed.Length != _allowed.Length) return false;
            if (!k._pose.AsSpan().SequenceEqual(_pose)) return false;
            for (var i = 0; i < _env.Length; i++) if (!ReferenceEquals(k._env[i], _env[i])) return false;
            for (var i = 0; i < _allowed.Length; i++)
                if (!string.Equals(k._allowed[i].A, _allowed[i].A, StringComparison.Ordinal) || !string.Equals(k._allowed[i].B, _allowed[i].B, StringComparison.Ordinal)) return false;
            return true;
        }
    }

    List<CollisionContact> MountEnvironmentContactsCore(double gLmm, IReadOnlyList<CollisionObject> environment,
        IReadOnlyList<(string A, string B)> allowed)
    {
        var result = new List<CollisionContact>();
        if (environment.Count == 0) return result;
        var baseFrame = new BaseFrame(Transforms.ToFrame(MountWorld));
        var mx = MountWorld[3]; var my = MountWorld[7]; var mz = MountWorld[11];
        const double mountRadius = 0.05; // every mount part lies within 5 cm of the mount origin
        // Keyed by the exact jaw value: the plates sit where gLmm puts them (as in MountObjects), independent of the
        // order poses are checked in (a 0.1 mm bucket made the plate pose depend on the first value seen).
        var gKey = BitConverter.DoubleToInt64Bits(gLmm);
        foreach (var g in _mountGeometry)
        {
            var local = g.LocalGeometry;
            if (!_mountPartCheckers.TryGetValue((gKey, local.Name), out var chk))
            {
                var pose = local.Pose;
                var li = Array.IndexOf(LGripPlates, local.Name);
                if (li >= 0) pose = new Frame((li == 0 ? -1 : 1) * PlateShift(gLmm), pose.Y, pose.Z, pose.Qw, pose.Qx, pose.Qy, pose.Qz);
                var body = new AttachedBody(local.Name, pose,
                    CollisionObject.Box(local.Name, Frame.Identity, local.ExtentX, local.ExtentY, local.ExtentZ));
                chk = new BaseFrameAttachCollisionChecker(NoInnerCollision.Instance, new[] { body });
                if (_mountPartCheckers.Count > 8192) { _mountPartCheckers.Clear(); _mountCheckerGeneration++; }
                _mountPartCheckers[(gKey, local.Name)] = chk;
            }
            foreach (var obj in environment)
            {
                var (ox, oy, oz, orad) = BoundingSphere(obj);
                var dx = ox - mx; var dy = oy - my; var dz = oz - mz;
                if (orad < 1e6 && dx * dx + dy * dy + dz * dz > (orad + mountRadius) * (orad + mountRadius)) continue;
                if (allowed.Any(a => (a.A == local.Name && a.B == obj.Name) || (a.B == local.Name && a.A == obj.Name))) continue;
                var one = new CollisionScene(new[] { obj });
                if (!chk.IsCollisionFree(JointState.Wrap(new double[5]), one, baseFrame))
                    result.Add(new CollisionContact(local.Name, obj.Name, CollisionContactKind.Scene, "mount", null));
            }
        }
        return result;
    }

    /// <summary>Gripping = R-grip closed on a captured strut, or closing/opening around it.</summary>
    public bool IsGripping(StrutTrack track, int hold, string label) =>
        track.Captured && (
            hold == 1
            || label is "Close" or "Open" or "Depart" or "Clear" or "Release" or "Swing" or "Pitch" or "Lift" or "Hold" or "Lower"
            || (StrutLen > 0.35 && hold == 2 && label is "Retract"));

    /// <summary>All Motus contacts for one pose. Empty = clear.</summary>
    public IReadOnlyList<CollisionContact> Contacts(
        IReadOnlyList<double> qDeg, double gRmm, double gLmm, int hold, string label, StrutTrack track,
        IReadOnlyList<(string Name, StrutPlacement Pose)>? extras = null, int maxContacts = 32)
    {
        var scene = Scene(track, hold, IsGripping(track, hold, label), gLmm, qDeg, extras);
        var checker = Checker(gRmm, hold == 1 ? track.HeldOffset : null);
        return checker.FindContacts(new JointState(RadFromDeg(qDeg)), scene, maxContacts);
    }

    public bool IsClear(IReadOnlyList<double> qDeg, double gRmm, double gLmm, int hold, string label, StrutTrack track,
        IReadOnlyList<(string Name, StrutPlacement Pose)>? extras = null)
    {
        var scene = Scene(track, hold, IsGripping(track, hold, label), gLmm, qDeg, extras);
        return Checker(gRmm, hold == 1 ? track.HeldOffset : null).IsCollisionFree(new JointState(RadFromDeg(qDeg)), scene);
    }

    /// <summary>Motus FK: jaw (TCP) origin in viewer coordinates.</summary>
    public (double X, double Y, double Z) JawViewer(IReadOnlyList<double> qDeg)
    {
        var tcp = Fk.ComputeTcp(new JointState(RadFromDeg(qDeg)), HangBaseFrame, Model.Preset.ToolFrame).Tcp;
        return (tcp.X, tcp.Z, -tcp.Y);
    }

    /// <summary>Where the pick object lies: the first pick task's grasp plane at its un-nudged origin.</summary>
    public static StrutPlacement StrutRest(IReadOnlyList<BambooIcdMotion.TaskEdit> tasks)
    {
        var p = tasks.FirstOrDefault(t => t.Identity == "pick")?.Planes.FirstOrDefault(x => x.Name == "grasp");
        return p is null
            ? new StrutPlacement(BambooIcdMotion.Pick.X, BambooIcdMotion.Pick.Y, BambooIcdMotion.Pick.Z, 0)
            : new StrutPlacement(p.X, p.Y0, p.Z, p.PitchDeg);
    }

    /// <summary>JSON-friendly cell description for viewer.js (parts + environment), so drawing == collision.</summary>
    private TreeForwardKinematics? _displayFk;
    private int[]? _displaySlots;
    private double[][]? _displayWorld;

    // Absolute viewer matrices, including the moving mount for R-base truss steps.
    public object DisplayPose(double[] degrees, double leftMm, double rightMm, double[]? mount = null)
    {
        var tree = Urdf.Tree!;
        var fk = _displayFk ??= new TreeForwardKinematics(tree);
        var slots = _displaySlots ??= fk.BindDrivers(Urdf.JointNames);
        var world = _displayWorld ??= tree.Links.Select(_ => new double[16]).ToArray();
        var q = RadFromDeg(degrees);
        fk.ComputeLinkTransformsInto(slots.Select(i => q[i]).ToArray(), world);
        var basis = Transforms.Multiply(mount ?? MountViewer,
            Transforms.Inverse(world[tree.IndexOfLink(Robot.L.Link)]));
        return new {
            links = tree.Links.Select((link, i) => (link.Name, Matrix: Transforms.Multiply(basis, world[i])))
                .ToDictionary(pair => pair.Name, pair => pair.Matrix),
            left = PlateShift(leftMm), right = PlateShift(rightMm)
        };
    }

    public object CellDescription() => new
    {
        seg = Seg,
        poleY = BambooIcdMotion.PoleY,
        includePole = IncludePole,
        pole = new { radius = PoleRadius, length = PoleLength, segments = PoleSegments },
        strut = new { radius = StrutRadius, length = StrutLen, segments = StrutSegments },
        ground = new
        {
            size = GroundSize,
            pads = _groundPads.Count == 0
                ? null
                : AnchorPads.Select(p => new { x = p.X, z = p.Z, half = p.Half }).ToArray()
        },
        parts = Parts.Select(p => new { name = p.Name, link = p.Link, size = p.Size, pos = p.Pos })
    };

    public static string Describe(IEnumerable<CollisionContact> contacts) =>
        string.Join(", ", contacts.Select(c => $"{c.BodyA} ↔ {c.BodyB}").Distinct());
}
