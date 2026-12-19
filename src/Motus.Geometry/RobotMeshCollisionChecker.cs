using Motus.Core;

namespace Motus.Geometry;

/// <summary>Collision checker using per-link robot geometry when available; sphere fallback otherwise.</summary>
public sealed class RobotMeshCollisionChecker : ICollisionChecker, ICollisionContactReporter
{
    private readonly IFkSolver _fk;
    private readonly int? _jointCount;
    private BaseFrame _base;
    private readonly ToolFrame _tool;
    private readonly RobotCollisionModel? _robotCollision;
    private readonly SphereCollisionChecker _fallback;
    private readonly IReadOnlyList<AttachedBody> _attached;
    private readonly Dictionary<int, BvhNode> _meshBvhCache = new();
    private readonly CollisionQueryScratch _scratch = new();
    private readonly List<LinkCollisionEntry> _links = new();
    private readonly LinkCollisionEntry? _toolEntry;
    private readonly List<(AttachedBody body, LinkCollisionEntry entry)> _attachEntries = new();
    private double[]? _segmentQ;
    private JointState? _segmentState;
    private double[][]? _linkMats;
    private SerialForwardKinematics.LinkTransformScratch? _serialLinkScratch;
    private readonly double[] _baseM;

    /// <summary>Move the robot base (exact pose for every later query; nothing cached depends on it).</summary>
    public void SetBase(BaseFrame baseFrame)
    {
        _base = baseFrame;
        Transforms.FromFrameInto(_baseM, baseFrame.Frame);
    }
    private int _sceneFingerprint;
    private bool _sceneFingerprintValid;
    private CollisionScene? _lastScene;
    private readonly List<(int index, LinkCollisionEntry entry, double[] linkMat, double[] worldM)> _posedScratch = new();
    private readonly List<double[]> _linkMatPool = new();
    private readonly List<double[]> _worldMatPool = new();
    private readonly int _selfMinLinkGap;
    private readonly IReadOnlyList<string> _linkNames;

    /// <summary>Default self-collision link-index gap (pairs closer than this in the chain are skipped).</summary>
    public const int DefaultSelfCollisionMinLinkGap = 4;

    private sealed class LinkCollisionEntry
    {
        public required CollisionObject Geometry { get; init; }
        public int LinkIndex { get; init; }
        public BvhNode? LocalBvh { get; init; }
        public double EnvelopeRadius { get; init; }
        private double[]? _localM;
        /// <summary>Geometry pose as a 4×4 (the object is immutable, so this is computed once).</summary>
        public double[] LocalM => _localM ??= Transforms.FromFrame(Geometry.Pose);
    }

    public RobotMeshCollisionChecker(RobotModel robot, SerialJointChain? chain = null, IReadOnlyList<AttachedBody>? attached = null)
        : this(robot, chain, attached, DefaultSelfCollisionMinLinkGap)
    {
    }

    /// <param name="selfCollisionMinLinkGap">
    /// Link pairs whose FK indices differ by less than this are not self-checked (adjacent links share a joint).
    /// Default 4 keeps the historical industrial-arm behaviour; compact arms with explicit per-part
    /// geometry (e.g. the ICD bamboo arm) use 2 so only directly-jointed links are skipped.
    /// </param>
    public RobotMeshCollisionChecker(
        RobotModel robot,
        SerialJointChain? chain,
        IReadOnlyList<AttachedBody>? attached,
        int selfCollisionMinLinkGap)
    {
        _selfMinLinkGap = Math.Max(1, selfCollisionMinLinkGap);
        _fk = KinematicsResolver.CreateFkSolver(robot.Preset, chain);
        _jointCount = KinematicsResolver.KnownJointCount(_fk);
        _base = robot.Preset.BaseFrame;
        _tool = robot.Preset.ToolFrame;
        _robotCollision = robot.CollisionModel;
        _attached = attached ?? Array.Empty<AttachedBody>();
        _fallback = new SphereCollisionChecker(_fk, _base);
        _baseM = Transforms.FromFrame(_base.Frame);

        if (_robotCollision is not null)
        {
            foreach (var link in _robotCollision.Links)
                _links.Add(BuildEntry(link.LocalGeometry, link.LinkIndex));

            if (_robotCollision.ToolGeometry is { } tool)
                _toolEntry = BuildEntry(tool, -1);
        }

        foreach (var body in _attached)
            _attachEntries.Add((body, BuildEntry(body.Geometry, -1)));

        var names = new List<string>();
        if (_robotCollision is not null)
        {
            foreach (var link in _robotCollision.Links)
            {
                while (names.Count <= link.LinkIndex) names.Add(CollisionBodies.RobotLink(names.Count));
                names[link.LinkIndex] = link.LinkName;
            }
        }
        _linkNames = names;
    }

    private static LinkCollisionEntry BuildEntry(CollisionObject geom, int linkIndex)
    {
        BvhNode? bvh = null;
        double envelope;
        if (geom.Shape == CollisionShape.Mesh &&
            geom.MeshVertices is not null &&
            geom.MeshIndices is not null &&
            geom.MeshIndices.Count >= 3)
        {
            bvh = CollisionMeshCache.GetOrBuild(geom);
            envelope = CollisionGeometry.MeshEnvelopeRadius(geom);
        }
        else
        {
            envelope = geom.Shape switch
            {
                CollisionShape.Sphere => geom.ExtentX,
                CollisionShape.Capsule => geom.ExtentX + geom.ExtentY,
                CollisionShape.Box => Math.Sqrt(
                    geom.ExtentX * geom.ExtentX + geom.ExtentY * geom.ExtentY + geom.ExtentZ * geom.ExtentZ),
                _ => 0.01
            };
        }

        return new LinkCollisionEntry
        {
            Geometry = geom,
            LinkIndex = linkIndex,
            LocalBvh = bvh,
            EnvelopeRadius = envelope
        };
    }

    public bool IsCollisionFree(JointState state, CollisionScene scene) => Evaluate(state, scene, null, 0);

    /// <summary>
    /// Every colliding body pair at <paramref name="state"/> (self, robot–scene, tool, attached), named by
    /// collision geometry (URDF <c>&lt;collision name=...&gt;</c> or <c>{link}_col{i}</c>) and scene object name.
    /// Empty when collision-free. Same narrow phase and allowed-pair filtering as <see cref="IsCollisionFree"/>.
    /// </summary>
    public IReadOnlyList<CollisionContact> FindContacts(JointState state, CollisionScene scene, int maxContacts = 64)
    {
        var sink = new List<CollisionContact>();
        Evaluate(state, scene, sink, Math.Max(1, maxContacts));
        return sink;
    }

    private bool Evaluate(JointState state, CollisionScene scene, List<CollisionContact>? sink, int max)
    {
        if (_robotCollision is null || _robotCollision.Links.Count == 0)
        {
            var free = _fallback.IsCollisionFree(state, scene);
            if (!free && sink is not null) sink.Add(new CollisionContact("robot", "scene", CollisionContactKind.Scene));
            return free && (_attached.Count == 0 || PayloadFree(state, scene));
        }

        EnsureBvhCache(scene);
        var linkMats = EnsureLinkMats(state.Positions.Length);
        if (_fk is SerialForwardKinematics serial)
            serial.ComputeLinkTransformsInto(state.Positions, linkMats,
                _serialLinkScratch ??= new SerialForwardKinematics.LinkTransformScratch());
        else
            _fk.ComputeLinkTransformsInto(state.Positions, linkMats);

        var clear = true;
        if (!SelfCollisionFree(state, scene, linkMats, sink, max)) { clear = false; if (Full(sink, max)) return false; }
        if (!ToolSceneCollisionFree(state, scene, sink, max)) { clear = false; if (Full(sink, max)) return false; }
        if (_attached.Count > 0 && !AttachedBodiesCollisionFree(state, scene, linkMats, sink, max)) { clear = false; if (Full(sink, max)) return false; }

        // Per-pose link envelope spheres (world centre + radius), computed once instead of once per (object, link).
        if (_pc.Length < _links.Count * 4) { _pc = new double[_links.Count * 4]; _envWorld = new double[_links.Count][]; }
        for (int li = 0, pi = 0; li < _links.Count; li++)
        {
            var en = _links[li];
            if (en.LinkIndex < 0 || en.LinkIndex >= linkMats.Length) { _pc[li * 4 + 3] = -1; continue; }
            // Same products in the same order as SelfCollisionFree made for this link (bitwise the same matrix).
            var w = _envWorld[li] = _posedScratch[pi++].worldM;
            EnvelopeCenter(en, w, out _pc[li * 4], out _pc[li * 4 + 1], out _pc[li * 4 + 2]);
            _pc[li * 4 + 3] = en.EnvelopeRadius;
        }
        foreach (var obj in scene.Objects)
        {
            // Conservative prefilter: EnvelopeMayHit is "envelope sphere meets the object", and the object lies inside its
            // (outward-padded) world AABB, so a sphere that misses the AABB cannot hit — the pair is skipped exactly.
            var box = ReferencePath ? null : WorldAabb(obj);
            var objAllowed = ReferencePath || scene.MayHaveAllowedPair(obj.Name);
            for (var li = 0; li < _links.Count; li++)
            {
                var entry = _links[li];
                if (entry.LinkIndex < 0 || entry.LinkIndex >= linkMats.Length) continue;
                if (box is not null)
                {
                    var r = _pc[li * 4 + 3] + AabbPad;
                    double cx = _pc[li * 4], cy = _pc[li * 4 + 1], cz = _pc[li * 4 + 2];
                    var ddx = Math.Max(Math.Max(box[0] - cx, cx - box[3]), 0);
                    var ddy = Math.Max(Math.Max(box[1] - cy, cy - box[4]), 0);
                    var ddz = Math.Max(Math.Max(box[2] - cz, cz - box[5]), 0);
                    if (ddx * ddx + ddy * ddy + ddz * ddz > r * r) continue;
                }
                if (objAllowed)
                {
                    if (scene.IsPairAllowed(CollisionBodies.RobotLink(entry.LinkIndex), obj.Name))
                        continue;
                    if (scene.IsPairAllowed(entry.Geometry.Name, obj.Name))
                        continue;
                }
                var worldM = _envWorld[li]; // this pose's link world matrix, from the envelope loop above
                if (Apart(entry.Geometry, worldM, obj)) continue;
                if (!CollisionGeometry.EnvelopeMayHit(entry.Geometry, worldM, entry.EnvelopeRadius, obj, _meshBvhCache, _scratch))
                    continue;
                if (CollisionGeometry.IntersectsAtPose(entry.Geometry, worldM, obj, _meshBvhCache, _scratch))
                {
                    if (sink is null) return false;
                    clear = false;
                    sink.Add(new CollisionContact(entry.Geometry.Name, obj.Name, CollisionContactKind.Scene, LinkName(entry.LinkIndex), null));
                    if (sink.Count >= max) return false;
                }
            }
        }
        return clear;
    }

    private const double AabbPad = 1e-9;

    /// <summary>
    /// Opt-in (default off): before the exact test of a robot part against a scene mesh, skip the pair when their
    /// oriented bounding boxes are apart (<see cref="CollisionGeometry.ObbApart"/>). It only skips pairs the exact
    /// test clears, so every verdict stays the same. Process-wide; set it before planning.
    /// </summary>
    public static bool BoxPrefilter { get; set; }

    // Per thread, so the parallel segment workers do not share one counter.
    [ThreadStatic] private static long _prefilterTested, _prefilterCleared;

    /// <summary>Pairs the box prefilter tested and cleared on the calling thread (parallel workers are not counted).</summary>
    public static (long Tested, long Cleared) BoxPrefilterStats() => (_prefilterTested, _prefilterCleared);

    private bool Apart(CollisionObject part, double[] worldM, CollisionObject obj)
    {
        // Box vs box: the exact test is the same OBB test, so only meshes on one side gain.
        if (!BoxPrefilter || ReferencePath || !(obj.Shape == CollisionShape.Mesh || (obj.Shape == CollisionShape.Box && part.Shape == CollisionShape.Mesh))) return false;
        _prefilterTested++;
        if (!CollisionGeometry.ObbApart(part, worldM, obj, _scratch)) return false;
        _prefilterCleared++;
        return true;
    }

    /// <summary>
    /// Tests only: run the pre-speedup reference path on this thread (no broadphase prefilter, no allowed-name shortcut,
    /// no memo). Used by the checker-equivalence test to prove verdicts are unchanged.
    /// </summary>
    [ThreadStatic] public static bool ReferencePath;
    private double[] _pc = Array.Empty<double>();
    private double[][] _envWorld = Array.Empty<double[]>();
    private static readonly double[] Unbounded = Array.Empty<double>();

    /// <summary>
    /// World AABB of an obstacle (min xyz, max xyz), padded outward by <see cref="AabbPad"/>; null = unbounded (plane)
    /// or unknown, i.e. no prefilter. Objects are immutable, so the box is stored on the instance
    /// (<see cref="CollisionObject.WorldAabbSlot"/>): no shared table, no lock, valid for every new object at once.
    /// </summary>
    internal static double[]? WorldAabb(CollisionObject o)
    {
        if (o.WorldAabbSlot is { } c) return c.Length == 0 ? null : c;
        double[]? r = null;
        var m = Transforms.FromFrame(o.Pose);
        void Corners(double ax, double ay, double az, double bx, double by, double bz, double pad)
        {
            r = new[] { double.MaxValue, double.MaxValue, double.MaxValue, double.MinValue, double.MinValue, double.MinValue };
            for (var i = 0; i < 8; i++)
            {
                double x = (i & 1) == 0 ? ax : bx, y = (i & 2) == 0 ? ay : by, z = (i & 4) == 0 ? az : bz;
                Transforms.TransformPointInto(m, x, y, z, out var wx, out var wy, out var wz);
                r[0] = Math.Min(r[0], wx); r[1] = Math.Min(r[1], wy); r[2] = Math.Min(r[2], wz);
                r[3] = Math.Max(r[3], wx); r[4] = Math.Max(r[4], wy); r[5] = Math.Max(r[5], wz);
            }
            for (var k = 0; k < 3; k++) { r[k] -= pad + AabbPad; r[k + 3] += pad + AabbPad; }
        }
        switch (o.Shape)
        {
            case CollisionShape.Mesh when o.MeshAabbMin is not null && o.MeshAabbMax is not null:
                Corners(o.MeshAabbMin[0], o.MeshAabbMin[1], o.MeshAabbMin[2], o.MeshAabbMax[0], o.MeshAabbMax[1], o.MeshAabbMax[2], 0); break;
            case CollisionShape.Box: Corners(-o.ExtentX, -o.ExtentY, -o.ExtentZ, o.ExtentX, o.ExtentY, o.ExtentZ, 0); break;
            case CollisionShape.Sphere: Corners(0, 0, 0, 0, 0, 0, o.ExtentX); break;
            case CollisionShape.Capsule: Corners(0, 0, -o.ExtentY, 0, 0, o.ExtentY, o.ExtentX); break;
        }
        o.WorldAabbSlot = r ?? Unbounded;
        return r;
    }

    private static bool Full(List<CollisionContact>? sink, int max) => sink is null || sink.Count >= max;

    private string? LinkName(int index) =>
        index >= 0 && index < _linkNames.Count ? _linkNames[index] : null;

    public bool SegmentCollisionFree(JointState from, JointState to, CollisionScene scene, double stepRadians)
    {
        if (!SegmentSampling.TryGetSubdivisionCount(from.Positions, to.Positions, stepRadians, out var steps, _jointCount))
            return false;
        var n = from.AxisCount;

        if (_segmentQ is null || _segmentQ.Length != n)
        {
            _segmentQ = new double[n];
            _segmentState = JointState.Wrap(_segmentQ);
        }

        var q = _segmentQ;
        var state = _segmentState!;
        for (var s = 0; s <= steps; s++)
        {
            var alpha = (double)s / steps;
            for (var i = 0; i < n; i++)
                q[i] = from.Positions[i] + alpha * (to.Positions[i] - from.Positions[i]);
            if (!IsCollisionFree(state, scene))
                return false;
        }
        return true;
    }

    private bool ToolSceneCollisionFree(JointState state, CollisionScene scene, List<CollisionContact>? sink, int max)
    {
        if (_toolEntry is null || scene.Objects.Count == 0 || _robotCollision is null)
            return true;

        var toolM = ToolCollisionPlacement.WorldMatrix(
            _fk, state.Positions, _base, _tool, _toolEntry.Geometry,
            _robotCollision.ToolGeometryInFlangeFrame,
            _robotCollision.ToolGeometryAttachOffset);
        var worldM = CollisionGeometry.ComposeWorldMatrix(toolM, _toolEntry.Geometry.Pose);
        var clear = true;
        foreach (var obj in scene.Objects)
        {
            if (scene.IsPairAllowed(_toolEntry.Geometry.Name, obj.Name)) continue;
            if (Apart(_toolEntry.Geometry, worldM, obj)) continue;
            if (!CollisionGeometry.EnvelopeMayHit(_toolEntry.Geometry, worldM, _toolEntry.EnvelopeRadius, obj, _meshBvhCache, _scratch))
                continue;
            if (CollisionGeometry.IntersectsAtPose(_toolEntry.Geometry, worldM, obj, _meshBvhCache, _scratch))
            {
                if (sink is null) return false;
                clear = false;
                sink.Add(new CollisionContact(_toolEntry.Geometry.Name, obj.Name, CollisionContactKind.Tool));
                if (sink.Count >= max) return false;
            }
        }
        return clear;
    }

    internal bool PayloadFree(JointState state, CollisionScene scene)
    {
        EnsureBvhCache(scene);
        var mats = EnsureLinkMats(state.Positions.Length);
        _fk.ComputeLinkTransformsInto(state.Positions, mats);
        return AttachedBodiesCollisionFree(state, scene, mats, null, 0);
    }

    private bool AttachedBodiesCollisionFree(
        JointState state, CollisionScene scene, double[][] linkMats, List<CollisionContact>? sink, int max)
    {
        if (_attachEntries.Count == 0) return true;
        if (!AttachAwareCollisionChecker.PairsFree(_attached, scene, _meshBvhCache, _scratch, sink)) return false;
        var clear = true;

        var tcpM = _fk.ComputeTcpTransform(state.Positions, _base.Frame, _tool.Frame);

        foreach (var (body, entry) in _attachEntries)
        {
            var localM = Transforms.Multiply(tcpM, Transforms.FromFrame(body.TcpLocalPose));
            var attWorldM = CollisionGeometry.ComposeWorldMatrix(localM, entry.Geometry.Pose);

            foreach (var obj in scene.Objects)
            {
                if (scene.IsPairAllowed(entry.Geometry.Name, obj.Name) ||
                    scene.IsPairAllowed(CollisionBodies.Attached(body.Name), obj.Name)) continue;
                if (Apart(entry.Geometry, attWorldM, obj)) continue;
                if (!CollisionGeometry.EnvelopeMayHit(entry.Geometry, attWorldM, entry.EnvelopeRadius, obj, _meshBvhCache, _scratch))
                    continue;
                if (CollisionGeometry.IntersectsAtPose(entry.Geometry, attWorldM, obj, _meshBvhCache, _scratch))
                {
                    if (sink is null) return false;
                    clear = false;
                    sink.Add(new CollisionContact(entry.Geometry.Name, obj.Name, CollisionContactKind.Attached));
                    if (sink.Count >= max) return false;
                }
            }

            foreach (var link in _links)
            {
                if (link.LinkIndex < 0 || link.LinkIndex >= linkMats.Length) continue;
                if (scene.IsPairAllowed(entry.Geometry.Name, CollisionBodies.RobotLink(link.LinkIndex)) ||
                    scene.IsPairAllowed(CollisionBodies.Attached(body.Name), CollisionBodies.RobotLink(link.LinkIndex))) continue;
                if (scene.IsPairAllowed(entry.Geometry.Name, link.Geometry.Name) ||
                    scene.IsPairAllowed(CollisionBodies.Attached(body.Name), link.Geometry.Name)) continue;
                var linkMat = Transforms.Multiply(_baseM, linkMats[link.LinkIndex]);

                // The mesh pair routine already checks its posed AABBs. Mesh-local
                // bounds are not defined for primitives; treating missing bounds as
                // a point at the origin can incorrectly reject mixed-shape contacts.
                bool hit;
                if (entry.Geometry.Shape == CollisionShape.Mesh && link.Geometry.Shape == CollisionShape.Mesh)
                    hit = CollisionGeometry.IntersectsMeshesAtPoses(
                        entry.Geometry, attWorldM, link.Geometry,
                        CollisionGeometry.ComposeWorldMatrix(linkMat, link.Geometry.Pose), link.LocalBvh, _scratch);
                else
                    hit = CollisionGeometry.IntersectsAtPose(
                        entry.Geometry, attWorldM,
                        CollisionGeometry.Transform(link.Geometry, linkMat),
                        _meshBvhCache, _scratch);
                if (hit)
                {
                    if (sink is null) return false;
                    clear = false;
                    sink.Add(new CollisionContact(entry.Geometry.Name, link.Geometry.Name, CollisionContactKind.Attached, null, LinkName(link.LinkIndex)));
                    if (sink.Count >= max) return false;
                }
            }
        }
        return clear;
    }

    private void EnsureBvhCache(CollisionScene scene)
    {
        // Same scene instance as last time: nothing to refresh. (Exact either way: a cache miss falls back to the
        // process-wide BVH cache keyed by geometry, so this cache only saves lookups.)
        if (_sceneFingerprintValid && ReferenceEquals(scene, _lastScene) && !ReferencePath) return;
        _lastScene = scene;
        var fp = SceneFingerprint(scene);
        if (_sceneFingerprintValid && fp == _sceneFingerprint)
            return;

        // Entries are keyed by local geometry content (pose-free), so entries of earlier scenes stay valid: keep them and
        // only fetch new meshes (each fetch takes the process-wide cache lock). Bounded so it cannot grow without limit.
        if (_meshBvhCache.Count > 4096) _meshBvhCache.Clear();
        for (var i = 0; i < scene.Objects.Count; i++)
        {
            var meshObj = scene.Objects[i];
            if (meshObj.Shape != CollisionShape.Mesh) continue;
            if (meshObj.MeshVertices is null || meshObj.MeshIndices is null) continue;
            var key = CollisionMeshCache.GeometryFingerprint(meshObj);
            if (!_meshBvhCache.ContainsKey(key)) _meshBvhCache[key] = CollisionMeshCache.GetOrBuild(meshObj);
        }
        _sceneFingerprint = fp;
        _sceneFingerprintValid = true;
    }

    private static int SceneFingerprint(CollisionScene scene)
    {
        var hash = new HashCode();
        hash.Add(scene.Objects.Count);
        hash.Add(scene.AllowedPairs.Count);
        for (var i = 0; i < scene.Objects.Count; i++)
        {
            var o = scene.Objects[i];
            hash.Add(o.ContentHash);
            hash.Add(o.Pose.X);
            hash.Add(o.Pose.Y);
            hash.Add(o.Pose.Z);
            hash.Add(o.Pose.Qw);
            hash.Add(o.Pose.Qx);
            hash.Add(o.Pose.Qy);
            hash.Add(o.Pose.Qz);
        }
        return hash.ToHashCode();
    }

    private double[][] EnsureLinkMats(int n)
    {
        if (_linkMats is not null && _linkMats.Length == n)
            return _linkMats;
        _linkMats = new double[n][];
        for (var i = 0; i < n; i++)
            _linkMats[i] = new double[16];
        return _linkMats;
    }

    private bool SelfCollisionFree(
        JointState state, CollisionScene scene, double[][] linkMats, List<CollisionContact>? sink, int max)
    {
        _posedScratch.Clear();
        var posedIdx = 0;

        foreach (var entry in _links)
        {
            if (entry.LinkIndex < 0 || entry.LinkIndex >= linkMats.Length) continue;
            var linkMat = RentMat(_linkMatPool, posedIdx);
            Transforms.MultiplyInto(linkMat, _baseM, linkMats[entry.LinkIndex]);
            var worldM = RentMat(_worldMatPool, posedIdx);
            Transforms.MultiplyInto(worldM, linkMat, entry.LocalM);
            _posedScratch.Add((entry.LinkIndex, entry, linkMat, worldM));
            posedIdx++;
        }

        if (_toolEntry is not null && _robotCollision is not null)
        {
            var toolM = ToolCollisionPlacement.WorldMatrix(
                _fk, state.Positions, _base, _tool, _toolEntry.Geometry,
                _robotCollision.ToolGeometryInFlangeFrame,
                _robotCollision.ToolGeometryAttachOffset);
            var worldM = RentMat(_worldMatPool, posedIdx);
            Transforms.MultiplyInto(worldM, toolM, _toolEntry.LocalM);
            var linkMat = RentMat(_linkMatPool, posedIdx);
            Array.Copy(toolM, linkMat, 16);
            _posedScratch.Add((linkMats.Length - 1, _toolEntry, linkMat, worldM));
        }

        var posed = _posedScratch;
        var clear = true;
        for (var i = 0; i < posed.Count; i++)
        {
            for (var j = i + 1; j < posed.Count; j++)
            {
                if (Math.Abs(posed[i].index - posed[j].index) < _selfMinLinkGap) continue;

                var a = posed[i];
                var b = posed[j];
                // Conservative bounding-sphere cull before the exact narrow phase.
                EnvelopeCenter(a.entry, a.worldM, out var acx, out var acy, out var acz);
                EnvelopeCenter(b.entry, b.worldM, out var bcx, out var bcy, out var bcz);
                var rr = a.entry.EnvelopeRadius + b.entry.EnvelopeRadius;
                var ddx = acx - bcx; var ddy = acy - bcy; var ddz = acz - bcz;
                if (ddx * ddx + ddy * ddy + ddz * ddz > rr * rr) continue;
                if (scene.IsPairAllowed(a.entry.Geometry.Name, b.entry.Geometry.Name)) continue;
                if (a.entry.LinkIndex >= 0 && b.entry.LinkIndex >= 0 &&
                    scene.IsPairAllowed(CollisionBodies.RobotLink(a.entry.LinkIndex), CollisionBodies.RobotLink(b.entry.LinkIndex)))
                    continue;

                bool hit;
                if (a.entry.Geometry.Shape == CollisionShape.Mesh && b.entry.Geometry.Shape == CollisionShape.Mesh)
                    hit = CollisionGeometry.IntersectsMeshesAtPoses(
                        a.entry.Geometry, a.worldM, b.entry.Geometry, b.worldM, b.entry.LocalBvh, _scratch);
                else
                    hit = CollisionGeometry.IntersectsAtPose(
                        a.entry.Geometry, a.worldM,
                        CollisionGeometry.Transform(b.entry.Geometry, b.linkMat),
                        _meshBvhCache, _scratch);
                if (!hit) continue;
                if (sink is null) return false;
                clear = false;
                sink.Add(new CollisionContact(a.entry.Geometry.Name, b.entry.Geometry.Name, CollisionContactKind.Self,
                    LinkName(a.entry.LinkIndex), LinkName(b.entry.LinkIndex)));
                if (sink.Count >= max) return false;
            }
        }
        return clear;
    }

    private static void EnvelopeCenter(LinkCollisionEntry entry, double[] worldM, out double x, out double y, out double z)
    {
        if (entry.Geometry.Shape == CollisionShape.Mesh)
        {
            CollisionGeometry.MeshEnvelopeCenterLocal(entry.Geometry, out var lx, out var ly, out var lz);
            Transforms.TransformPointInto(worldM, lx, ly, lz, out x, out y, out z);
            return;
        }
        x = worldM[3]; y = worldM[7]; z = worldM[11];
    }

    private static double[] RentMat(List<double[]> pool, int index)
    {
        while (pool.Count <= index)
            pool.Add(new double[16]);
        return pool[index];
    }
}
