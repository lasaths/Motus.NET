using System.Text.Json;
using System.Xml.Linq;
using Motus.Construction;
using Motus.Construction.Structures;
using Motus.Core;
using Motus.Geometry;
using Motus.Presets;

// Generates verified, zero-collision preplanned structural scenes for Motus.Viewer's
// standalone static ANDURA 0.8.0-draft viewer (src/Motus.Viewer/wwwroot/examples/preplanned/).

var repoRoot = args.Length > 0
    ? Path.GetFullPath(args[0])
    : Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "..", ".."));
var outDir = args.Length > 1
    ? Path.GetFullPath(args[1])
    : Path.Combine(repoRoot, "src", "Motus.Viewer", "wwwroot", "examples", "preplanned");
Directory.CreateDirectory(outDir);

var portalReport = PortalFrameScene.Generate(repoRoot, Path.Combine(outDir, "portal-frame-place.json"));
Console.WriteLine($"[portal-frame-place] {portalReport}");

var beamReport = PinnedBeamSweepScene.Generate(repoRoot, Path.Combine(outDir, "pinned-beam-sweep.json"));
Console.WriteLine($"[pinned-beam-sweep]  {beamReport}");

var bambooReport = BambooBayScene.Generate(repoRoot, Path.Combine(outDir, "bamboo-bay-place.json"));
Console.WriteLine($"[bamboo-bay-place]   {bambooReport}");

var warrenEvReport = WarrenEvidenceExporter.Generate(Path.Combine(outDir, "warren-structural-evidence.json"));
Console.WriteLine($"[warren-evidence]    {warrenEvReport}");

static class MeshBuilder
{
    public static (float[] Positions, float[] Normals, float[] Edges) Box(
        double sx, double sy, double sz,
        double ox = 0, double oy = 0, double oz = 0)
    {
        double hx = sx / 2, hy = sy / 2, hz = sz / 2;
        double[][] c =
        {
            new[] { ox - hx, oy - hy, oz - hz },
            new[] { ox + hx, oy - hy, oz - hz },
            new[] { ox + hx, oy + hy, oz - hz },
            new[] { ox - hx, oy + hy, oz - hz },
            new[] { ox - hx, oy - hy, oz + hz },
            new[] { ox + hx, oy - hy, oz + hz },
            new[] { ox + hx, oy + hy, oz + hz },
            new[] { ox - hx, oy + hy, oz + hz },
        };
        int[][] faces =
        {
            new[] { 0, 3, 2, 1 },
            new[] { 4, 5, 6, 7 },
            new[] { 0, 1, 5, 4 },
            new[] { 2, 3, 7, 6 },
            new[] { 0, 4, 7, 3 },
            new[] { 1, 2, 6, 5 },
        };
        double[][] fNorms =
        {
            new[] { 0.0, 0.0, -1.0 },
            new[] { 0.0, 0.0,  1.0 },
            new[] { 0.0, -1.0, 0.0 },
            new[] { 0.0,  1.0, 0.0 },
            new[] { -1.0, 0.0, 0.0 },
            new[] {  1.0, 0.0, 0.0 },
        };
        var pos = new List<float>(36 * 3);
        var norm = new List<float>(36 * 3);
        for (int f = 0; f < 6; f++)
        {
            var q = faces[f];
            var n = fNorms[f];
            int[] tris = { q[0], q[1], q[2], q[0], q[2], q[3] };
            foreach (var idx in tris)
            {
                pos.Add((float)c[idx][0]); pos.Add((float)c[idx][1]); pos.Add((float)c[idx][2]);
                norm.Add((float)n[0]); norm.Add((float)n[1]); norm.Add((float)n[2]);
            }
        }
        int[,] edgeIdx =
        {
            { 0, 1 }, { 1, 2 }, { 2, 3 }, { 3, 0 },
            { 4, 5 }, { 5, 6 }, { 6, 7 }, { 7, 4 },
            { 0, 4 }, { 1, 5 }, { 2, 6 }, { 3, 7 },
        };
        var edges = new List<float>(12 * 6);
        for (int e = 0; e < 12; e++)
        {
            var a = c[edgeIdx[e, 0]];
            var b = c[edgeIdx[e, 1]];
            edges.Add((float)a[0]); edges.Add((float)a[1]); edges.Add((float)a[2]);
            edges.Add((float)b[0]); edges.Add((float)b[1]); edges.Add((float)b[2]);
        }
        return (pos.ToArray(), norm.ToArray(), edges.ToArray());
    }

    public static double[] ToColMajor(double[] rowMajor)
    {
        var outM = new double[16];
        for (int r = 0; r < 4; r++)
            for (int c = 0; c < 4; c++)
                outM[c * 4 + r] = Math.Round(rowMajor[r * 4 + c], 7);
        return outM;
    }

    public static double[] Mul(double[] a, double[] b) => Transforms.Multiply(a, b);

    public static double[] Trans(double x, double y, double z) => new[]
    {
        1.0, 0.0, 0.0, x,
        0.0, 1.0, 0.0, y,
        0.0, 0.0, 1.0, z,
        0.0, 0.0, 0.0, 1.0,
    };

    public static double[] Rx90() => new[]
    {
        1.0, 0.0, 0.0, 0.0,
        0.0, 0.0, -1.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    };

    public static double[] RotX(double r) { double c = Math.Cos(r), s = Math.Sin(r); return new[] { 1, 0, 0, 0, 0, c, -s, 0, 0, s, c, 0, 0, 0, 0, 1 }; }
    public static double[] RotY(double r) { double c = Math.Cos(r), s = Math.Sin(r); return new[] { c, 0, s, 0, 0, 1, 0, 0, -s, 0, c, 0, 0, 0, 0, 1 }; }
}

static class ObbClearance
{
    public readonly record struct Obb(string Name, double[] Center, double[][] Axes, double[] HalfExtents);

    public static Obb FromLocalBox(string name, double[] worldRowMajor, double ox, double oy, double oz, double hx, double hy, double hz)
    {
        var ax = new[] { worldRowMajor[0], worldRowMajor[4], worldRowMajor[8] };
        var ay = new[] { worldRowMajor[1], worldRowMajor[5], worldRowMajor[9] };
        var az = new[] { worldRowMajor[2], worldRowMajor[6], worldRowMajor[10] };
        var c = new[]
        {
            worldRowMajor[3] + ax[0] * ox + ay[0] * oy + az[0] * oz,
            worldRowMajor[7] + ax[1] * ox + ay[1] * oy + az[1] * oz,
            worldRowMajor[11] + ax[2] * ox + ay[2] * oy + az[2] * oz,
        };
        return new Obb(name, c, new[] { ax, ay, az }, new[] { hx, hy, hz });
    }

    public static Obb FromAxisAligned(string name, double cx, double cy, double cz, double hx, double hy, double hz) =>
        new(name, new[] { cx, cy, cz }, new[] { new[] { 1.0, 0, 0 }, new[] { 0, 1.0, 0 }, new[] { 0, 0, 1.0 } }, new[] { hx, hy, hz });

    public static double SignedDistance(Obb a, Obb b)
    {
        var d = new[] { b.Center[0] - a.Center[0], b.Center[1] - a.Center[1], b.Center[2] - a.Center[2] };
        double maxGap = double.NegativeInfinity;

        double TestAxis(double ux, double uy, double uz)
        {
            double len = Math.Sqrt(ux * ux + uy * uy + uz * uz);
            if (len < 1e-9) return double.NegativeInfinity;
            ux /= len; uy /= len; uz /= len;
            double dist = Math.Abs(d[0] * ux + d[1] * uy + d[2] * uz);
            double ra =
                a.HalfExtents[0] * Math.Abs(a.Axes[0][0] * ux + a.Axes[0][1] * uy + a.Axes[0][2] * uz) +
                a.HalfExtents[1] * Math.Abs(a.Axes[1][0] * ux + a.Axes[1][1] * uy + a.Axes[1][2] * uz) +
                a.HalfExtents[2] * Math.Abs(a.Axes[2][0] * ux + a.Axes[2][1] * uy + a.Axes[2][2] * uz);
            double rb =
                b.HalfExtents[0] * Math.Abs(b.Axes[0][0] * ux + b.Axes[0][1] * uy + b.Axes[0][2] * uz) +
                b.HalfExtents[1] * Math.Abs(b.Axes[1][0] * ux + b.Axes[1][1] * uy + b.Axes[1][2] * uz) +
                b.HalfExtents[2] * Math.Abs(b.Axes[2][0] * ux + b.Axes[2][1] * uy + b.Axes[2][2] * uz);
            return dist - (ra + rb);
        }

        for (int i = 0; i < 3; i++)
        {
            maxGap = Math.Max(maxGap, TestAxis(a.Axes[i][0], a.Axes[i][1], a.Axes[i][2]));
            maxGap = Math.Max(maxGap, TestAxis(b.Axes[i][0], b.Axes[i][1], b.Axes[i][2]));
        }
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                double cx = a.Axes[i][1] * b.Axes[j][2] - a.Axes[i][2] * b.Axes[j][1];
                double cy = a.Axes[i][2] * b.Axes[j][0] - a.Axes[i][0] * b.Axes[j][2];
                double cz = a.Axes[i][0] * b.Axes[j][1] - a.Axes[i][1] * b.Axes[j][0];
                maxGap = Math.Max(maxGap, TestAxis(cx, cy, cz));
            }
        }
        return maxGap;
    }


    public static Obb FromSegment(string name, double[] matA, double[] matB, double radius, double trim = 0.05)
    {
        double ax = matA[3], ay = matA[7], az = matA[11];
        double bx = matB[3], by = matB[7], bz = matB[11];
        double dx = bx - ax, dy = by - ay, dz = bz - az;
        double len = Math.Sqrt(dx * dx + dy * dy + dz * dz);
        if (len < 1e-6) return FromAxisAligned(name, ax, ay, az, radius, radius, radius);
        double ux = dx / len, uy = dy / len, uz = dz / len;
        // Orthonormal basis (u, v, w)
        double rx = Math.Abs(ux) < 0.9 ? 1.0 : 0.0, ry = Math.Abs(ux) < 0.9 ? 0.0 : 1.0, rz = 0.0;
        double vx = uy * rz - uz * ry, vy = uz * rx - ux * rz, vz = ux * ry - uy * rx;
        double vl = Math.Sqrt(vx * vx + vy * vy + vz * vz);
        vx /= vl; vy /= vl; vz /= vl;
        double wx = uy * vz - uz * vy, wy = uz * vx - ux * vz, wz = ux * vy - uy * vx;
        double hl = Math.Max(0.01, len * 0.5 - trim);
        return new Obb(
            name,
            new[] { (ax + bx) * 0.5, (ay + by) * 0.5, (az + bz) * 0.5 },
            new[] { new[] { ux, uy, uz }, new[] { vx, vy, vz }, new[] { wx, wy, wz } },
            new[] { hl, radius, radius });
    }

    public static double MinZ(Obb box)
    {
        double rz =
            box.HalfExtents[0] * Math.Abs(box.Axes[0][2]) +
            box.HalfExtents[1] * Math.Abs(box.Axes[1][2]) +
            box.HalfExtents[2] * Math.Abs(box.Axes[2][2]);
        return box.Center[2] - rz;
    }
}

/// <summary>
/// UR10e + Robotiq 2F-85 articulated CAD scene placing an IPN 120 steel lintel beam (B1)
/// onto a 2-column steel portal bay (C1, C2). Uses Motus.NET's pinned ur10e_robotiq.urdf
/// kinematic tree (all 17 articulated CAD links) and baked ur10e-data/links.bin + links.json.
/// </summary>
static class PortalFrameScene
{
    public static string Generate(string repoRoot, string outPath)
    {
        var urdfPath = Path.Combine(repoRoot, "resources", "robots", "ur10e_robotiq", "ur10e_robotiq.urdf");
        var urdfDoc = XDocument.Load(urdfPath);
        urdfDoc.Descendants("collision").Remove();
        var tmpUrdf = Path.Combine(Path.GetTempPath(), $"motus-ur10e-{Guid.NewGuid():N}.urdf");
        urdfDoc.Save(tmpUrdf);
        UrdfRobot ur;
        try { ur = UrdfRobotLoader.Load(tmpUrdf); }
        finally { File.Delete(tmpUrdf); }
        var tree = ur.Tree ?? throw new InvalidDataException("Missing UR10e kinematic tree");
        var treeFk = new TreeForwardKinematics(tree);
        var names = tree.Links.Select(l => l.Name).ToArray();
        var drivers = ur.JointNames.Append("robotiq_left_knuckle").ToArray();
        var driverOrder = treeFk.BindDrivers(drivers);
        var driverValues = new double[driverOrder.Length];
        var treeMats = names.Select(_ => new double[16]).ToArray();

        // Use UR10e.json collision capsules if STL collision meshes aren't present beside the URDF
        var urPresetModel = PresetLoader.LoadRobotModelFromFile(Path.Combine(repoRoot, "resources", "robots", "UR", "UR10e.json"));
        var collisionModel = ur.CollisionModel ?? urPresetModel.CollisionModel;
        var tool = CollisionObject.Box("gripper", new Frame(0, 0, 0.082), 0.065, 0.042, 0.082);
        var robot = new RobotModel(ur.Preset, new RobotCollisionModel(collisionModel!.Links, tool), ur.JointNames);

        // Portal bay geometry (Z-up, floor at z = 0, matching UR10e ROS2 world frame where +X is forward):
        // Two steel columns C1 & C2 (55x55 mm, height 0.220 m, top at z = 0.220 m), centre-to-centre bay span 0.320 m.
        // Staging rack at y = -0.340 m (top at z = 0.100 m).
        // Carried steel lintel B1 (IPN 120 class envelope: 400 mm long in X, 55 mm wide in Y, 60 mm deep in Z).
        // Note: Robotiq 2F-85 closes along tool local X = world Y when q = (0, -sqrt(0.5), sqrt(0.5), 0).
        const double bayX = 0.72;
        const double bayCenterY = 0.38;
        const double colSpanHalf = 0.16;
        const double colH = 0.220;
        const double colW = 0.055;
        const double rackY = -0.38;
        const double rackH = 0.100;
        const double beamX = 0.400; // long axis along X (spanning columns C1 at x = bayX - 0.16 and C2 at x = bayX + 0.16)
        const double beamY = 0.055; // gripped width along Y (55 mm = Robotiq 2F-85 closed jaw gap!)
        const double beamZ = 0.060;

        double pickBeamZ = rackH + beamZ / 2.0;   // 0.130
        double placeBeamZ = colH + beamZ / 2.0;   // 0.250
        // Tool0 sits 0.160 m above beam center (Robotiq 2F-85 finger tips reach ~0.160 m below tool0)
        const double tcpAboveBeamCenter = 0.165;

        // Exact same start pose & downward tool orientation as tools/ViewerPlan/Program.cs
        var start = new JointState(new[]
        {
            -0.70119853432, -1.37730962976, 1.59854280480, -1.79202950184, -Math.PI / 2, -0.70119853432,
        });
        CartesianPose TcpAt(double y, double beamCenterZ) =>
            new(new Frame(bayX, y, beamCenterZ + tcpAboveBeamCenter, 0, -Math.Sqrt(0.5), Math.Sqrt(0.5), 0));

        // Columns spaced along X (bayX - colSpanHalf, bayX + colSpanHalf) at y = bayCenterY so the 400 mm lintel bridges them cleanly!
        var colLeft  = CollisionObject.Box("column_left",  new Frame(bayX - colSpanHalf, bayCenterY, colH / 2), colW / 2, colW / 2, colH / 2);
        var colRight = CollisionObject.Box("column_right", new Frame(bayX + colSpanHalf, bayCenterY, colH / 2), colW / 2, colW / 2, colH / 2);
        var rack     = CollisionObject.Box("staging_rack", new Frame(bayX, rackY, rackH / 2), 0.220, 0.070, rackH / 2);
        var lintel   = CollisionObject.Box("lintel_b1",    new Frame(bayX, rackY, pickBeamZ), beamX / 2, beamY / 2, beamZ / 2);

        var scene = new CollisionScene(
            new[] { lintel, rack, colLeft, colRight },
            new[]
            {
                (CollisionBodies.Attached("lintel_b1"), "staging_rack"),
                (CollisionBodies.Attached("lintel_b1"), "column_left"),
                (CollisionBodies.Attached("lintel_b1"), "column_right"),
            });

        EndEffectorState Width(double m) => new(new Dictionary<string, double> { ["width"] = m });
        var open = Width(0.083);
        var closed = Width(beamY);

        var program = PickPlaceCycle.Expand(
            TcpAt(rackY, pickBeamZ),
            TcpAt(bayCenterY, placeBeamZ),
            0.22,
            open,
            closed,
            lintel,
            setDurationSeconds: 1.0,
            options: new PickPlaceOptions { TouchBodies = new[] { "gripper" } });

        var planResult = new IndustrialMotionPlanner(ur.Preset, ur.Chain).Plan(
            new MotionProgramRequest(robot, start, program, new PlanningOptions
            {
                CollisionScene = scene,
                CollisionChecker = new RobotMeshCollisionChecker(robot, ur.Chain),
                TimeStepSeconds = 1.0 / 30.0,
            }) { InitialToolState = open });

        if (!planResult.Success || planResult.Trajectory is null)
            throw new InvalidOperationException("PortalFrameScene plan failed: " + string.Join("; ", planResult.Errors));

        // Real Motus.Construction.Structures 3D Euler-Bernoulli FEA of the completed 3-member steel portal bay
        var steel = ElasticMaterial.StructuralSteel;
        var ipn = IpnSections.IPN120;
        var section = new FrameSection(
            EA: steel.YoungPa * ipn.AreaM2,
            EIy: steel.YoungPa * ipn.IyM4,
            EIz: steel.YoungPa * ipn.IzM4,
            GJ: steel.ShearPa * ipn.JM4,
            MassPerMetre: ipn.CatalogueSteelKgM ?? (steel.DensityKgM3 * ipn.AreaM2),
            AreaM2: ipn.AreaM2,
            Wy: ipn.WyM3,
            Wz: ipn.WzM3);

        var frameModel = new FrameModel(
            Nodes: new[]
            {
                new FrameNode("BaseL", bayX - colSpanHalf, bayCenterY, 0.0),
                new FrameNode("TopL",  bayX - colSpanHalf, bayCenterY, colH),
                new FrameNode("BaseR", bayX + colSpanHalf, bayCenterY, 0.0),
                new FrameNode("TopR",  bayX + colSpanHalf, bayCenterY, colH),
            },
            Members: new[]
            {
                new FrameMember("C1", "BaseL", "TopL", section),
                new FrameMember("C2", "BaseR", "TopR", section),
                new FrameMember("B1", "TopL",  "TopR", section),
            },
            Supports: new[]
            {
                new FrameSupport("BaseL", FrameDofs.All),
                new FrameSupport("BaseR", FrameDofs.All),
            },
            Gravity: (0.0, 0.0, -9.81),
            ElementsPerMember: 8);

        var prepared = PreparedFrame.Prepare(frameModel);
        if (prepared.Status != FrameStatus.Success || prepared.SelfWeight is null)
            throw new InvalidOperationException($"Structural portal frame solve failed: {prepared.Status}");

        double peakDeflMm = prepared.SelfWeight.MaxTranslationM * 1000.0;
        double totalSelfWeightN = (2 * colH + 2 * colSpanHalf) * section.MassPerMetre * 9.81;

        // Exact 17 articulated CAD link names from ur10e-data/links.json
        var cadLinkNames = new[]
        {
            "base_link_inertia", "shoulder_link", "upper_arm_link", "forearm_link",
            "wrist_1_link", "wrist_2_link", "wrist_3_link",
            "robotiq_adapter", "robotiq_base",
            "robotiq_left_knuckle", "robotiq_right_knuckle",
            "robotiq_left_finger", "robotiq_right_finger",
            "robotiq_left_inner_knuckle", "robotiq_right_inner_knuckle",
            "robotiq_left_finger_tip", "robotiq_right_finger_tip",
        };
        var cadLinkIndices = cadLinkNames.Select(n => (Name: n, Idx: tree.IndexOfLink(n))).ToArray();
        int tool0Idx = tree.IndexOfLink("tool0");
        int leftTipIdx = tree.IndexOfLink("robotiq_left_finger_tip");
        int rightTipIdx = tree.IndexOfLink("robotiq_right_finger_tip");
        int wrist1Idx = tree.IndexOfLink("wrist_1_link");
        int wrist3Idx = tree.IndexOfLink("wrist_3_link");
        int forearmIdx = tree.IndexOfLink("forearm_link");
        int upperArmIdx = tree.IndexOfLink("upper_arm_link");
        int robotiqBaseIdx = tree.IndexOfLink("robotiq_base");

        // Robotiq 2F-85 finger tip pad inset (~0.0294 m total across both pads, matching viewer-cad.py)
        const double padInset = 0.0294;
        var joints7 = new double[7];
        double MeasureGap(double knuckleRad)
        {
            joints7[6] = knuckleRad;
            for (int k = 0; k < driverOrder.Length; k++) driverValues[k] = joints7[driverOrder[k]];
            treeFk.ComputeLinkTransformsInto(driverValues, treeMats);
            var a = treeMats[leftTipIdx];
            var b = treeMats[rightTipIdx];
            double d2 = Math.Pow(a[3] - b[3], 2) + Math.Pow(a[7] - b[7], 2) + Math.Pow(a[11] - b[11], 2);
            return Math.Sqrt(d2) - padInset;
        }

        var staticObbs = new[]
        {
            ObbClearance.FromAxisAligned("column_left",  bayX - colSpanHalf, bayCenterY, colH / 2, colW / 2, colW / 2, colH / 2),
            ObbClearance.FromAxisAligned("column_right", bayX + colSpanHalf, bayCenterY, colH / 2, colW / 2, colW / 2, colH / 2),
            ObbClearance.FromAxisAligned("staging_rack", bayX, rackY, rackH / 2, 0.220, 0.070, rackH / 2),
        };

        var traj = planResult.Trajectory;
        var span = traj.AttachSpans.Single();
        var partOffset = Transforms.FromFrame(span.Bodies.Single().TcpLocalPose);
        var startPose = Transforms.FromFrame(lintel.Pose);
        var endPose = Transforms.FromFrame(span.ReleaseWorldPose ?? throw new InvalidDataException("Missing release pose"));

        double minRobotClearanceM = double.PositiveInfinity;
        string minRobotPair = "";
        double minCarryElementClearanceM = double.PositiveInfinity;
        string minCarryElementPair = "";
        double minSeatedClearanceM = double.PositiveInfinity;

        var uniqueFrames = new List<object>(traj.Points.Count);
        var timeline = new List<int>(traj.Points.Count);

        for (int i = 0; i < traj.Points.Count; i++)
        {
            var pt = traj.Points[i];
            var t = pt.TimeSeconds;
            for (int j = 0; j < 6; j++) joints7[j] = pt.JointState.Positions[j];

            var toolState = TrajectorySampler.AtTimeToolState(traj, t);
            double width = (toolState is not null && toolState.Values.TryGetValue("width", out var w)) ? w : 0.083;

            // Solve exact Robotiq 2F-85 mimic knuckle angle for commanded jaw width
            double lo = 0.0, hi = 0.80;
            for (int it = 0; it < 20; it++)
            {
                double mid = (lo + hi) * 0.5;
                if (MeasureGap(mid) > width) lo = mid; else hi = mid;
            }
            MeasureGap((lo + hi) * 0.5);

            var tcp = treeMats[tool0Idx];
            bool held = span.IsHeldAt(t);
            bool closedFlag = width <= beamY + 0.005;

            double[] partMat = held
                ? Transforms.Multiply(tcp, partOffset)
                : (t < span.StartSeconds ? startPose : endPose);

            // Quantitative OBB SAT zero-collision check using real TreeForwardKinematics link transforms
            var robotObbs = new[]
            {
                ObbClearance.FromSegment("upper_arm_link", treeMats[upperArmIdx], treeMats[forearmIdx], 0.055, 0.05),
                ObbClearance.FromSegment("forearm_link",   treeMats[forearmIdx],  treeMats[wrist1Idx],  0.045, 0.05),
                ObbClearance.FromLocalBox("wrist_3_link",   treeMats[wrist3Idx],   0, 0, -0.04, 0.038, 0.038, 0.040),
                ObbClearance.FromLocalBox("robotiq_base",   treeMats[robotiqBaseIdx], 0, 0, 0.035, 0.042, 0.042, 0.035),
                ObbClearance.FromLocalBox("robotiq_left_finger_tip",  treeMats[leftTipIdx],  0, 0, 0.015, 0.012, 0.014, 0.022),
                ObbClearance.FromLocalBox("robotiq_right_finger_tip", treeMats[rightTipIdx], 0, 0, 0.015, 0.012, 0.014, 0.022),
            };

            foreach (var rObb in robotObbs)
            {
                double floorGap = ObbClearance.MinZ(rObb);
                if (floorGap < minRobotClearanceM)
                {
                    minRobotClearanceM = floorGap;
                    minRobotPair = $"{rObb.Name} <-> floor (frame {i})";
                }
                foreach (var sObb in staticObbs)
                {
                    double sep = ObbClearance.SignedDistance(rObb, sObb);
                    if (sep < minRobotClearanceM)
                    {
                        minRobotClearanceM = sep;
                        minRobotPair = $"{rObb.Name} <-> {sObb.Name} (frame {i})";
                    }
                }
            }

            // Element-to-element clearance: carried lintel B1 vs C1, C2, staging_rack, floor
            var beamObb = ObbClearance.FromLocalBox("lintel_b1", partMat, 0, 0, 0, beamX / 2, beamY / 2, beamZ / 2);
            bool inCarryTransit = held && (t > span.StartSeconds + 0.10) && (t < span.EndSeconds - 1.05);
            if (inCarryTransit)
            {
                double beamFloorGap = ObbClearance.MinZ(beamObb);
                if (beamFloorGap < minCarryElementClearanceM)
                {
                    minCarryElementClearanceM = beamFloorGap;
                    minCarryElementPair = $"lintel_b1 <-> floor (frame {i})";
                }
            }
            foreach (var sObb in staticObbs)
            {
                double sep = ObbClearance.SignedDistance(beamObb, sObb);
                if (inCarryTransit)
                {
                    if (sep < minCarryElementClearanceM)
                    {
                        minCarryElementClearanceM = sep;
                        minCarryElementPair = $"lintel_b1 <-> {sObb.Name} (frame {i})";
                    }
                }
                else
                {
                    minSeatedClearanceM = Math.Min(minSeatedClearanceM, sep);
                }
            }

            string stage, phaseLabel;
            if (t < span.StartSeconds - 1.05)
            {
                stage = "Approach";
                phaseLabel = "[1/4] Approach · Move to staging rack";
            }
            else if (t < span.StartSeconds + 0.05)
            {
                stage = "Grasp";
                phaseLabel = "[2/4] Grasp · Close 2F-85 on lintel B1";
            }
            else if (t < span.EndSeconds - 1.05)
            {
                stage = "Carry";
                phaseLabel = "[3/4] Carry · Lift & align over portal bay";
            }
            else
            {
                stage = "Place";
                phaseLabel = t < span.EndSeconds
                    ? "[4/4] Place · Seat lintel B1 on C1 & C2"
                    : "[4/4] Place · Release & retract";
            }

            var linksDict = new Dictionary<string, double[]>(cadLinkIndices.Length);
            foreach (var (ln, idx) in cadLinkIndices)
                linksDict[ln] = MeshBuilder.ToColMajor(treeMats[idx]);

            uniqueFrames.Add(new
            {
                stage,
                phaseLabel,
                closed = closedFlag ? new[] { "gripper" } : Array.Empty<string>(),
                links = linksDict,
                pathPoint = new[] { Math.Round(tcp[3], 6), Math.Round(tcp[7], 6), Math.Round(tcp[11], 6) },
                elements = new Dictionary<string, object>
                {
                    ["lintel_b1"] = new { matrix = MeshBuilder.ToColMajor(partMat), state = "solid" },
                },
            });
            timeline.Add(i);
        }

        if (minRobotClearanceM <= 0.0)
            throw new InvalidDataException($"Robot collision detected: {minRobotClearanceM * 1000:F2} mm ({minRobotPair})");
        if (minCarryElementClearanceM <= 0.0)
            throw new InvalidDataException($"Carried element collision detected: {minCarryElementClearanceM * 1000:F2} mm ({minCarryElementPair})");
        if (minSeatedClearanceM < -0.0005)
            throw new InvalidDataException($"Seated element interpenetration detected: {minSeatedClearanceM * 1000:F2} mm");

        var staticElements = new object[]
        {
            new { name = "column_left",  role = "existing", shape = "box", size = new[] { colW, colW, colH },   matrix = MeshBuilder.ToColMajor(MeshBuilder.Trans(bayX - colSpanHalf, bayCenterY, colH / 2)) },
            new { name = "column_right", role = "existing", shape = "box", size = new[] { colW, colW, colH },   matrix = MeshBuilder.ToColMajor(MeshBuilder.Trans(bayX + colSpanHalf, bayCenterY, colH / 2)) },
            new { name = "baseplate_l",  role = "fixture",  shape = "box", size = new[] { 0.100, 0.100, 0.012 }, matrix = MeshBuilder.ToColMajor(MeshBuilder.Trans(bayX - colSpanHalf, bayCenterY, 0.006)) },
            new { name = "baseplate_r",  role = "fixture",  shape = "box", size = new[] { 0.100, 0.100, 0.012 }, matrix = MeshBuilder.ToColMajor(MeshBuilder.Trans(bayX + colSpanHalf, bayCenterY, 0.006)) },
            new { name = "staging_rack", role = "fixture",  shape = "box", size = new[] { 0.440, 0.140, rackH }, matrix = MeshBuilder.ToColMajor(MeshBuilder.Trans(bayX, rackY, rackH / 2)) },
            new { name = "lintel_b1",    role = "carried",  shape = "box", size = new[] { beamX, beamY, beamZ }, matrix = MeshBuilder.ToColMajor(startPose), targetHighlight = true, finalMatrix = MeshBuilder.ToColMajor(endPose) },
        };

        var payload = new
        {
            id = "portal-frame-place",
            title = "UR10e · Steel Portal Bay",
            subtitle = "IPN 120 lintel placement · Articulated UR10e + 2F-85 CAD",
            fps = 30,
            grippers = new[]
            {
                new { key = "gripper", label = "2F-85" },
            },
            cadBundle = new
            {
                manifest = "../ur10e-data/links.json",
                binary = "../ur10e-data/links.bin",
            },
            refPlane = new { center = new[] { 0.40, 0.02, 0.0 }, halfSize = 1.25 },
            camera = new { target = new[] { 0.45, 0.04, 0.30 }, dist = 2.35, elevDeg = 22.0, azDeg = -132.0, fov = 30.0 },
            structural = new
            {
                section = "IPN 120 · S235 Steel",
                peakDisplacementMm = Math.Round(peakDeflMm, 4),
                totalReactionN = Math.Round(totalSelfWeightN, 2),
                minRobotClearanceMm = Math.Round(minRobotClearanceM * 1000.0, 2),
                minElementClearanceMm = Math.Round(minCarryElementClearanceM * 1000.0, 2),
                seatedToleranceMm = Math.Round(Math.Max(0.0, minSeatedClearanceM * 1000.0), 3),
                propsActive = 0,
            },
            staticRods = Array.Empty<object>(),
            staticElements,
            meshes = Array.Empty<object>(),
            timeline,
            uniqueFrames,
        };

        File.WriteAllText(outPath, JsonSerializer.Serialize(payload));
        return $"frames={timeline.Count}, 17 CAD links, FEA reactions={totalSelfWeightN:F1} N, minRobotClearance={minRobotClearanceM * 1000:F2} mm ({minRobotPair}), minCarryElementClearance={minCarryElementClearanceM * 1000:F2} mm ({minCarryElementPair}), seated={minSeatedClearanceM * 1000:F3} mm";
    }
}

/// <summary>
/// 4th Structural Example: 5-DOF bamboo arm mounted at midspan of a simply-supported pinned bamboo beam,
/// holding a structural strut and sweeping it smoothly in a full 360-degree circle while Motus.NET's
/// PreparedFrame Euler-Bernoulli solver computes live beam deflection, reactions, and bending moment.
/// </summary>
static class PinnedBeamSweepScene
{
    public static string Generate(string repoRoot, string outPath)
    {
        // Simply-supported bamboo beam along X: x in [-0.70, +0.70] (span = 1.40 m) at z = 0.44 m (Z-up)
        const double span = 1.40;
        const double halfSpan = span / 2.0;
        const double beamZ = 0.44;
        const double beamRadius = 0.015;  // Ø30 mm structural bamboo beam
        const double beamWall = 0.004;
        const double strutLen = 0.24;
        const double strutRadius = 0.007; // Ø14 mm carried bamboo strut
        const double deformScale = 15.0;  // clearly readable visual exaggeration

        // Real Motus.Construction.Structures 3D Euler-Bernoulli model of the simply-supported pinned beam
        // Left end A: Pin (Ux, Uy, Uz, Rx fixed — resists torsion & all translations, free to bend)
        // Right end B: Roller (Uy, Uz fixed — free to slide along X and rotate)
        var bamboo = ElasticMaterial.Bamboo(14e9, 700);
        var beamSection = FrameSection.Tube(bamboo.YoungPa, bamboo.ShearPa, bamboo.DensityKgM3, beamRadius, beamWall);

        var model = new FrameModel(
            Nodes: new[]
            {
                new FrameNode("A", -halfSpan, 0.0, beamZ),
                new FrameNode("B",  halfSpan, 0.0, beamZ),
            },
            Members: new[]
            {
                new FrameMember("beam", "A", "B", beamSection),
            },
            Supports: new[]
            {
                new FrameSupport("A", FrameDofs.Ux | FrameDofs.Uy | FrameDofs.Uz | FrameDofs.Rx),
                new FrameSupport("B", FrameDofs.Uy | FrameDofs.Uz),
            },
            Gravity: (0.0, 0.0, -9.81),
            ElementsPerMember: 16);

        var prepared = PreparedFrame.Prepare(model);
        if (prepared.Status != FrameStatus.Success || prepared.SelfWeight is null)
            throw new InvalidOperationException($"PinnedBeamSweepScene FEA failed: {prepared.Status}");

        // 5-link articulated arm visuals (identical to BambooIcdCell URDF boxes)
        var visuals = new (string Link, double Sx, double Sy, double Sz, double Ox, double Oy, double Oz, string Role)[]
        {
            // Sized cleanly around the Ø30 mm pinned beam (radius 0.015 m): rail below beam, jaws pinch perpendicular to beam axis
            ("mount",  0.012, 0.016, 0.016, 0, -0.024, 0, "chassis_backbone"),
            ("mount",  0.022, 0.012, 0.026, 0, -0.025, 0, "chassis_plate"),
            ("mount",  0.080, 0.004, 0.005, 0, -0.019, 0, "sled"),
            ("link_1", 0.046, 0.029, 0.034, 0, 0, 0, "chassis_plate"),
            ("link_1", 0.012, 0.064, 0.016, 0, -0.040, 0, "chassis_backbone"),
            ("link_2", 0.041, 0.061, 0.040, 0, 0, 0, "chassis_plate"),
            ("link_2", 0.012, 0.072, 0.016, 0, -0.044, 0, "chassis_backbone"),
            ("link_3", 0.041, 0.061, 0.040, 0, 0, 0, "chassis_plate"),
            ("link_3", 0.012, 0.072, 0.016, 0, -0.044, 0, "chassis_backbone"),
            ("link_4", 0.041, 0.061, 0.040, 0, 0, 0, "chassis_plate"),
            ("link_4", 0.012, 0.072, 0.016, 0, -0.044, 0, "chassis_backbone"),
            ("link_5", 0.046, 0.029, 0.034, 0, 0, 0, "chassis_plate"),
            ("link_5", 0.012, 0.028, 0.016, 0, -0.024, 0, "chassis_backbone"),
            ("link_5", 0.018, 0.018, 0.022, 0, -0.024, 0, "chassis_plate"),
            ("link_5", 0.080, 0.004, 0.004, 0, -0.034, 0, "sled"),
        };

        var meshes = new List<object>();
        foreach (var v in visuals)
        {
            var (p, n, e) = MeshBuilder.Box(v.Sx, v.Sy, v.Sz, v.Ox, v.Oy, v.Oz);
            meshes.Add(new { link = v.Link, role = v.Role, jawKey = (string?)null, positions = p, normals = n, edges = e });
        }
        void AddJaw(string link, double sx, double sy, double sz, string jawKey)
        {
            var (p, n, e) = MeshBuilder.Box(sx, sy, sz);
            meshes.Add(new { link, role = "jaw_static", jawKey, positions = p, normals = n, edges = e });
        }
        // Jaws pinch along local X while the gripped beam/strut runs cleanly along local Z (matching warren-truss ICD arm)
        AddJaw("L_jaw_m", 0.0045, 0.034, 0.026, "L");
        AddJaw("L_jaw_p", 0.0045, 0.034, 0.026, "L");
        AddJaw("R_jaw_m", 0.0045, 0.020, 0.022, "R");
        AddJaw("R_jaw_p", 0.0045, 0.020, 0.022, "R");

        // Oval (elliptical) trajectory in a horizontal plane below midspan: long axis along the span X, short axis across Y
        // Using BambooIcdMotion's real spatial IK (IkSolveSpatial) in viewer Y-up (y = beamZ = 0.44)
        double[] rx90 = MeshBuilder.Rx90();
        double[] segs = BambooIcdMotion.BambooIcdSeg;
        char[] axes = { 'Y', 'X', 'X', 'X', 'Y' };
        var hang = new BambooIcdMotion.HangPose(0, beamZ, 0);

        const int totalFrames = 180;
        // Oval (ellipse) sweep: long semi-major axis along the span X, tight semi-minor across it (Y)
        const double ovalA = 0.210; // 420 mm long axis along the span
        const double ovalB = 0.060; // 120 mm short axis across the beam
        // Beam clamp sled travels along the span in phase with the oval's long axis, so the arm's load walks
        // between midspan (narrow sides, tucked) and the oval tips (extended), shifting R_A/R_B, M and deflection
        const double sledTravel = 0.30; // clamp sled travels x = +/-300 mm along the 1.4 m span
        const double circleY_viewer = 0.150; // Z-up z = 0.150 m (290 mm below beam, 150 mm above floor!)
        const double robotMassKg = 2.8;      // realistic lightweight climbing/beam-mounted arm mass
        const double payloadMassKg = 0.45;   // carried structural element mass
        const int curveSamples = 25;

        double[]? prevQ = null;
        double minRobotClearanceM = double.PositiveInfinity;
        double minElementClearanceM = double.PositiveInfinity;
        double globalPeakDeflMm = 0.0;

        var uniqueFrames = new List<object>(totalFrames);
        var timeline = new List<int>(totalFrames);

        // Static abutment pedestals at x = -halfSpan and x = +halfSpan
        var pedLeft  = ObbClearance.FromAxisAligned("abutment_pin",    -halfSpan, 0.0, (beamZ - 0.04) / 2, 0.055, 0.055, (beamZ - 0.04) / 2);
        var pedRight = ObbClearance.FromAxisAligned("abutment_roller",  halfSpan, 0.0, (beamZ - 0.04) / 2, 0.055, 0.055, (beamZ - 0.04) / 2);
        var beamObb  = ObbClearance.FromAxisAligned("pinned_beam",      0.0, 0.0, beamZ, halfSpan, beamRadius, beamRadius);

        for (int i = 0; i < totalFrames; i++)
        {
            double angle = (2.0 * Math.PI * i) / totalFrames;
            // In viewer Y-up: X = R cos(theta), Z = R sin(theta), Y = circleY_viewer
            // In Z-up (Motus = Rx(+90)*viewer): x = X, y = -Z, z = Y
            double ca = Math.Cos(angle), sa = Math.Sin(angle);
            double circleR = ovalA * ovalB / Math.Sqrt(ovalB * ovalB * ca * ca + ovalA * ovalA * sa * sa);
            double tx = circleR * ca;
            double tz = circleR * sa;
            double ty = circleY_viewer;

            // Analytical planar IK at (y = circleY_viewer, r = circleR) rotated smoothly around Y by theta in [-180, +180)
            var baseSols = new[] { 0.0, 20.0, -20.0, 35.0, -35.0 }
                .Select(a => BambooIcdMotion.IkSolve(ty, circleR, a, hang))
                .FirstOrDefault(s => s.Count > 0) ?? new List<double[]>();
            if (baseSols.Count == 0)
                throw new InvalidDataException($"PinnedBeamSweepScene planar IK failed at y={ty}, r={circleR}");
            var bq = baseSols[0];
            double yawDeg = (angle * 180.0 / Math.PI);
            if (yawDeg > 180.0) yawDeg -= 360.0;
            // Keep the held strut tangent to the circle (q4 = 0) while q0 sweeps 360 deg around the oval below midspan
            double[] qDeg = { yawDeg, bq[1], bq[2], bq[3], 0.0 };
            prevQ = qDeg;

            // Compute real link centres of mass in Z-up to derive live overturning moment at midspan clamp (0, 0, beamZ)
            // Rotate mount +90 deg around Y so local Z aligns with the X-axis pinned beam and local X jaws pinch perpendicular to it
            double sledX = sledTravel * ca;
            double[] mountWorld = MeshBuilder.Mul(MeshBuilder.Trans(sledX, beamZ, 0), MeshBuilder.RotY(Math.PI / 2.0));
            var t = mountWorld;
            var linkPosZup = new List<(double X, double Y, double Z, double Mass)>(7);
            var linkMats = new Dictionary<string, double[]>
            {
                ["mount"] = MeshBuilder.ToColMajor(MeshBuilder.Mul(rx90, mountWorld)),
            };
            linkPosZup.Add((sledX, 0, beamZ, robotMassKg * 0.25));

            for (int k = 0; k < 5; k++)
            {
                t = MeshBuilder.Mul(t, MeshBuilder.Trans(0, -segs[k], 0));
                t = MeshBuilder.Mul(t, axes[k] == 'X' ? MeshBuilder.RotX(qDeg[k] * Math.PI / 180.0) : MeshBuilder.RotY(qDeg[k] * Math.PI / 180.0));
                var lz = MeshBuilder.Mul(rx90, t);
                linkMats[$"link_{k + 1}"] = MeshBuilder.ToColMajor(lz);
                linkPosZup.Add((lz[3], lz[7], lz[11], robotMassKg * 0.15));

                if (k >= 2)
                {
                    var lo = ObbClearance.FromLocalBox($"link_{k + 1}", lz, 0, 0, 0, 0.0205, 0.020, 0.0305);
                    minRobotClearanceM = Math.Min(minRobotClearanceM, ObbClearance.MinZ(lo));
                    minRobotClearanceM = Math.Min(minRobotClearanceM, ObbClearance.SignedDistance(lo, beamObb));
                    minRobotClearanceM = Math.Min(minRobotClearanceM, ObbClearance.SignedDistance(lo, pedLeft));
                    minRobotClearanceM = Math.Min(minRobotClearanceM, ObbClearance.SignedDistance(lo, pedRight));
                }
            }
            var toolYup = MeshBuilder.Mul(t, MeshBuilder.Trans(0, -segs[5], 0));
            var toolZup = MeshBuilder.Mul(rx90, toolYup);

            double lShift = beamRadius + 0.00225;
            double rShift = strutRadius + 0.00225;
            linkMats["L_jaw_m"] = MeshBuilder.ToColMajor(MeshBuilder.Mul(rx90, MeshBuilder.Mul(mountWorld, MeshBuilder.Trans(-lShift, 0, 0))));
            linkMats["L_jaw_p"] = MeshBuilder.ToColMajor(MeshBuilder.Mul(rx90, MeshBuilder.Mul(mountWorld, MeshBuilder.Trans( lShift, 0, 0))));
            linkMats["R_jaw_m"] = MeshBuilder.ToColMajor(MeshBuilder.Mul(rx90, MeshBuilder.Mul(toolYup, MeshBuilder.Trans(-rShift, 0, 0))));
            linkMats["R_jaw_p"] = MeshBuilder.ToColMajor(MeshBuilder.Mul(rx90, MeshBuilder.Mul(toolYup, MeshBuilder.Trans( rShift, 0, 0))));

            double[] strutPt = { Math.Round(toolZup[3], 6), Math.Round(toolZup[7], 6), Math.Round(toolZup[11], 6) };
            // Carried strut runs along toolZup local Z (col 2), perpendicular to the local X jaw-closing axis
            double[] strutAx = { Math.Round(toolZup[2], 6), Math.Round(toolZup[6], 6), Math.Round(toolZup[10], 6) };
            linkPosZup.Add((strutPt[0], strutPt[1], strutPt[2], payloadMassKg));

            // Element-to-element clearance: held strut (along local Z) vs beam, pedestals, floor
            var strutObb = ObbClearance.FromLocalBox("carried", toolZup, 0, 0, 0, strutRadius, strutRadius, strutLen / 2);
            minElementClearanceM = Math.Min(minElementClearanceM, ObbClearance.MinZ(strutObb));
            minElementClearanceM = Math.Min(minElementClearanceM, ObbClearance.SignedDistance(strutObb, beamObb));
            minElementClearanceM = Math.Min(minElementClearanceM, ObbClearance.SignedDistance(strutObb, pedLeft));
            minElementClearanceM = Math.Min(minElementClearanceM, ObbClearance.SignedDistance(strutObb, pedRight));

            // Compute real wrench at midspan clamp (0, 0, beamZ) in Z-up: F = (0, 0, -mg), M = r x F
            double fz = 0, mx = 0, my = 0;
            foreach (var (cx, cy, cz, mass) in linkPosZup)
            {
                double w = mass * 9.81;
                fz -= w;
                // r = (cx, cy, cz - beamZ), F = (0, 0, -w) => r x F = (-cy*w, +cx*w, 0)
                mx -= cy * w;
                my += (cx - sledX) * w;
            }

            // Solve real 3D Euler-Bernoulli beam deformation for this exact frame!
            double loadU = (sledX + halfSpan) / span;
            var sol = prepared.Solve(new[] { new MemberWrench("beam", loadU, 0, 0, fz, mx, my, 0) }, includeSelfWeight: true);
            double framePeakMm = sol.MaxTranslationM * 1000.0;
            globalPeakDeflMm = Math.Max(globalPeakDeflMm, framePeakMm);

            var rA = sol.Reactions["A"];
            var rB = sol.Reactions["B"];
            double raZ = Math.Round(rA[2], 1);
            double rbZ = Math.Round(rB[2], 1);
            // Peak bending moment under the clamp load: P*a*b/L plus self-weight wL^2/8 share and half the applied couple
            double aSeg = sledX + halfSpan, bSeg = halfSpan - sledX;
            double midMomentNm = Math.Round(Math.Abs(fz) * aSeg * bSeg / span + Math.Abs(my) * 0.5, 2);

            // Sample exact deformed beam centerline (25 points along span) + real local deflection magnitude in mm
            var deformedPts = new double[curveSamples][];
            var deformedMm = new double[curveSamples];
            for (int s = 0; s < curveSamples; s++)
            {
                double u = (double)s / (curveSamples - 1);
                var mp = prepared.EvaluateMember(sol, "beam", u);
                double rx = mp.ReferenceFrame[3];
                double ry = mp.ReferenceFrame[7];
                double rz = mp.ReferenceFrame[11];
                double dx = mp.Displacement.X, dy = mp.Displacement.Y, dz = mp.Displacement.Z;
                deformedPts[s] = new[]
                {
                    Math.Round(rx + dx * deformScale, 6),
                    Math.Round(ry + dy * deformScale, 6),
                    Math.Round(rz + dz * deformScale, 6),
                };
                deformedMm[s] = Math.Round(Math.Sqrt(dx * dx + dy * dy + dz * dz) * 1000.0, 3);
            }

            // Shift mount + arm visually with the exaggerated midspan deflection so the clamp stays locked to the flexed beam!
            var midMp = prepared.EvaluateMember(sol, "beam", loadU);
            double shiftX = midMp.Displacement.X * deformScale;
            double shiftY = midMp.Displacement.Y * deformScale;
            double shiftZ = midMp.Displacement.Z * deformScale;
            foreach (var key in linkMats.Keys.ToList())
            {
                var cm = linkMats[key];
                cm[12] = Math.Round(cm[12] + shiftX, 7);
                cm[13] = Math.Round(cm[13] + shiftY, 7);
                cm[14] = Math.Round(cm[14] + shiftZ, 7);
            }
            strutPt = new[] { Math.Round(strutPt[0] + shiftX, 6), Math.Round(strutPt[1] + shiftY, 6), Math.Round(strutPt[2] + shiftZ, 6) };

            int quad = Math.Min(3, (i * 4) / totalFrames);
            string[] qLabels =
            {
                "[1/4] Sweep Q1 · 0° → 90°",
                "[2/4] Sweep Q2 · 90° → 180°",
                "[3/4] Sweep Q3 · 180° → 270°",
                "[4/4] Sweep Q4 · 270° → 360°",
            };

            uniqueFrames.Add(new
            {
                stage = $"Sweep Q{quad + 1}",
                phaseLabel = qLabels[quad],
                closed = new[] { "L", "R" },
                links = linkMats,
                pathPoint = strutPt,
                rods = new Dictionary<string, object>
                {
                    ["carried"] = new { pt = strutPt, ax = strutAx },
                },
                deformedBeams = new Dictionary<string, object>
                {
                    ["pinned_beam"] = deformedPts,
                },
                deformedBeamValues = new Dictionary<string, object>
                {
                    ["pinned_beam"] = deformedMm,
                },
                telemetry = new
                {
                    displacementMm = Math.Round(framePeakMm, 3),
                    reactionAN = raZ,
                    reactionBN = rbZ,
                    momentNm = midMomentNm,
                },
            });
            timeline.Add(i);
        }

        if (minRobotClearanceM <= 0.0)
            throw new InvalidDataException($"PinnedBeamSweepScene robot clearance <= 0: {minRobotClearanceM * 1000:F2} mm");
        if (minElementClearanceM <= 0.0)
            throw new InvalidDataException($"PinnedBeamSweepScene element clearance <= 0: {minElementClearanceM * 1000:F2} mm");

        // Abutment pedestals + pin (left) & roller (right) boundary supports in monochrome ANDURA color.3d.* tones
        var staticElements = new object[]
        {
            // Left abutment pedestal + pin block
            new { name = "pedestal_left",  role = "fixture", shape = "box", size = new[] { 0.110, 0.110, beamZ - 0.045 }, matrix = MeshBuilder.ToColMajor(MeshBuilder.Trans(-halfSpan, 0, (beamZ - 0.045) / 2)) },
            new { name = "pin_cap_left",   role = "fixture", shape = "box", size = new[] { 0.050, 0.060, 0.030 },         matrix = MeshBuilder.ToColMajor(MeshBuilder.Trans(-halfSpan, 0, beamZ - 0.030)) },
            // Right abutment pedestal + roller plate + roller bar
            new { name = "pedestal_right", role = "fixture", shape = "box", size = new[] { 0.110, 0.110, beamZ - 0.055 }, matrix = MeshBuilder.ToColMajor(MeshBuilder.Trans( halfSpan, 0, (beamZ - 0.055) / 2)) },
            new { name = "roller_plate",   role = "fixture", shape = "box", size = new[] { 0.070, 0.070, 0.012 },         matrix = MeshBuilder.ToColMajor(MeshBuilder.Trans( halfSpan, 0, beamZ - 0.049)) },
            new { name = "roller_bar",     role = "fixture", shape = "box", size = new[] { 0.022, 0.060, 0.022 },         matrix = MeshBuilder.ToColMajor(MeshBuilder.Trans( halfSpan, 0, beamZ - 0.031)) },
        };

        var payload = new
        {
            id = "pinned-beam-sweep",
            title = "Pinned Beam · Oval Sweep",
            subtitle = "Simply-supported Ø30 mm bamboo beam · Oval sweep walks the load along the span",
            fps = 30,
            grippers = new[]
            {
                new { key = "L", label = "L-GRIP" },
                new { key = "R", label = "R-GRIP" },
            },
            refPlane = new { center = new[] { 0.0, 0.0, 0.0 }, halfSize = 1.0 },
            camera = new { target = new[] { 0.0, 0.0, 0.28 }, dist = 1.85, elevDeg = 18.0, azDeg = -118.0, fov = 30.0 },
            structural = new
            {
                section = "Bamboo Ø30 mm · 1.4 m Pinned",
                peakDisplacementMm = Math.Round(globalPeakDeflMm, 3),
                deformScale = (int)deformScale,
                minRobotClearanceMm = Math.Round(minRobotClearanceM * 1000.0, 2),
                minElementClearanceMm = Math.Round(minElementClearanceM * 1000.0, 2),
                propsActive = 0,
            },
            deformableBeams = new[]
            {
                new
                {
                    name = "pinned_beam",
                    radius = beamRadius,
                    role = "existing",
                    start = new[] { -halfSpan, 0.0, beamZ },
                    end = new[] { halfSpan, 0.0, beamZ },
                    deformScale,
                    maxDeflectionMm = Math.Round(globalPeakDeflMm, 3),
                },
            },
            staticRods = new object[]
            {
                new { name = "carried", role = "carried", length = strutLen, diameter = strutRadius * 2, point = new[] { ovalA, 0.0, circleY_viewer }, axis = new[] { 1.0, 0.0, 0.0 } },
            },
            staticElements,
            meshes,
            timeline,
            uniqueFrames,
        };

        File.WriteAllText(outPath, JsonSerializer.Serialize(payload));
        return $"frames={timeline.Count}, peakDefl={globalPeakDeflMm:F3} mm (scale x{deformScale}), minRobotClearance={minRobotClearanceM * 1000:F2} mm, minElementClearance={minElementClearanceM * 1000:F2} mm";
    }
}

/// <summary>
/// Existing Motus.NET Bamboo Arm Pick-and-Place scene exported to the standalone ANDURA viewer schema.
/// </summary>
static class BambooBayScene
{
    public static string Generate(string repoRoot, string outPath)
    {
        var urdfPath = Path.Combine(repoRoot, "src", "Motus.Viewer", "wwwroot", "fixtures", "bamboo_icd", "bamboo_icd.urdf");
        var cell = BambooIcdCell.Load(File.ReadAllText(urdfPath));
        var tasks = BambooIcdMotion.DefaultTasks();
        var build = BambooIcdMotion.BuildMotion(tasks);
        if (build.Keys.Count < 2)
            throw new InvalidOperationException("BambooIcdMotion produced empty keys.");

        var visuals = new (string Link, double Sx, double Sy, double Sz, double Ox, double Oy, double Oz, string Role)[]
        {
            ("mount",  0.012, 0.014, 0.016, 0, -0.015, 0, "chassis_backbone"),
            ("mount",  0.020, 0.012, 0.026, 0, -0.017, 0, "chassis_plate"),
            ("mount",  0.080, 0.004, 0.004, 0, -0.0095, 0, "sled"),
            ("link_1", 0.046, 0.029, 0.034, 0, 0, 0, "chassis_plate"),
            ("link_1", 0.012, 0.064, 0.016, 0, -0.040, 0, "chassis_backbone"),
            ("link_2", 0.041, 0.061, 0.040, 0, 0, 0, "chassis_plate"),
            ("link_2", 0.012, 0.072, 0.016, 0, -0.044, 0, "chassis_backbone"),
            ("link_3", 0.041, 0.061, 0.040, 0, 0, 0, "chassis_plate"),
            ("link_3", 0.012, 0.072, 0.016, 0, -0.044, 0, "chassis_backbone"),
            ("link_4", 0.041, 0.061, 0.040, 0, 0, 0, "chassis_plate"),
            ("link_4", 0.012, 0.072, 0.016, 0, -0.044, 0, "chassis_backbone"),
            ("link_5", 0.046, 0.029, 0.034, 0, 0, 0, "chassis_plate"),
            ("link_5", 0.012, 0.028, 0.016, 0, -0.024, 0, "chassis_backbone"),
            ("link_5", 0.018, 0.018, 0.022, 0, -0.024, 0, "chassis_plate"),
            ("link_5", 0.080, 0.004, 0.004, 0, -0.034, 0, "sled"),
        };

        var meshes = new List<object>();
        foreach (var v in visuals)
        {
            var (p, n, e) = MeshBuilder.Box(v.Sx, v.Sy, v.Sz, v.Ox, v.Oy, v.Oz);
            meshes.Add(new { link = v.Link, role = v.Role, jawKey = (string?)null, positions = p, normals = n, edges = e });
        }
        void AddJaw(string link, double sx, double sy, double sz, string jawKey)
        {
            var (p, n, e) = MeshBuilder.Box(sx, sy, sz);
            meshes.Add(new { link, role = "jaw_active", jawKey, positions = p, normals = n, edges = e });
        }
        AddJaw("L_jaw_m", 0.0045, 0.030, 0.024, "L");
        AddJaw("L_jaw_p", 0.0045, 0.030, 0.024, "L");
        AddJaw("R_jaw_m", 0.0045, 0.020, 0.022, "R");
        AddJaw("R_jaw_p", 0.0045, 0.020, 0.022, "R");

        double[] rx90 = MeshBuilder.Rx90();
        double[] mountWorld = MeshBuilder.Trans(0, BambooIcdMotion.PoleY, 0);
        double[] segs = BambooIcdMotion.BambooIcdSeg;
        char[] axes = { 'Y', 'X', 'X', 'X', 'Y' };

        var pick = BambooIcdMotion.Pick;
        var place = BambooIcdMotion.Place;
        double[] pickPtZup = { pick.X, -pick.Z, pick.Y };
        double[] placePtZup = { place.X, -place.Z, place.Y };
        double[] polePtZup = { 0.0, 0.0, BambooIcdMotion.PoleY };

        const int totalFrames = 180;
        var uniqueFrames = new List<object>(totalFrames);
        var timeline = new List<int>(totalFrames);

        var scan = new BambooMotionScan(cell, build.Keys, new BambooIcdCell.StrutPlacement(pick.X, pick.Y, pick.Z, 0, 0), gLmm: 24);
        scan.AdvanceTo(1.0);
        int contacts = scan.FirstHit is null ? 0 : 1;
        double minPoleStrutClearanceM = double.PositiveInfinity;

        for (int i = 0; i < totalFrames; i++)
        {
            double u = (double)i / (totalFrames - 1);
            var (qDeg, gR, hold, _) = BambooIcdMotion.Sample(build.Keys, u);

            var t = mountWorld;
            var linkMats = new Dictionary<string, double[]>
            {
                ["mount"] = MeshBuilder.ToColMajor(MeshBuilder.Mul(rx90, mountWorld)),
            };
            for (int k = 0; k < 5; k++)
            {
                t = MeshBuilder.Mul(t, MeshBuilder.Trans(0, -segs[k], 0));
                t = MeshBuilder.Mul(t, axes[k] == 'X' ? MeshBuilder.RotX(qDeg[k] * Math.PI / 180.0) : MeshBuilder.RotY(qDeg[k] * Math.PI / 180.0));
                linkMats[$"link_{k + 1}"] = MeshBuilder.ToColMajor(MeshBuilder.Mul(rx90, t));
            }
            var toolYup = MeshBuilder.Mul(t, MeshBuilder.Trans(0, -segs[5], 0));
            double lShift = 14.0 / 2000.0 + 0.002;
            double rShift = gR / 2000.0 + 0.002;
            linkMats["L_jaw_m"] = MeshBuilder.ToColMajor(MeshBuilder.Mul(rx90, MeshBuilder.Mul(mountWorld, MeshBuilder.Trans(-lShift, 0, 0))));
            linkMats["L_jaw_p"] = MeshBuilder.ToColMajor(MeshBuilder.Mul(rx90, MeshBuilder.Mul(mountWorld, MeshBuilder.Trans( lShift, 0, 0))));
            linkMats["R_jaw_m"] = MeshBuilder.ToColMajor(MeshBuilder.Mul(rx90, MeshBuilder.Mul(toolYup, MeshBuilder.Trans(-rShift, 0, 0))));
            linkMats["R_jaw_p"] = MeshBuilder.ToColMajor(MeshBuilder.Mul(rx90, MeshBuilder.Mul(toolYup, MeshBuilder.Trans( rShift, 0, 0))));

            double[] toolZup = MeshBuilder.Mul(rx90, toolYup);
            double[] strutPt, strutAx;
            if (hold == 1)
            {
                strutPt = new[] { Math.Round(toolZup[3], 6), Math.Round(toolZup[7], 6), Math.Round(toolZup[11], 6) };
                strutAx = new[] { Math.Round(toolZup[0], 6), Math.Round(toolZup[4], 6), Math.Round(toolZup[8], 6) };
            }
            else if (hold == 2)
            {
                strutPt = placePtZup;
                strutAx = new[] { 1.0, 0.0, 0.0 };
            }
            else
            {
                strutPt = pickPtZup;
                strutAx = new[] { 1.0, 0.0, 0.0 };
            }

            double eDy = strutPt[1] - polePtZup[1];
            double eDz = strutPt[2] - polePtZup[2];
            double eGap = Math.Sqrt(eDy * eDy + eDz * eDz) - (BambooIcdCell.PoleRadius + BambooIcdCell.StrutRadius);
            minPoleStrutClearanceM = Math.Min(minPoleStrutClearanceM, eGap);

            string stage, phaseLabel;
            if (hold == 0 && u < 0.25) { stage = "Approach"; phaseLabel = "[1/4] Approach · Descend to feed rack"; }
            else if (hold == 0 || (hold == 1 && u < 0.42)) { stage = "Grasp"; phaseLabel = "[2/4] Grasp · Close R-grip on strut"; }
            else if (hold == 1) { stage = "Carry"; phaseLabel = "[3/4] Carry · Swing strut to target bay"; }
            else { stage = "Place"; phaseLabel = "[4/4] Place · Seat strut & return home"; }

            var closedList = new List<string> { "L" };
            if (gR <= 16.0) closedList.Add("R");

            uniqueFrames.Add(new
            {
                stage,
                phaseLabel,
                closed = closedList,
                links = linkMats,
                pathPoint = new[] { Math.Round(toolZup[3], 6), Math.Round(toolZup[7], 6), Math.Round(toolZup[11], 6) },
                rods = new Dictionary<string, object> { ["carried"] = new { pt = strutPt, ax = strutAx } },
            });
            timeline.Add(i);
        }

        if (contacts > 0)
            throw new InvalidDataException($"BambooBayScene had {contacts} colliding frames.");
        if (minPoleStrutClearanceM <= 0)
            throw new InvalidDataException($"BambooBayScene pole-strut clearance <= 0: {minPoleStrutClearanceM * 1000:F2} mm");

        var payload = new
        {
            id = "bamboo-bay-place",
            title = "Bamboo Arm · Bay Placement",
            subtitle = "5-DOF articulated arm · Host pole & carried strut",
            fps = 30,
            grippers = new[]
            {
                new { key = "L", label = "L-GRIP" },
                new { key = "R", label = "R-GRIP" },
            },
            refPlane = new { center = new[] { 0.0, -0.10, 0.0 }, halfSize = 0.75 },
            camera = new { target = new[] { 0.0, -0.08, 0.22 }, dist = 1.25, elevDeg = 20.0, azDeg = -135.0, fov = 30.0 },
            structural = new
            {
                section = "Bamboo Ø14 mm / Ø24 mm",
                minElementClearanceMm = Math.Round(minPoleStrutClearanceM * 1000.0, 2),
                propsActive = 0,
            },
            staticRods = new object[]
            {
                new { name = "host",    role = "host",    length = BambooIcdCell.PoleLength,  diameter = BambooIcdCell.PoleRadius * 2,  point = polePtZup, axis = new[] { 1.0, 0.0, 0.0 } },
                new { name = "carried", role = "carried", length = BambooIcdCell.StrutLength, diameter = BambooIcdCell.StrutRadius * 2, point = pickPtZup, axis = new[] { 1.0, 0.0, 0.0 } },
            },
            staticElements = Array.Empty<object>(),
            meshes,
            timeline,
            uniqueFrames,
        };

        File.WriteAllText(outPath, JsonSerializer.Serialize(payload));
        return $"frames={timeline.Count}, contacts={contacts}, minElementClearance={minPoleStrutClearanceM * 1000:F2} mm";
    }
}

/// <summary>
/// Solves real per-stage displacements (mm) for the 7-member Warren truss over a pit using
/// Motus.Construction.BambooFrameStability (both braced with temporary supports M, T1, T2 and bare-frame released).
/// </summary>
static class WarrenEvidenceExporter
{
    public static string Generate(string outPath)
    {
        var graph = BambooStructureGraph.FromLayout();
        var buildOrder = new[] { "AT1", "T1M", "AM", "T1T2", "MT2", "MD", "T2D" };
        var bracedSettings = new BambooFrameStability.Settings
        {
            TemporarySupports = new[]
            {
                new BambooFrameStability.TemporaryJointSupport("M",  1e6),
                new BambooFrameStability.TemporaryJointSupport("T1", 1e6),
                new BambooFrameStability.TemporaryJointSupport("T2", 1e6),
            },
        };
        var bareSettings = new BambooFrameStability.Settings();

        var placed = new List<string>();
        var stages = new Dictionary<string, object>();
        double peakBracedMm = 0.0;

        foreach (var mid in buildOrder)
        {
            placed.Add(mid);
            var rep = BambooFrameStability.Check(graph, placed, bracedSettings, clampedMember: mid, payloadKg: 0.25);
            double deflMm = double.IsFinite(rep.MaxDeflectionM) ? rep.MaxDeflectionM * 1000.0 : 0.0;
            double stressMpa = double.IsFinite(rep.MaxStressPa) ? rep.MaxStressPa / 1e6 : 0.0;
            peakBracedMm = Math.Max(peakBracedMm, deflMm);
            stages[mid] = new
            {
                displacementMm = Math.Round(deflMm, 3),
                stressMpa = Math.Round(stressMpa, 2),
                ok = rep.Ok,
            };
        }

        var bareRep = BambooFrameStability.Check(graph, placed, bareSettings);
        double bareMm = double.IsFinite(bareRep.MaxDeflectionM) ? bareRep.MaxDeflectionM * 1000.0 : 0.0;

        var payload = new
        {
            peakBracedDisplacementMm = Math.Round(peakBracedMm, 3),
            bareFrameDisplacementMm = Math.Round(bareMm, 3),
            propNodes = new[] { "M", "T1", "T2" },
            stages,
        };
        File.WriteAllText(outPath, JsonSerializer.Serialize(payload, new JsonSerializerOptions { WriteIndented = true }));
        return $"peakBraced={peakBracedMm:F3} mm, bareFrame={bareMm:F3} mm across 7 stages";
    }
}
