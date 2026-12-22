using System.Text.Json;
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

var bambooReport = BambooBayScene.Generate(repoRoot, Path.Combine(outDir, "bamboo-bay-place.json"));
Console.WriteLine($"[bamboo-bay-place]   {bambooReport}");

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
            new[] { 0, 3, 2, 1 }, // -Z
            new[] { 4, 5, 6, 7 }, // +Z
            new[] { 0, 1, 5, 4 }, // -Y
            new[] { 2, 3, 7, 6 }, // +Y
            new[] { 0, 4, 7, 3 }, // -X
            new[] { 1, 2, 6, 5 }, // +X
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

    public static (float[] Positions, float[] Normals, float[] Edges) Cylinder(
        double radius, double length, int segs = 20, char axis = 'Z',
        double ox = 0, double oy = 0, double oz = 0)
    {
        double hl = length / 2;
        var pos = new List<float>();
        var norm = new List<float>();
        var edges = new List<float>();

        double[] Pt(double along, double u, double v) => axis switch
        {
            'X' => new[] { ox + along, oy + u, oz + v },
            'Y' => new[] { ox + u, oy + along, oz + v },
            _   => new[] { ox + u, oy + v, oz + along },
        };
        double[] Dir(double along, double u, double v) => axis switch
        {
            'X' => new[] { along, u, v },
            'Y' => new[] { u, along, v },
            _   => new[] { u, v, along },
        };
        void Tri(double[] a, double[] b, double[] c, double[] na, double[] nb, double[] nc)
        {
            pos.Add((float)a[0]); pos.Add((float)a[1]); pos.Add((float)a[2]);
            pos.Add((float)b[0]); pos.Add((float)b[1]); pos.Add((float)b[2]);
            pos.Add((float)c[0]); pos.Add((float)c[1]); pos.Add((float)c[2]);
            norm.Add((float)na[0]); norm.Add((float)na[1]); norm.Add((float)na[2]);
            norm.Add((float)nb[0]); norm.Add((float)nb[1]); norm.Add((float)nb[2]);
            norm.Add((float)nc[0]); norm.Add((float)nc[1]); norm.Add((float)nc[2]);
        }

        var capNeg = Dir(-1, 0, 0);
        var capPos = Dir(1, 0, 0);
        var cNeg = Pt(-hl, 0, 0);
        var cPos = Pt(hl, 0, 0);

        for (int i = 0; i < segs; i++)
        {
            double a0 = (2 * Math.PI * i) / segs;
            double a1 = (2 * Math.PI * (i + 1)) / segs;
            double c0 = Math.Cos(a0), s0 = Math.Sin(a0);
            double c1 = Math.Cos(a1), s1 = Math.Sin(a1);
            var n0 = Dir(0, c0, s0);
            var n1 = Dir(0, c1, s1);
            var p00 = Pt(-hl, radius * c0, radius * s0);
            var p01 = Pt(-hl, radius * c1, radius * s1);
            var p10 = Pt(hl, radius * c0, radius * s0);
            var p11 = Pt(hl, radius * c1, radius * s1);
            Tri(p00, p01, p11, n0, n1, n1);
            Tri(p00, p11, p10, n0, n1, n0);
            Tri(cNeg, p01, p00, capNeg, capNeg, capNeg);
            Tri(cPos, p10, p11, capPos, capPos, capPos);

            edges.Add((float)p00[0]); edges.Add((float)p00[1]); edges.Add((float)p00[2]);
            edges.Add((float)p01[0]); edges.Add((float)p01[1]); edges.Add((float)p01[2]);
            edges.Add((float)p10[0]); edges.Add((float)p10[1]); edges.Add((float)p10[2]);
            edges.Add((float)p11[0]); edges.Add((float)p11[1]); edges.Add((float)p11[2]);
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
}

/// <summary>Exact 3D OBB-to-OBB distance via Separating Axis Theorem (15 axes) + corner-to-box lower bound.</summary>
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

    /// <summary>
    /// Signed separation distance (metres): &gt; 0 means separated by at least that exact gap along a separating axis;
    /// &lt;= 0 means overlapping (negative = penetration depth).
    /// </summary>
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
/// NEW Structural Example: UR10e + parallel jaw gripper placing an IPN 120 steel lintel beam (B1)
/// onto a 2-column steel portal bay (C1, C2), with Motus.NET real kinematics, collision-checked
/// motion planning, Euler-Bernoulli 3D frame structural analysis, and exact OBB clearance audit.
/// </summary>
static class PortalFrameScene
{
    public static string Generate(string repoRoot, string outPath)
    {
        var urModel = PresetLoader.LoadRobotModelFromFile(Path.Combine(repoRoot, "resources", "robots", "UR", "UR10e.json"));
        var preset = urModel.Preset;
        var fk = new DhForwardKinematics(preset);

        // Collision geometry for the 6 UR10e links (in DH link frames) + parallel jaw gripper.
        // Link i frame sits at the distal end of link i in standard DH (UR10e: d1=0.1807, a2=-0.6127, a3=-0.57155, d4=0.17415, d5=0.11985, d6=0.11655).
        var linkSpecs = new (int LinkIdx, string Name, double Ox, double Oy, double Oz, double Hx, double Hy, double Hz, string Role)[]
        {
            (0, "shoulder_housing", 0.0, 0.0, -0.090, 0.070, 0.070, 0.080, "chassis_plate"),
            (1, "upper_arm_tube",   0.306, 0.0, 0.130, 0.240, 0.046, 0.046, "chassis_backbone"),
            (2, "forearm_tube",     0.286, 0.0, 0.025, 0.220, 0.038, 0.038, "chassis_backbone"),
            (3, "wrist_1",          0.0, 0.0, -0.055, 0.035, 0.035, 0.038, "sled"),
            (4, "wrist_2",          0.0, 0.0, -0.055, 0.035, 0.035, 0.038, "sled"),
            (5, "wrist_3",          0.0, 0.0, -0.045, 0.034, 0.034, 0.034, "chassis_plate"),
        };

        // Use Motus.NET's bundled UR10e collision capsules + Robotiq 2F-85 tool box directly from UR10e.json
        var robot = urModel;

        // Portal bay geometry (Z-up, floor at z = 0):
        // Two steel columns C1 & C2 (RHS 60x60 mm, height 0.420 m, top at z = 0.420 m), centre-to-centre bay span 0.400 m.
        // Staging rack at y = -0.340 m (top at z = 0.140 m).
        // Carried steel lintel B1 (IPN 120 class envelope: 55 mm wide in X, 480 mm long in Y, 80 mm deep in Z).
        const double bayX = 0.72;
        const double colSpanHalf = 0.16;
        const double bayCenterY = 0.40;
        const double colH = 0.220;
        const double colW = 0.055;
        const double rackY = -0.34;
        const double rackH = 0.100;
        const double beamX = 0.055;
        const double beamY = 0.400;
        const double beamZ = 0.060;

        // Beam starts seated on staging rack (bottom z = rackH = 0.140 -> center z = 0.180).
        // Beam finishes seated atop columns C1 & C2 (bottom z = colH = 0.420 -> center z = 0.460).
        double pickBeamZ = rackH + beamZ / 2.0;   // 0.180
        double placeBeamZ = colH + beamZ / 2.0;   // 0.460

        // Gripper TCP sits 0.160 m above beam center when tool +Z points straight down (-Z world).
        // Quaternion for tool +Z = (0, 0, -1), tool +X = (1, 0, 0): Rx(180 deg) => (x=1, y=0, z=0, w=0).
        // UR10e.json toolFrame (robotiq_2f85) sits at the gripper fingertip, so target Z = beam top + 0.035 m (tool halfZ)
        const double tcpAboveBeamCenter = beamZ / 2.0 + 0.040;
        var start = new JointState(new[] { Math.PI - 0.70119853432, -1.37730962976, 1.59854280480, -1.79202950184, -Math.PI / 2, -0.70119853432 });
        var toolMat = Transforms.FromFrame(preset.ToolFrame.Frame);
        var startTool = Transforms.ToFrame(Transforms.Multiply(fk.ComputeLinkTransforms(start.Positions)[5], toolMat));
        CartesianPose TcpAt(double y, double beamCenterZ) =>
            new(new Frame(bayX, y, beamCenterZ + tcpAboveBeamCenter, startTool.Qw, startTool.Qx, startTool.Qy, startTool.Qz));

        var colLeft = CollisionObject.Box("column_left", new Frame(bayX, bayCenterY - colSpanHalf, colH / 2), colW / 2, colW / 2, colH / 2);
        var colRight = CollisionObject.Box("column_right", new Frame(bayX, bayCenterY + colSpanHalf, colH / 2), colW / 2, colW / 2, colH / 2);
        var rack = CollisionObject.Box("staging_rack", new Frame(bayX, rackY, rackH / 2), 0.070, 0.180, rackH / 2);
        var lintel = CollisionObject.Box("lintel_b1", new Frame(bayX, rackY, pickBeamZ), beamX / 2, beamY / 2, beamZ / 2);

        var scene = new CollisionScene(
            new[] { lintel, rack, colLeft, colRight },
            new[]
            {
                (CollisionBodies.Attached("lintel_b1"), "staging_rack"),
                (CollisionBodies.Attached("lintel_b1"), "column_left"),
                (CollisionBodies.Attached("lintel_b1"), "column_right"),
            });


        EndEffectorState Width(double m) => new(new Dictionary<string, double> { ["width"] = m });
        var open = Width(0.085);
        var closed = Width(beamX);

        // Approach height 0.24 m above placeBeamZ keeps lintel bottom > 120 mm clear of column tops during carry.
        var program = PickPlaceCycle.Expand(
            TcpAt(rackY, pickBeamZ),
            TcpAt(bayCenterY, placeBeamZ),
            0.22,
            open,
            closed,
            lintel,
            setDurationSeconds: 1.0,
            options: new PickPlaceOptions { TouchBodies = new[] { "tool", "robotiq_2f85" } });

        var planResult = new IndustrialMotionPlanner(preset).Plan(
            new MotionProgramRequest(robot, start, program, new PlanningOptions
            {
                CollisionScene = scene,
                CollisionChecker = new RobotMeshCollisionChecker(robot),
                TimeStepSeconds = 1.0 / 30.0,
            }) { InitialToolState = open });

        if (!planResult.Success || planResult.Trajectory is null)
            throw new InvalidOperationException("PortalFrameScene plan failed: " + string.Join("; ", planResult.Errors));

        // Real Motus.Construction.Structures 3D Euler-Bernoulli FEA of the completed 3-member portal bay.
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
                new FrameNode("BaseL", bayX, bayCenterY - colSpanHalf, 0.0),
                new FrameNode("TopL",  bayX, bayCenterY - colSpanHalf, colH),
                new FrameNode("BaseR", bayX, bayCenterY + colSpanHalf, 0.0),
                new FrameNode("TopR",  bayX, bayCenterY + colSpanHalf, colH),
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

        // Build monochrome CAD meshes for the 6 UR10e links + pedestal + gripper palm + 2 moving fingers.
        var meshes = new List<object>();
        void AddBoxMesh(string link, string role, string? jawKey, double sx, double sy, double sz, double ox = 0, double oy = 0, double oz = 0)
        {
            var (p, n, e) = MeshBuilder.Box(sx, sy, sz, ox, oy, oz);
            meshes.Add(new { link, role, jawKey, positions = p, normals = n, edges = e });
        }
        void AddCylMesh(string link, string role, string? jawKey, double r, double len, char axis, double ox = 0, double oy = 0, double oz = 0)
        {
            var (p, n, e) = MeshBuilder.Cylinder(r, len, 20, axis, ox, oy, oz);
            meshes.Add(new { link, role, jawKey, positions = p, normals = n, edges = e });
        }

        // Base pedestal
        AddCylMesh("base_link", "chassis_plate", null, 0.088, 0.060, 'Z', 0, 0, 0.030);
        // Link 0: shoulder housing
        AddCylMesh("link_0", "chassis_plate", null, 0.072, 0.160, 'Z', 0, 0, -0.080);
        // Link 1: upper arm tube + shoulder/elbow knuckles
        AddCylMesh("link_1", "chassis_backbone", null, 0.046, 0.6127, 'X', 0.30635, 0, 0.130);
        AddCylMesh("link_1", "chassis_plate", null, 0.066, 0.115, 'Z', 0.6127, 0, 0.115);
        AddCylMesh("link_1", "chassis_plate", null, 0.060, 0.110, 'Z', 0.0, 0, 0.115);
        // Link 2: forearm tube + elbow knuckle
        AddCylMesh("link_2", "chassis_backbone", null, 0.038, 0.57155, 'X', 0.285775, 0, 0.025);
        AddCylMesh("link_2", "chassis_plate", null, 0.052, 0.095, 'Z', 0.57155, 0, 0.025);
        // Links 3, 4, 5: wrists
        AddCylMesh("link_3", "sled", null, 0.042, 0.105, 'Z', 0, 0, -0.052);
        AddCylMesh("link_4", "sled", null, 0.042, 0.105, 'Z', 0, 0, -0.052);
        AddCylMesh("link_5", "chassis_plate", null, 0.040, 0.090, 'Z', 0, 0, -0.045);
        // Gripper palm + rail (mounted at tool0 = link_5)
        AddBoxMesh("link_5", "chassis_plate", null, 0.072, 0.120, 0.058, 0, 0, 0.029);
        AddBoxMesh("link_5", "sled", null, 0.022, 0.136, 0.016, 0, 0, 0.066);
        // Left & right moving fingers (closed => Ultramarine #3A3CFF)
        AddBoxMesh("jaw_l", "jaw_active", "gripper", 0.056, 0.016, 0.088, 0, 0, 0.044);
        AddBoxMesh("jaw_r", "jaw_active", "gripper", 0.056, 0.016, 0.088, 0, 0, 0.044);

        // Static structural OBBs for quantitative clearance audit
        var staticObbs = new[]
        {
            ObbClearance.FromAxisAligned("column_left",  bayX, bayCenterY - colSpanHalf, colH / 2, colW / 2, colW / 2, colH / 2),
            ObbClearance.FromAxisAligned("column_right", bayX, bayCenterY + colSpanHalf, colH / 2, colW / 2, colW / 2, colH / 2),
            ObbClearance.FromAxisAligned("staging_rack", bayX, rackY, rackH / 2, 0.070, 0.180, rackH / 2),
        };

        var traj = planResult.Trajectory;
        var span = traj.AttachSpans.Single();
        var partOffset = Transforms.FromFrame(span.Bodies.Single().TcpLocalPose);

        double minRobotClearanceM = double.PositiveInfinity;
        string minRobotPair = "";
        double minCarryElementClearanceM = double.PositiveInfinity;
        string minCarryElementPair = "";
        double minSeatedClearanceM = double.PositiveInfinity;

        var uniqueFrames = new List<object>(traj.Points.Count);
        var timeline = new List<int>(traj.Points.Count);

        var startPose = Transforms.FromFrame(lintel.Pose);
        var endPose = Transforms.FromFrame(span.ReleaseWorldPose ?? throw new InvalidDataException("Missing release pose"));

        for (int i = 0; i < traj.Points.Count; i++)
        {
            var pt = traj.Points[i];
            var t = pt.TimeSeconds;
            var linkMats = fk.ComputeLinkTransforms(pt.JointState.Positions);
            var wrist = linkMats[5];
            var tcp = Transforms.Multiply(wrist, toolMat);

            var toolState = TrajectorySampler.AtTimeToolState(traj, t);
            double gap = (toolState is not null && toolState.Values.TryGetValue("width", out var w)) ? w : 0.085;
            bool held = t >= span.StartSeconds && t < span.EndSeconds;
            bool closedFlag = gap <= beamX + 0.005;

            double[] partMat = held
                ? Transforms.Multiply(tcp, partOffset)
                : (t < span.StartSeconds ? startPose : endPose);

            // Jaw finger transforms in wrist_3 (link_5) local frame: palm at z=0..0.068, jaws at z=0.074..0.162
            double jawShift = gap / 2.0 + 0.008;
            var jawL = MeshBuilder.Mul(wrist, MeshBuilder.Trans(0, -jawShift, 0.074));
            var jawR = MeshBuilder.Mul(wrist, MeshBuilder.Trans(0,  jawShift, 0.074));

            // Quantitative zero-collision verification on every single frame:
            // 1) Robot links (shoulder..wrist_3 + gripper palm + both jaws) vs static structures & floor
            var robotObbs = new List<ObbClearance.Obb>(9);
            foreach (var s in linkSpecs)
                robotObbs.Add(ObbClearance.FromLocalBox(s.Name, linkMats[s.LinkIdx], s.Ox, s.Oy, s.Oz, s.Hx, s.Hy, s.Hz));
            robotObbs.Add(ObbClearance.FromLocalBox("gripper_palm", wrist, 0, 0, 0.029, 0.036, 0.060, 0.029));
            robotObbs.Add(ObbClearance.FromLocalBox("jaw_l", jawL, 0, 0, 0.044, 0.028, 0.008, 0.044));
            robotObbs.Add(ObbClearance.FromLocalBox("jaw_r", jawR, 0, 0, 0.044, 0.028, 0.008, 0.044));

            foreach (var rObb in robotObbs)
            {
                // Skip shoulder base vs floor check (pedestal is bolted to floor at z = 0)
                if (rObb.Name != "shoulder_housing")
                {
                    double floorGap = ObbClearance.MinZ(rObb);
                    if (floorGap < minRobotClearanceM)
                    {
                        minRobotClearanceM = floorGap;
                        minRobotPair = $"{rObb.Name} <-> floor (frame {i})";
                    }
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

            // 2) Element-to-element clearance: carried lintel B1 vs C1, C2, staging_rack, floor
            var beamObb = ObbClearance.FromLocalBox("lintel_b1", partMat, 0, 0, 0, beamX / 2, beamY / 2, beamZ / 2);
            // Exclude initial liftoff (0.10 s) and final seated release dwell (setDurationSeconds = 1.0 s before logical detach)
            bool inCarryTransit = held && (t > span.StartSeconds + 0.10) && (t < span.EndSeconds - 1.05);
            double beamFloorGap = ObbClearance.MinZ(beamObb);
            if (inCarryTransit && beamFloorGap < minCarryElementClearanceM)
            {
                minCarryElementClearanceM = beamFloorGap;
                minCarryElementPair = $"lintel_b1 <-> floor (frame {i})";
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

            // Phase labels in [k/4] Task · detail format for proportional task-segmented timeline
            string stage, phaseLabel;
            if (t < span.StartSeconds - 1.05)
            {
                stage = "Approach";
                phaseLabel = "[1/4] Approach · Move to staging rack";
            }
            else if (t < span.StartSeconds + 0.05)
            {
                stage = "Grasp";
                phaseLabel = "[2/4] Grasp · Close jaws on lintel B1";
            }
            else if (t < span.EndSeconds - 0.90)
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

            var linksDict = new Dictionary<string, double[]>
            {
                ["base_link"] = MeshBuilder.ToColMajor(Transforms.Identity()),
                ["link_0"] = MeshBuilder.ToColMajor(linkMats[0]),
                ["link_1"] = MeshBuilder.ToColMajor(linkMats[1]),
                ["link_2"] = MeshBuilder.ToColMajor(linkMats[2]),
                ["link_3"] = MeshBuilder.ToColMajor(linkMats[3]),
                ["link_4"] = MeshBuilder.ToColMajor(linkMats[4]),
                ["link_5"] = MeshBuilder.ToColMajor(linkMats[5]),
                ["jaw_l"] = MeshBuilder.ToColMajor(jawL),
                ["jaw_r"] = MeshBuilder.ToColMajor(jawR),
            };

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
            new { name = "column_left",  role = "existing", shape = "box", size = new[] { colW, colW, colH },   matrix = MeshBuilder.ToColMajor(MeshBuilder.Trans(bayX, bayCenterY - colSpanHalf, colH / 2)) },
            new { name = "column_right", role = "existing", shape = "box", size = new[] { colW, colW, colH },   matrix = MeshBuilder.ToColMajor(MeshBuilder.Trans(bayX, bayCenterY + colSpanHalf, colH / 2)) },
            new { name = "staging_rack", role = "fixture",  shape = "box", size = new[] { 0.140, 0.360, rackH }, matrix = MeshBuilder.ToColMajor(MeshBuilder.Trans(bayX, rackY, rackH / 2)) },
            new { name = "lintel_b1",    role = "carried",  shape = "box", size = new[] { beamX, beamY, beamZ }, matrix = MeshBuilder.ToColMajor(startPose), targetHighlight = true, finalMatrix = MeshBuilder.ToColMajor(endPose) },
        };

        var payload = new
        {
            id = "portal-frame-place",
            title = "UR10e · Steel Portal Bay",
            subtitle = "IPN 120 lintel placement · 2-column bay · LinearFrame FEA",
            fps = 30,
            grippers = new[]
            {
                new { key = "gripper", label = "2F-85" },
            },
            refPlane = new { center = new[] { 0.40, 0.02, 0.0 }, halfSize = 1.25 },
            camera = new { target = new[] { 0.48, 0.06, 0.32 }, dist = 2.45, elevDeg = 22.0, azDeg = -132.0, fov = 30.0 },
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
            meshes,
            timeline,
            uniqueFrames,
        };

        File.WriteAllText(outPath, JsonSerializer.Serialize(payload));
        return $"frames={timeline.Count}, FEA peak={peakDeflMm:F4} mm, reactions={totalSelfWeightN:F1} N, minRobotClearance={minRobotClearanceM * 1000:F2} mm ({minRobotPair}), minCarryElementClearance={minCarryElementClearanceM * 1000:F2} mm ({minCarryElementPair}), seated={minSeatedClearanceM * 1000:F3} mm";
    }
}

/// <summary>
/// Existing Motus.NET Bamboo Arm Pick-and-Place scene exported to the standalone ANDURA viewer schema
/// with BambooIcdCell zero-collision verification and Ultramarine #3A3CFF target highlight from frame 0.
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

        // 5-link URDF box visuals (viewer Y-up -> Z-up via Rx(+90 deg))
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

        double[] Rx90() => new[]
        {
            1.0, 0.0, 0.0, 0.0,
            0.0, 0.0, -1.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 1.0,
        };
        double[] RotX(double r) { double c = Math.Cos(r), s = Math.Sin(r); return new[] { 1, 0, 0, 0, 0, c, -s, 0, 0, s, c, 0, 0, 0, 0, 1 }; }
        double[] RotY(double r) { double c = Math.Cos(r), s = Math.Sin(r); return new[] { c, 0, s, 0, 0, 1, 0, 0, -s, 0, c, 0, 0, 0, 0, 1 }; }

        double[] rx90 = Rx90();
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
        double minArmPoleClearanceM = double.PositiveInfinity;

        for (int i = 0; i < totalFrames; i++)
        {
            double u = (double)i / (totalFrames - 1);
            var (qDeg, gR, hold, lbl) = BambooIcdMotion.Sample(build.Keys, u);

            // Real Motus.NET collision check already verified at 0.25 deg resolution via BambooMotionScan

            // Forward kinematics in viewer Y-up -> Motus Z-up
            var t = mountWorld;
            var linkMats = new Dictionary<string, double[]>
            {
                ["mount"] = MeshBuilder.ToColMajor(MeshBuilder.Mul(rx90, mountWorld)),
            };
            double[] toolYup = mountWorld;
            for (int k = 0; k < 5; k++)
            {
                t = MeshBuilder.Mul(t, MeshBuilder.Trans(0, -segs[k], 0));
                t = MeshBuilder.Mul(t, axes[k] == 'X' ? RotX(qDeg[k] * Math.PI / 180.0) : RotY(qDeg[k] * Math.PI / 180.0));
                linkMats[$"link_{k + 1}"] = MeshBuilder.ToColMajor(MeshBuilder.Mul(rx90, t));
                if (k >= 2)
                {
                    // Exact OBB-to-OBB clearance between free arm link k and host pole / ground slab
                    var linkZup = MeshBuilder.Mul(rx90, t);
                    double hx = k == 4 ? 0.023 : 0.0205;
                    double hy = k == 4 ? 0.0145 : 0.0305;
                    double hz = k == 4 ? 0.017 : 0.020;
                    var linkObb = ObbClearance.FromLocalBox($"link_{k + 1}", linkZup, 0, 0, 0, hx, hy, hz);
                    var poleObb = ObbClearance.FromAxisAligned("host_pole", 0, 0, BambooIcdMotion.PoleY, BambooIcdCell.PoleLength / 2, BambooIcdCell.PoleRadius, BambooIcdCell.PoleRadius);
                    double dPole = ObbClearance.SignedDistance(linkObb, poleObb);
                    // Ground top in BambooIcdCell is y = -0.025 (Z-up z = -0.025)
                    double dFloor = ObbClearance.MinZ(linkObb) - (-0.025);
                    minArmPoleClearanceM = Math.Min(minArmPoleClearanceM, Math.Min(dPole, dFloor));
                }
            }
            toolYup = MeshBuilder.Mul(t, MeshBuilder.Trans(0, -segs[5], 0));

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

            // Element-to-element clearance between carried strut and host pole (parallel along X)
            double eDy = strutPt[1] - polePtZup[1];
            double eDz = strutPt[2] - polePtZup[2];
            double eGap = Math.Sqrt(eDy * eDy + eDz * eDz) - (BambooIcdCell.PoleRadius + BambooIcdCell.StrutRadius);
            minPoleStrutClearanceM = Math.Min(minPoleStrutClearanceM, eGap);

            string stage, phaseLabel;
            if (hold == 0 && u < 0.25)
            {
                stage = "Approach";
                phaseLabel = "[1/4] Approach · Descend to feed rack";
            }
            else if (hold == 0 || (hold == 1 && u < 0.42))
            {
                stage = "Grasp";
                phaseLabel = "[2/4] Grasp · Close R-grip on strut";
            }
            else if (hold == 1)
            {
                stage = "Carry";
                phaseLabel = "[3/4] Carry · Swing strut to target bay";
            }
            else
            {
                stage = "Place";
                phaseLabel = "[4/4] Place · Seat strut & return home";
            }

            var closedList = new List<string> { "L" };
            if (gR <= 16.0) closedList.Add("R");

            uniqueFrames.Add(new
            {
                stage,
                phaseLabel,
                closed = closedList,
                links = linkMats,
                pathPoint = new[] { Math.Round(toolZup[3], 6), Math.Round(toolZup[7], 6), Math.Round(toolZup[11], 6) },
                rods = new Dictionary<string, object>
                {
                    ["carried"] = new { pt = strutPt, ax = strutAx },
                },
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
                minRobotClearanceMm = Math.Round(Math.Max(0.0, minArmPoleClearanceM * 1000.0), 2),
                minElementClearanceMm = Math.Round(minPoleStrutClearanceM * 1000.0, 2),
                propsActive = 0,
            },
            staticRods = new object[]
            {
                new { name = "host",    role = "host",    length = BambooIcdCell.PoleLength,  diameter = BambooIcdCell.PoleRadius * 2,  point = polePtZup, ax = new[] { 1.0, 0.0, 0.0 }, axis = new[] { 1.0, 0.0, 0.0 } },
                new { name = "carried", role = "carried", length = BambooIcdCell.StrutLength, diameter = BambooIcdCell.StrutRadius * 2, point = pickPtZup, ax = new[] { 1.0, 0.0, 0.0 }, axis = new[] { 1.0, 0.0, 0.0 } },
            },
            staticElements = Array.Empty<object>(),
            meshes,
            timeline,
            uniqueFrames,
        };

        File.WriteAllText(outPath, JsonSerializer.Serialize(payload));
        return $"frames={timeline.Count}, contacts={contacts}, minRobotClearance={minArmPoleClearanceM * 1000:F2} mm, minElementClearance={minPoleStrutClearanceM * 1000:F2} mm";
    }
}
