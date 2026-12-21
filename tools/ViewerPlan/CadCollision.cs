using System.Text.Json;
using Motus.Core;
using Motus.Geometry;
using Motus.Presets;

// Use the identical local triangles that Three.js renders, including baked CAD origins.
internal static class CadCollision
{
    internal static TreeFkCollisionChecker Load(string folder, KinematicTree tree, UrdfRobot ur, string[] drivers)
    {
        using var manifest = JsonDocument.Parse(File.ReadAllText(Path.Combine(folder, "links.json")));
        using var reader = new BinaryReader(File.OpenRead(Path.Combine(folder, "links.bin")));
        var links = new List<LinkCollisionGeometry>();
        foreach (var piece in manifest.RootElement.EnumerateArray())
        {
            string name = piece.GetProperty("name").GetString()!;
            int n = piece.GetProperty("vertices").GetInt32();
            int m = piece.GetProperty("indices").GetInt32();
            if (!name.StartsWith("robotiq_", StringComparison.Ordinal))
            {
                reader.BaseStream.Seek(checked(12L*n + 4L*m), SeekOrigin.Current);
                continue;
            }
            var vertices = new double[n][];
            for (int i = 0; i < n; i++)
                vertices[i] = new double[] { reader.ReadSingle(), reader.ReadSingle(), reader.ReadSingle() };
            var indices = new int[m];
            for (int i = 0; i < m; i++) indices[i] = reader.ReadInt32();
            links.Add(new LinkCollisionGeometry(tree.IndexOfLink(name), name,
                CollisionObject.Mesh(name, Frame.Identity, vertices.ToList(), indices.ToList())));
        }
        if (links.Select(l => l.LinkIndex).Distinct().Count() != 10 || reader.BaseStream.Position != reader.BaseStream.Length)
            throw new InvalidDataException("Incomplete Robotiq CAD data");
        return new TreeFkCollisionChecker(new RobotModel(ur.Preset, new RobotCollisionModel(links), drivers),
            tree, ur.Chain, drivers);
    }
}
