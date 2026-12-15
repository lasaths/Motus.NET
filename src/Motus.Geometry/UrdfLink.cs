namespace Motus.Geometry;

/// <summary>In-memory URDF link: visual/collision geometry plus optional mass and material tint.</summary>
public sealed class UrdfLink
{
    public UrdfLink(
        string name,
        IReadOnlyList<UrdfGeometry>? visuals = null,
        IReadOnlyList<UrdfGeometry>? collisions = null,
        double? mass = null,
        double? r = null, double? g = null, double? b = null, double? a = null)
    {
        if (string.IsNullOrWhiteSpace(name))
            throw new ArgumentException("Link name is required.", nameof(name));

        Name = name;
        Visuals = visuals ?? [];
        Collisions = collisions ?? [];
        if (mass is { } kg)
        {
            if (!double.IsFinite(kg) || kg < 0)
                throw new ArgumentOutOfRangeException(nameof(mass));
            Inertial = new LinkInertial(kg, 0, 0, 0, Ixx: 1e-6, Iyy: 1e-6, Izz: 1e-6);
        }
        R = r; G = g; B = b; A = a;
    }

    public string Name { get; }
    public IReadOnlyList<UrdfGeometry> Visuals { get; }
    public IReadOnlyList<UrdfGeometry> Collisions { get; }
    public double? Mass => Inertial?.MassKg;
    public LinkInertial? Inertial { get; }

    public UrdfLink(LinkInertial inertial, string name, IReadOnlyList<UrdfGeometry>? visuals = null,
        IReadOnlyList<UrdfGeometry>? collisions = null, double? r = null, double? g = null, double? b = null, double? a = null)
        : this(name, visuals, collisions, null, r, g, b, a)
    {
        ArgumentNullException.ThrowIfNull(inertial);
        double[] values = [inertial.MassKg, inertial.ComX, inertial.ComY, inertial.ComZ,
            inertial.Roll, inertial.Pitch, inertial.Yaw, inertial.Ixx, inertial.Ixy, inertial.Ixz,
            inertial.Iyy, inertial.Iyz, inertial.Izz];
        if (inertial.MassKg < 0 || !values.All(double.IsFinite))
            throw new ArgumentOutOfRangeException(nameof(inertial));
        Inertial = inertial;
    }

    /// <summary>Optional RGBA tint (0-1) applied to the first visual's material; null means unspecified.</summary>
    public double? R { get; }
    public double? G { get; }
    public double? B { get; }
    public double? A { get; }
}
