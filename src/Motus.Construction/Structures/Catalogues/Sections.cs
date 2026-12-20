namespace Motus.Construction.Structures;

public enum Evidence { Official, Manufacturer, Derived, Experimental }
public sealed record PropertySource(string Reference, Evidence Evidence, string? Url = null);

public sealed record ElasticMaterial(string Id, double YoungPa, double ShearPa, double DensityKgM3, PropertySource Source)
{
    internal void Validate()
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(Id);
        ArgumentException.ThrowIfNullOrWhiteSpace(Source?.Reference);
        StructuralInputs.Limit(YoungPa, nameof(YoungPa), true);
        StructuralInputs.Limit(ShearPa, nameof(ShearPa), true);
        StructuralInputs.Limit(DensityKgM3, nameof(DensityKgM3));
    }

    public static ElasticMaterial StructuralSteel { get; } = new("Steel", 210e9, 81e9, 7850,
        new("CTE DB-SE-A §4, elastic properties", Evidence.Official,
            "https://www.codigotecnico.org/pdf/Documentos/SE/DBSE-A.pdf"));

    public static ElasticMaterial Bamboo(double youngPa, double densityKgM3) =>
        new("Bamboo", youngPa, youngPa / 2.6, densityKgM3,
            new("Planner isotropic approximation, Poisson ratio 0.3", Evidence.Experimental));
}

/// <summary>Elastic properties about centroidal principal axes. J is the Saint-Venant torsion constant.</summary>
public sealed record SectionProfile(string Id, double AreaM2, double IyM4, double IzM4, double JM4,
    double WyM3, double WzM3, PropertySource Source)
{
    public double? WarpingM6 { get; init; }
    public double? CatalogueSteelKgM { get; init; }
    public bool Circular { get; private init; }

    public FrameSection WithMaterial(ElasticMaterial material)
    {
        ArgumentNullException.ThrowIfNull(material);
        material.Validate();
        ArgumentException.ThrowIfNullOrWhiteSpace(Id);
        ArgumentException.ThrowIfNullOrWhiteSpace(Source?.Reference);
        StructuralInputs.Limit(WarpingM6, nameof(WarpingM6));
        StructuralInputs.Limit(CatalogueSteelKgM, nameof(CatalogueSteelKgM), true);
        var section = new FrameSection(material.YoungPa * AreaM2, material.YoungPa * IyM4,
            material.YoungPa * IzM4, material.ShearPa * JM4, material.DensityKgM3 * AreaM2,
            AreaM2, WyM3, WzM3) { Circular = Circular };
        section.Validate(Id);
        if (!section.HasCompleteStressData) throw new ArgumentException("Section requires positive elastic moduli.");
        return section;
    }

    public static SectionProfile Tube(double outerRadiusM, double wallM)
    {
        StructuralInputs.Limit(outerRadiusM, nameof(outerRadiusM), true);
        StructuralInputs.Limit(wallM, nameof(wallM), true);
        if (wallM > outerRadiusM) throw new ArgumentOutOfRangeException(nameof(wallM));
        var s = FrameSection.Tube(1, 1, 1, outerRadiusM, wallM);
        return new(FormattableString.Invariant($"CHS {2000 * outerRadiusM:G12}x{1000 * wallM:G12}"),
            s.AreaM2, s.EIy, s.EIz, s.GJ, s.Wy, s.Wz,
            new("Concentric circular section from dimensions", Evidence.Derived)) { Circular = true };
    }
}

public static class EuropeanSections
{
    // Orange Book: dimensions in mm, area in cm², inertias in cm⁴, warping in dm⁶.
    private const string ExpansionCheckedOn = "2026-12-20";
    static SectionProfile Rolled(string id, int table, double height, double width, double kgM, double area,
        double iy, double iz, double torsion, double warping, string checkedOn = "2026-12-18") =>
        new(id, area * 1e-4, iy * 1e-8, iz * 1e-8, torsion * 1e-8,
            2e-5 * iy / height, 2e-5 * iz / width,
            new($"ArcelorMittal Orange Book, section properties, {id}, {checkedOn}", Evidence.Manufacturer,
                $"https://orangebook.arcelormittal.com/node/{table}"))
        { CatalogueSteelKgM = kgM, WarpingM6 = warping * 1e-6 };

    public static SectionProfile IPE100 { get; } = Rolled("IPE 100", 6, 100, 55, 8.1, 10.3, 171, 15.9, 1.16, .000350);
    public static SectionProfile HEA100 { get; } = Rolled("HE 100 A", 234, 96, 100, 16.7, 21.2, 349, 134, 5.28, .00258);
    public static SectionProfile HEB100 { get; } = Rolled("HE 100 B", 234, 100, 100, 20.4, 26, 450, 167, 9.33, .00338);
    public static SectionProfile IPE120 { get; } = Rolled("IPE 120", 6, 120, 64, 10.4, 13.2, 318, 27.7, 1.69, .000890, ExpansionCheckedOn);
    public static SectionProfile HEA120 { get; } = Rolled("HE 120 A", 234, 114, 120, 19.9, 25.3, 606, 231, 6.04, .00647, ExpansionCheckedOn);
    public static SectionProfile HEB120 { get; } = Rolled("HE 120 B", 234, 120, 120, 26.7, 34.0, 864, 318, 13.9, .00941, ExpansionCheckedOn);
    public static IReadOnlyList<SectionProfile> All { get; } = Array.AsReadOnly(new[] { IPE100, HEA100, HEB100, IPE120, HEA120, HEB120 });
}
