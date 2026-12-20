namespace Motus.Construction.Structures;

/// <summary>
/// Optional taper-flange IPN profiles from ArcelorMittal's V2026-1 sales programme.
/// These elastic section properties do not specify a steel grade or design resistance.
/// </summary>
public static class IpnSections
{
    private const string SourceUrl =
        "https://sections.arcelormittal.com/repository2/Sections/Sections_MB_ArcelorMittal_FR_EN_DE_V2026-1.pdf#page=101";

    // Source units: area in cm², inertias and torsion in cm⁴, elastic moduli in cm³,
    // warping in thousands of cm⁶. Warping is retained as metadata only.
    private static SectionProfile FromCatalogue(string id, double kgM, double area, double iy, double iz,
        double wy, double wz, double torsion, double warping) =>
        new(id, area * 1e-4, iy * 1e-8, iz * 1e-8, torsion * 1e-8, wy * 1e-6, wz * 1e-6,
            new($"ArcelorMittal Sections and Merchant Bars V2026-1, IPN properties, {id}", Evidence.Manufacturer, SourceUrl))
        { CatalogueSteelKgM = kgM, WarpingM6 = warping * 1e-9 };

    public static SectionProfile IPN120 { get; } = FromCatalogue("IPN 120", 11.1, 14.2, 328.0, 21.50, 54.70, 7.410, 2.71, .69);
    public static SectionProfile IPN140 { get; } = FromCatalogue("IPN 140", 14.3, 18.2, 573.0, 35.20, 81.90, 10.70, 4.32, 1.54);
    public static SectionProfile IPN160 { get; } = FromCatalogue("IPN 160", 17.9, 22.8, 935.0, 54.70, 117.0, 14.80, 6.57, 3.14);

    public static IReadOnlyList<SectionProfile> All { get; } = Array.AsReadOnly(new[] { IPN120, IPN140, IPN160 });
}
