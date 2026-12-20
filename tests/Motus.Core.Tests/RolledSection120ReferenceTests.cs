using Motus.Construction.Structures;

namespace Motus.Core.Tests;

public class RolledSection120ReferenceTests
{
    // ArcelorMittal Orange Book section properties, transcribed in SI:
    // IPE: https://orangebook.arcelormittal.com/node/6
    // HE:  https://orangebook.arcelormittal.com/node/234
    [Theory]
    [InlineData("IPE 120", 6, .120, .064, 10.4, .00132, 3.18e-6, 2.77e-7, 1.69e-8, 8.90e-10)]
    [InlineData("HE 120 A", 234, .114, .120, 19.9, .00253, 6.06e-6, 2.31e-6, 6.04e-8, 6.47e-9)]
    [InlineData("HE 120 B", 234, .120, .120, 26.7, .00340, 8.64e-6, 3.18e-6, 1.39e-7, 9.41e-9)]
    public void ManufacturerDimensionsAndPropertiesMapToSiAndPrincipalAxes(
        string id, int sourceTable, double depthM, double widthM, double publishedKgM,
        double areaM2, double majorM4, double minorM4, double torsionM4, double warpingM6)
    {
        var section = Assert.Single(EuropeanSections.All, s => s.Id == id);
        Assert.Equal(Evidence.Manufacturer, section.Source.Evidence);
        Assert.Equal($"https://orangebook.arcelormittal.com/node/{sourceTable}", section.Source.Url);
        EqualWithinRoundoff(areaM2, section.AreaM2);
        // Table y-y is major; table z-z is minor. HE 120 A's depth is 114 mm, not its nominal 120.
        EqualWithinRoundoff(majorM4, section.IyM4);
        EqualWithinRoundoff(minorM4, section.IzM4);
        EqualWithinRoundoff(torsionM4, section.JM4);
        EqualWithinRoundoff(warpingM6, section.WarpingM6 ?? double.NaN);
        EqualWithinRoundoff(publishedKgM, section.CatalogueSteelKgM ?? double.NaN);
        EqualWithinRoundoff(majorM4 / (depthM / 2), section.WyM3);
        EqualWithinRoundoff(minorM4 / (widthM / 2), section.WzM3);

        var material = ElasticMaterial.StructuralSteel;
        var frame = section.WithMaterial(material);
        EqualWithinRoundoff(material.YoungPa * areaM2, frame.EA);
        EqualWithinRoundoff(material.YoungPa * majorM4, frame.EIy);
        EqualWithinRoundoff(material.YoungPa * minorM4, frame.EIz);
        EqualWithinRoundoff(material.ShearPa * torsionM4, frame.GJ);
        EqualWithinRoundoff(material.DensityKgM3 * areaM2, frame.MassPerMetre);
    }

    private static void EqualWithinRoundoff(double expected, double actual)
    {
        // This verifies the table's published precision, not the physical accuracy of the rolling process.
        Assert.InRange(actual, expected * (1 - 1e-12), expected * (1 + 1e-12));
    }
}
