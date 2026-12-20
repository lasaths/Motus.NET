# Optional IPN section profiles

`IpnSections` adds IPN 120, IPN 140 and IPN 160 tapered-flange I sections without changing `EuropeanSections.All` or any example. To use one in the experimental elastic frame model:

```csharp
var section = IpnSections.IPN120.WithMaterial(ElasticMaterial.StructuralSteel);
```

Source: [ArcelorMittal Sections and Merchant Bars sales programme V2026-1, IPN tables, pp. 100–101](https://sections.arcelormittal.com/repository2/Sections/Sections_MB_ArcelorMittal_FR_EN_DE_V2026-1.pdf#page=101), checked 20 December 2026. Area is from the dimensions table; mass, principal-axis inertias, elastic moduli, torsion and warping are from the section-properties table in the same edition. The published elastic moduli are used directly instead of calculating them from separately rounded inertias.

Area in cm² converts by 10⁻⁴, inertias and torsion in cm⁴ by 10⁻⁸, and elastic moduli in cm³ by 10⁻⁶. The warping column is in **thousands of cm⁶**, so it converts by 10⁻⁹. For example, the IPN 120 entry of 0.69 represents 690 cm⁶, or 6.90 × 10⁻¹⁰ m⁶.

The frame uses density × area for self-weight, not the table's rounded mass per metre. It uses the tabulated torsional constant for Saint-Venant torsion; warping is metadata and does not add a solver degree of freedom. This catalogue does not provide steel grades, section resistance, detailed solids or fabrication tolerances.
