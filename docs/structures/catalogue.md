# Material and section provenance

The [initial catalogue](../../src/Motus.Construction/Structures/Catalogues/Sections.cs) uses official public documents and manufacturer tables checked on 18 December 2026.
The IPE 120 and HE 120 A/B rows were checked on 20 December 2026.
These dates identify source snapshots, not editions of a design standard.

## Elastic material

[Spain's CTE DB-SE-A, section 4](https://www.codigotecnico.org/pdf/Documentos/SE/DBSE-A.pdf) gives the structural steel elastic modulus of 210 GPa, shear modulus of 81 GPa and mass density of 7,850 kg/m³.
The material describes elastic response only.
Yield strength, thickness dependence, toughness and grade-specific resistance require separate data.

The bamboo adapter retains the experimental isotropic relation G = E / 2.6.
The user supplies the modulus and density, with the original planner example as the default.
Neither a certified bamboo grade nor a design strength is inferred.
The circular tube factory computes annular properties from the outer radius and wall thickness.
The bamboo adapter preserves the legacy solid-rod interpretation for wall thickness at least equal to the radius.

## Manufacturer data

The following values retain the original table units and rounding.
Use the manufacturer's [IPE table](https://orangebook.arcelormittal.com/node/6) and [HE table](https://orangebook.arcelormittal.com/node/234) to check the source rows.

| Row | h × b (mm) | kg/m | A (cm²) | Iy (cm⁴) | Iz (cm⁴) | J (cm⁴) | Iw (dm⁶) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| IPE 100 | 100 × 55 | 8.1 | 10.3 | 171 | 15.9 | 1.16 | 0.000350 |
| HE 100 A | 96 × 100 | 16.7 | 21.2 | 349 | 134 | 5.28 | 0.00258 |
| HE 100 B | 100 × 100 | 20.4 | 26.0 | 450 | 167 | 9.33 | 0.00338 |
| IPE 120 | 120 × 64 | 10.4 | 13.2 | 318 | 27.7 | 1.69 | 0.000890 |
| HE 120 A | 114 × 120 | 19.9 | 25.3 | 606 | 231 | 6.04 | 0.00647 |
| HE 120 B | 120 × 120 | 26.7 | 34.0 | 864 | 318 | 13.9 | 0.00941 |

Area converts by 10⁻⁴, fourth moments by 10⁻⁸ and the warping constant by 10⁻⁶.
The elastic section moduli use twice the corresponding second moment divided by the full depth or width.
Rounded inertias can yield slightly different values from independently rounded catalogue moduli.
The solver computes mass per metre from density times area.
For IPE 100 this gives 8.0855 kg/m compared with the catalogue's rounded 8.1 kg/m.
The solver uses J for Saint-Venant torsion and retains Iw as metadata only.
The added rows are optional section properties, not replacements for any example section.
The grade selectors in the source tables are not imported as a material grade or design resistance.

Future imported values require an official document or manufacturer table.
Otherwise verify each numerical field against at least three independent sources and record any rounding difference.
Exclude unresolved conflicts.
User-defined records remain caller-supplied data and carry no automatic source certification.
