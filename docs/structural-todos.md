# Structural TODOs and agent handoff

Updated 21 December 2026 for the `2.7.0` integration branch. Covers the merged S11 steel catalogue (`#104`, `#108`, `#109`), the structural stack `#96`–`#120` (temporary support optimisation, staged prop-release history, global equilibrium, and opt-in public API), `#102` (S20.1 steel transfer reference), and the S25 temporary-support viewer overlay. The [roadmap](structural-development-roadmap.md) tracks wider acceptance and integration.

## Completed — minimise temporary bracing (`#120`)

Preserved the 15 kg assumed all-up robot mass, separate cane payload, uniform mass distribution, 0.005 m translation limit, shipped nominal motion, default unbraced behaviour, and opt-in structural analysis.

- [x] Reproduced the reference runs in a fresh evidence directory: unbraced peak `34.581449 mm` (`MD@k85`), three-joint braced (`M+T1+T2` at 1 MN/m bilateral, parked `:free` tips unrestrained) peak `3.176844 mm` (`T2D@k137`), final self-weight `0.001379 mm` rising to `0.001466 mm` after simultaneous final release.
- [x] Enumerated all 8 subsets of the 3 permanent non-anchor joints (43,767 samples, 0 unresolved): only `M+T1+T2` passes the 5 mm displacement limit; all smaller subsets fail even up to 10 GN/m (best two-joint subset `T1+T2` reaches `8.47 mm`).
- [x] Swept common brace stiffness for `M+T1+T2`: passing threshold lies between `20,247` and `20,258 N/m`, with non-monotone behaviour bottoming out at `3.03 mm` around `100 kN/m` before rising to `3.21 mm` at `10 GN/m`.
- [x] Recorded signed X/Y/Z reactions and coincident resultants (N) per active prop per sample with global force and moment balance about `(0,0,0)` verified to machine precision (max residuals `2.1e-11 N` and `8.0e-12 N·m`). Evaluated compression-only supports separately: vertical-only shores without lateral restraint fail at `33.44 mm`, while compression-only vertical props with bilateral lateral guides pass at `4.04 mm` (with lift-off on `M` and `T2`).
- [x] Tested earlier one-at-a-time release at placement boundaries while preserving `StagedFrame` installation and release history through stage rebuilds: releasing prop `M` immediately after placement `MD` passes with zero reactivation or mechanisms and improves peak displacement from `3.18 mm` to `2.67 mm`; every other earlier single-prop release fails.
- [x] Added regression assertions, deterministic rerun checks, opt-in public API (`TemporarySpring`, `TemporarySupportOptimiser`, signed reactions, and staged release), and SI exports. Separate engineering-limit flag: member `AT1` reaches `50.027 MPa` during `T1T2` (`0.027 MPa` above the default `50 MPa` `MaxStressPa` limit) even with all three joints braced.
- [ ] Before physical recommendations, check brace geometry and collision clearance, attachment and foundation capacity, measured joint properties and slip, nonlinear corotational braced response, post-liftoff engineering limits, and between-sample motion.

## Reproduction on the integrated branch

From the repository root after restore, use a fresh evidence directory.

```bash
export MOTUS_EVIDENCE_DIRECTORY="$(mktemp -d)"
dotnet test tests/Motus.Core.Tests/Motus.Core.Tests.csproj -c Release --filter "FullyQualifiedName~BuildSearch_WithStabilityCheck_Assumed15KgExceedsShippedMotionLimit|FullyQualifiedName~LinearFrameReferenceTestsPropRelease|FullyQualifiedName~LinearFrameReferenceTestsTemporarySupports|FullyQualifiedName~TemporarySupportOptimisationReferenceTests" --logger "console;verbosity=detailed"
```

Read the **Braced** lines in the test log. The 15 kg test deliberately relaxes search limits to collect demand. Its success alone does not enforce the 5 mm criterion. The retained replay used for the nonlinear comparison is unbraced.

| Placement | Unbraced peak (mm) | Braced peak (mm) |
| --- | ---: | ---: |
| AT1 | 0.00599 | 0.000347 |
| T1M | 0.06076 | 0.000535 |
| AM | 0.06495 | 0.000925 |
| T1T2 | 21.23721 | 1.710699 |
| MT2 | 26.91442 | 2.528482 |
| MD | 34.58145 | 2.553793 |
| T2D | 34.10233 | 3.176844 |

## Code entry points

- `src/Motus.Construction/Bamboo/TemporarySupportOptimiser.cs` and `tests/Motus.Core.Tests/TemporarySupportOptimisationReferenceTests.cs` implement and verify the 8-subset screen, stiffness sweep, reaction audit, unilateral evaluation, and staged release checks.
- `src/Motus.Construction/Bamboo/BambooBuildSearch.Structures.cs`, `src/Motus.Construction/Structures/StagedFrame.cs`, and `src/Motus.Construction/Structures/PropRelease.cs` preserve prop installation and release history across stage rebuilds with explicit common-origin equilibrium verification.
- `src/Motus.Construction/Bamboo/BambooPeakReplay.cs`, `src/Motus.Viewer/Pages/BambooTrussViewer.razor`, and `src/Motus.Viewer/wwwroot/js/viewer.js` render the S25 temporary-support overlay, release timeline markers, and braced/released comparison in `Motus.Viewer`.
- `tools/SteelTransfer/` and `tests/Motus.Core.Tests/SteelTransferStructuralReferenceTests.cs` verify the S20.1 UR10e steel transfer pedestal and station gravity separation (`#102`).

## Integration status

- [x] Integrated S11 (`#104`, `#108`, `#109`), `#96`–`#120`, `#102`, and the S25 viewer overlay onto the `2.7.0` integration branch with unified `.github/workflows/structural-evidence.yml` coverage.
- [ ] Run full platform CI on the release PR and record final reviewer sign-off before tagging.
