# Structural TODOs and agent handoff

Updated 21 December 2026. Start from [PR #119](https://github.com/lasaths/Motus.NET/pull/119), branch `structures/staged-brace-release`, reviewed here at [30e09f6](https://github.com/lasaths/Motus.NET/commit/30e09f618eef3c72a7030e8b913aeb468a9f57ea). Check the current head and open PRs first. This checklist lives on [#95](https://github.com/lasaths/Motus.NET/pull/95), a separate documentation branch. The [roadmap](structural-development-roadmap.md) tracks wider acceptance and integration.

## Next task — minimise temporary bracing

Keep the 15 kg assumed all-up robot mass, separate cane payload, existing uniform mass distribution and 0.005 m translation limit. The robot mass and brace stiffness have no measurement backing. Preserve the shipped nominal motion, default unbraced behaviour and opt-in structural analysis.

- [ ] Reproduce the two reference runs below before changing the search. Record every placement, key, segment fraction, load state, clamp and governing displacement. Compare motion and sample identities as well as placement order.
- [ ] Enumerate all eight subsets of the three permanent non-anchor joints, including none and all. Use the same candidate motion and 1 MN/m per active translation first. Leave parked free tips unrestrained. Rank feasible sets by count, then worst displacement and a deterministic joint-ID tie break. Report unresolved cases separately. A minimum applies only to the tested candidates.
- [ ] Sweep common brace stiffness in N/m for each promising subset. Report the lowest tested passing value and adjacent failures with the search range and tolerance. Check for changes in the governing sample and non-monotone behaviour before using bisection. Revisit smaller subsets at higher stiffness before concluding they cannot work.
- [ ] Record signed X/Y/Z reactions and coincident resultants in N for every active prop at every sample, including tensions and load reversals. Verify force and moment balance about a common origin. A bilateral brace can pull. Evaluate compression-only supports separately.
- [ ] Try earlier release at placement boundaries, one prop at a time. Retain installed strains and removed reaction increments through subsequent member additions. Re-evaluate the remaining path under robot and payload loads. Check for mechanisms, unintended reactivation and equilibrium errors. Compare against simultaneous final release.
- [ ] Add regression assertions for the baseline values, selected locations, release sequence, rejection of an insufficient scheme and deterministic reruns. Export the candidate table and governing samples in SI. Run with the original engineering limits and report other failures separately from the displacement screen.
- [ ] Before physical recommendations, check brace geometry and collision clearance, attachment and foundation capacity, measured joint properties, nonlinear response and between-sample behaviour. Record any unknowns.

## Reproduction on the implementation branch

From the repository root after restore, use a fresh evidence directory.

```bash
export MOTUS_EVIDENCE_DIRECTORY="$(mktemp -d)"
dotnet test tests/Motus.Core.Tests/Motus.Core.Tests.csproj -c Release --filter "FullyQualifiedName~BuildSearch_WithStabilityCheck_Assumed15KgExceedsShippedMotionLimit|FullyQualifiedName~LinearFrameReferenceTestsPropRelease|FullyQualifiedName~LinearFrameReferenceTestsTemporarySupports" --logger "console;verbosity=detailed"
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

[Run 50776240457](https://github.com/lasaths/Motus.NET/actions/runs/50776240457) passed 106 focused tests, viewer build and browser check. The sampled linear peak shifts from MD key 85 to T2D key 137. Three braces from first appearance keep the sampled bounds below 5 mm. Removing all three after the robot leaves changes final self-weight displacement from 0.001379 to 0.001466 mm. Earlier release remains unverified.

## Code entry points at 30e09f6

- [Warren test](https://github.com/lasaths/Motus.NET/blob/30e09f618eef3c72a7030e8b913aeb468a9f57ea/tests/Motus.Core.Tests/BambooTrussTests.Stability.cs) runs the two searches. [Frame settings](https://github.com/lasaths/Motus.NET/blob/30e09f618eef3c72a7030e8b913aeb468a9f57ea/src/Motus.Construction/Bamboo/BambooFrameStability.cs) currently apply one stiffness to all eligible joints.
- [Robot sampling](https://github.com/lasaths/Motus.NET/blob/30e09f618eef3c72a7030e8b913aeb468a9f57ea/src/Motus.Construction/Bamboo/BambooBuildSearch.Structures.cs) rebuilds stages. Carry the release history through those rebuilds.
- [Release calculation](https://github.com/lasaths/Motus.NET/blob/30e09f618eef3c72a7030e8b913aeb468a9f57ea/src/Motus.Construction/Structures/PropRelease.cs) removes spring-only nodes at unchanged topology. [Staging](https://github.com/lasaths/Motus.NET/blob/30e09f618eef3c72a7030e8b913aeb468a9f57ea/src/Motus.Construction/Structures/StagedFrame.cs) accumulates installation history. Rebuilding a bare frame loses that history.
- [Model assumptions](https://github.com/lasaths/Motus.NET/blob/30e09f618eef3c72a7030e8b913aeb468a9f57ea/docs/structures/staged-bracing.md) and [temporary support tests](https://github.com/lasaths/Motus.NET/blob/30e09f618eef3c72a7030e8b913aeb468a9f57ea/tests/Motus.Core.Tests/LinearFrameReferenceTestsTemporarySupports.cs) cover the reference mechanics.

## Integration TODOs

- [ ] Review the stacked PRs in the [roadmap order](structural-development-roadmap.md#review-order). Keep #102's steel work separate. Check for overlapping workflow filters and the merged S11 catalogue work on master.
- [ ] Re-run focused evidence and full platform CI on the integrated revision. Record the reviewer, SHA, skipped checks and deviations before marking roadmap acceptance complete. No merge is implied by these results.
