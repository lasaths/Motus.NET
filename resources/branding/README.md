# Motus.Core branding

- [`motus-mark.svg`](motus-mark.svg) is the flat 05B Taut geometric master: three equal modules, parallel 35° diagonals, and tangent circular fillets.
- [`motus-readme-badge.svg`](motus-readme-badge.svg) presents the same outline on an ultramarine tile in the READMEs.
- [`motus-package-icon.png`](motus-package-icon.png) is the 128 × 128 NuGet icon. Its cobalt tile and transparent outer margin keep the white mark legible on both light and dark backgrounds.

If the master changes, regenerate the PNG from the repository root with Python 3 and Inkscape:

```sh
python3 resources/branding/render-package-icon.py
```
