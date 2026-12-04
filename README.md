# rigDxf

![preview](examples/example-dxf/img/preview.png)

ASCII DXF read/write as **typed 2D POD entities** (paths, arcs, ellipses, splines, text, images, construction lines), with a `ParsedPathDoc` / `CPaths` flatten lane for the plot pipeline. `save` writes the same kinds `loadFile` keeps.

Vendors [dxflib](third_party/dxflib/) 3.26 (**GPL-2.0-or-later**). This pack is a GPL leaf.

Depends on **rigPlotComponent** (+ **rigComponent** for `CArc` / `CEllipse` / `CSpline`). Headless gate: `tools/dxf_smoke.cpp`.

**This is not the Autodesk DXF spec.** The parse ceiling is dxflib's entity list. Anything dxflib does not emit is dropped with no count. Types we hear but do not keep are counted in `Document::errors` (and logged by DXF import through `VectorDoc::importFile`).

`setup()` registers `.dxf` on `plot::PlotFormatRegistry` (`dxf::registerPlotFormats`). Standalone `loadFile` / `save` need no **rigPlotter**.

When **rigImGui** `Mui` is attached (soft link at configure time), the pack registers a `.dxf` file-browser Icons decoder on `Mui::registerFileThumbnailDecoder`. CPU RGBA of flattened path contours (stroke-first; filled entities get coverage fill). Text and images are skipped. Import/export still works without a UI pack.

Coverage detail: [docs/dxf-coverage.md](docs/dxf-coverage.md).

## Curve promotion

**Load is non-destructive** - no heuristic fitting runs automatically.

| Path | When | Default |
|------|------|---------|
| **Bulge to Arc** | During load | Always - LWPOLYLINE/POLYLINE bulge segments become typed `Arc` entities (straight runs stay `Path`) |
| **Faceted circle / arc** | `promoteCurves(doc, settings)` only | **Off** (`promoteFacetedCircles` / `promoteFacetedArcs` = false). Whole-path circles/arcs become typed entities; filleted corners inside a polyline become `ArcTo` spans. |

`promoteBulgeArcCircles` / `promoteBulgeArcs` stay on the settings struct; after load they have nothing left to do because bulges are already arcs.

```cpp
rigkit::dxf::CurvePromotionSettings settings;
settings.promoteFacetedCircles = true; // opt in - hexagons stay polylines unless you ask
settings.promoteFacetedArcs = true;
auto result = rigkit::dxf::joinAndPromoteCurves(doc, settings); // join LINE chains, then promote
// result.circlesPromoted, result.arcsPromoted, result.entitiesExamined
```

The example is a **VectorDoc** artboard (`rigVectorUi`): Direct Select shows path anchors / ArcTo endpoints, **Join + Promote** runs join then faceted recovery in one pass, Export DXF writes the edited paths. Typed arcs flatten to `CPath::ArcTo` so curves stay editable.

## API sketch

```cpp
rigkit::dxf::Document doc;
rigkit::dxf::loadFile("drawing.dxf", doc);
rigkit::dxf::flipY(doc);
rigkit::dxf::complementArcs(doc);
// optional: promoteCurves(doc, settings) - faceted recovery only; never implied by load

rigkit::plot::ParsedPathDoc parsed;
rigkit::dxf::flattenToParsed(doc, parsed); // plot lane

rigkit::dxf::save(doc, "out.dxf"); // same kinds loadFile produced
```

`loadFile(path, ParsedPathDoc&)` still works - load + flatten in one call.

## Style

Format first-party `src/` and `examples/` with clang-format before commit (never `third_party/`).

```bash
./tools/format.sh
./tools/install-hooks.sh    # once per clone - pre-commit formats staged C/C++
```

Hooks only look for `clang-format` on PATH and warn, without formatting, when it is missing. Put it on PATH:

- **Windows:** install [LLVM](https://github.com/llvm/llvm-project/releases) (enable "Add LLVM to the system PATH"), or `winget install LLVM.LLVM`, then open a new shell. Confirm: `clang-format --version`.
- **macOS:** `brew install clang-format`
- **Linux:** `sudo apt install clang-format`

From a RigKit host checkout, `./tools/install-hooks.sh` wires every pack repo. Full policy: [RigKit packs Style](https://github.com/rigkid/RigKit/blob/main/packs/README.md#style).

[API/docs](https://rigkid.github.io/rigDxf/)
