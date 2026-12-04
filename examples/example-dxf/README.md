# example-dxf

![preview](img/preview.png)

VectorDoc artboard of a mounting-plate fixture (`data/demo.dxf`): pan/zoom, Direct Select points/handles, Join + Promote for exploded LINE drawings, Export DXF.

## Build-n-Run

```bash
cmake -S . -B build
cmake --build build --target example-dxf
./build/bin/example-dxf
```

Loads the **Vector** workspace so the Document artboard owns the center. Drop a `.dxf` onto the window to open it as the document (or **File > Open...** / **Import DXF...**). Join + promote runs on import by default. **A** Direct Select shows anchors; **V** Object Select. Sidebar **Join + Promote** reloads the document's `sourcePath`, stitches LINE chains, and recovers faceted circles/arcs in one pass. **File > Export DXF...** writes the artboard paths.

Coverage: [DXF coverage](../../docs/dxf-coverage.md).
