# example-dxf

![preview](img/preview.png)

VectorDoc artboard of a mounting-plate fixture (`data/demo.dxf`): pan/zoom, Direct Select points/handles, Join + Promote for exploded LINE drawings, Export DXF.

## Build-n-Run

```bash
cmake -S . -B build
cmake --build build --target example-dxf
./build/bin/example-dxf
```

Loads the **Vector** workspace so the document tab owns the center. Drop a `.dxf` onto the window or use **File > Open...** / **Import DXF...** to adjust DXF import options before loading. **Pathfinder > Join + Promote** stitches connected open paths and promotes faceted circles/arcs on the artboard (undoable). **A** Direct Select shows anchors; **V** Object Select; **View > Fit View** (`Ctrl+0`) refits the page. **File > Export DXF...** writes the artboard paths.

Coverage: [DXF coverage](../../docs/dxf-coverage.md).
