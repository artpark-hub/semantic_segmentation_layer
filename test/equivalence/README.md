# Tile-map equivalence test

Drives the same synthetic 75 s drive (a 12 m camera sector, 4 Hz masks, 5 Hz
costmap updates, 30 s decay, a bend) through:

- **old**: upstream cf85d3e's tile map, purging and drawing every tile each update;
- **new**: this branch's tile map (batched purge, changed-tile list) with the
  layer's changed-only drawing (rolling: changed tiles in the window plus the
  strips the window moved into; static: changed tiles).

and fails if, after any update the new code draws, a cell of a tile still in
the map differs. The new code skips 30% of updates at random (at most 3 in a
row), as the layer does when a mask is being written. Cells whose tile has
expired keep whatever was last drawn into them (the layer never clears them),
so they depend on update timing; they are counted and printed, not failed. It
also prints the time per mask and per update for each.

```bash
cd test/equivalence
git show cf85d3e:include/semantic_segmentation_layer/segmentation_buffer.hpp > /tmp/old.hpp
python3 extract.py /tmp/old.hpp oldv old_tm.hpp
python3 extract.py ../../include/semantic_segmentation_layer/segmentation_buffer.hpp newv new_tm.hpp
g++ -O2 -std=c++17 -o equiv equiv.cpp && ./equiv rolling && ./equiv static
```

`draw` in `equiv.cpp` mirrors `SemanticSegmentationLayer::updateBounds`; keep
them in step. `hashbench.cpp` compares the old and new `TileIndex` hash alone.
