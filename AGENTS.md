# SOCS repository instructions

## Collision checking in experiments

Use `socs.collision_probe.CudaCollisionProbe` for collision checking in SOCS experiments and benchmarks by default. Use it with AABB bounds as the baseline for collision-checker performance comparisons. Use a different collision checker or baseline only when the experiment request or specification explicitly calls for one.

## RRT benchmark baseline

Use `socs.planning.BatchedRRTConnect` as the baseline for SOCS RRT performance comparisons unless the experiment request or specification explicitly calls for a different baseline.

## Collision hierarchies

- For swept-volume intersection, use a **Swept Volume Hierarchy (SVH)** with AABB internal nodes and 26-DOP leaves. Each leaf encloses one link over one motion segment.
- For pose-wise triangle intersection, use a **mesh Bounding Volume Hierarchy (mesh BVH)** with AABB internal bounds and individual mesh triangles at the leaves. This is the hierarchy used by the baseline `CudaCollisionProbe` for the sampled poses of RRT-Connect in static scenes.
