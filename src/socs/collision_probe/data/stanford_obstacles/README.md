# Stanford mesh obstacles

Both meshes come from the Stanford University Computer Graphics Laboratory. The Stanford 3D Scanning Repository permits research use and free redistribution with attribution. See the [source and usage terms](https://graphics.stanford.edu/data/3Dscanrep/).

| Local asset | Upstream reconstruction | Triangles |
| --- | --- | ---: |
| [Stanford Bunny](stanford_bunny.stl) | `bunny/reconstruction/bun_zipper.ply` in the [official Bunny archive](https://graphics.stanford.edu/pub/3Dscanrep/bunny.tar.gz) | 69,451 |
| [Stanford Dragon](stanford_dragon_res3.stl) | `dragon_recon/dragon_vrip_res3.ply` in the [official Dragon archive](https://graphics.stanford.edu/pub/3Dscanrep/dragon/dragon_recon.tar.gz) | 47,794 |

The binary STL conversion preserves the original vertex coordinates and triangle order. For a Z-up scene, rotate the mesh from its source Y-up orientation and set its scale and placement to fit the fixture. These scans have openings and suit surface-intersection experiments.

```python
from socs.collision_probe.benchmark_mesh import mesh_item, stl_triangles

obstacle = mesh_item("stanford_bunny", None, stl_triangles(path_to_stl))
obstacle["transform"] = {
    "origin": (0.5, 0.0, 0.0),
    "basis": ((1, 0, 0), (0, 0, 1), (0, -1, 0)),
}
scene["obstacles"].append(obstacle)
```
