"""Collision queries for articulated robots and their environment."""

BVH_BOUNDS = ("aabb", "obb", "sphere", "26-dop")

__all__ = ["BVH_BOUNDS", "CudaCollisionProbe", "ArticulatedBVHCollisionProbe", "create_collision_probe"]


def __getattr__(name):
    if name == "ArticulatedBVHCollisionProbe":
        from .articulated_bvh_probe import ArticulatedBVHCollisionProbe
        return ArticulatedBVHCollisionProbe
    if name == "CudaCollisionProbe":
        try:
            from .cuda_probe import CudaCollisionProbe
        except ImportError as error:
            raise ImportError("CudaCollisionProbe requires the SOCS 'collision-cuda' extra.") from error
        return CudaCollisionProbe
    if name == "WarpCollisionProbe":
        try:
            from .warp_probe import WarpCollisionProbe
        except ImportError as error:
            raise ImportError("The Warp reference requires the SOCS 'warp-reference' extra.") from error
        return WarpCollisionProbe
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


def create_collision_probe(scene, *, device="cuda:0", kinematics=None, fk_block_dim=256,
                           collision_block_dim=256, bvh_bounds="aabb"):
    """Create a SOCS CUDA collision probe with selectable mesh BVH bounds."""
    return __getattr__("CudaCollisionProbe")(
        scene, device=device, kinematics=kinematics, fk_block_dim=fk_block_dim,
        collision_block_dim=collision_block_dim, bvh_bounds=bvh_bounds,
    )
