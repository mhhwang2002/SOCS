"""Collision queries for articulated robots and their environment."""

__all__ = ["WarpCollisionProbe", "create_collision_probe"]


def __getattr__(name):
    if name == "WarpCollisionProbe":
        try:
            from .warp_probe import WarpCollisionProbe
        except ImportError as error:
            raise ImportError("WarpCollisionProbe requires the SOCS 'collision-cuda' extra.") from error
        return WarpCollisionProbe
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


def create_collision_probe(scene, *, device="cuda:0", kinematics=None, fk_block_dim=256,
                           collision_block_dim=256):
    """Create a Warp CUDA collision probe."""
    return __getattr__("WarpCollisionProbe")(
        scene, device=device, kinematics=kinematics, fk_block_dim=fk_block_dim,
        collision_block_dim=collision_block_dim,
    )
