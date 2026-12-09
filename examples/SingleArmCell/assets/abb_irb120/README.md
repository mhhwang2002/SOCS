The IRB 120 link meshes and joint transforms come from the [ROS-Industrial
abb_irb120_support package](https://github.com/ros-industrial/abb/tree/noetic-devel/abb_irb120_support),
licensed Apache-2.0. The original visual STLs are Mark Culleton, Kevin Kelly, and
ROS-Industrial contributors' package assets. The preview geometry was modified
by clustering vertices on an 8 mm grid and discarding degenerate or duplicate
triangles. The JSON stores the clustered vertices in units of 1/125 metre and
the joint origins in metres.

`visual/` contains the seven unmodified binary STLs from the same package at
commit `45f4769d826cf3ac62a65495f2db67b78b0c81df`, under the accompanying
Apache-2.0 license. The door welding viewer uses these meshes in metres for
display. Its collision calculations use `geometry.json`.

`inertial.json` records the moving links' masses, centers of mass and inertia
tensors from the same package's `irb120_3_58_macro.xacro`. Units are kg, m and
kg·m², with inertial axes aligned with the link frame in the source.
