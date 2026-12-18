extern "C" __global__ void sweep_project(
    const double* rotations, const double* origins, const int* link_frames,
    const double* centers, const double* edges, const double* directions,
    int poses, int frames, int links, int directions_count, double2* projected
) {
    int task = blockIdx.x * blockDim.x + threadIdx.x;
    if (task >= poses * links * directions_count) return;
    int pose_link = task / directions_count;
    int link = pose_link % links;
    int frame = (pose_link / links) * frames + link_frames[link];
    const double* r = rotations + 9 * frame;
    const double* p = origins + 3 * frame;
    const double* d = directions + 3 * (task % directions_count);
    double local_d[3];
    for (int axis = 0; axis < 3; ++axis)
        local_d[axis] = d[0]*r[axis] + d[1]*r[3+axis] + d[2]*r[6+axis];

    double mid = 0, radius = 0;
    for (int axis = 0; axis < 3; ++axis) {
        mid += d[axis]*p[axis] + local_d[axis]*centers[3*link+axis];
        const double* edge = edges + 9*link + 3*axis;
        radius += fabs(local_d[0]*edge[0] + local_d[1]*edge[1] + local_d[2]*edge[2]);
    }
    projected[task] = make_double2(mid-radius, mid+radius);
}

extern "C" __global__ void sweep_segments(
    const double2* projected, const double* angles, const double* radii,
    const int* starts, const int* ancestors, int segments, int links, int joints,
    int directions_count, double2* bounds
) {
    int task = blockIdx.x * blockDim.x + threadIdx.x;
    if (task >= segments * links) return;
    int segment = task / links, link = task % links;
    double travel = 0;
    for (int i = starts[link]; i < starts[link+1]; ++i) {
        int joint = ancestors[i];
        travel += fabs(angles[(segment+1)*joints+joint] - angles[segment*joints+joint]);
    }
    double radius = radii[link];
    double padding = travel == 0 ? 0 : (radius * travel) * (travel * 0.125);
    // Keep a scale-dependent margin for FK and projections in float64.
    padding += 1.e-10 * (1 + radius);
    const double infinity = __longlong_as_double(0x7ff0000000000000LL);
    for (int axis = 0; axis < directions_count; ++axis) {
        int index = task * directions_count + axis;
        double2 a = projected[index], b = projected[index + links*directions_count];
        bounds[index] = make_double2(nextafter(fmin(a.x,b.x)-padding, -infinity),
                                     nextafter(fmax(a.y,b.y)+padding, infinity));
    }
}
