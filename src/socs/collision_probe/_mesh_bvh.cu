// One thread per pose, mesh pair, and source triangle.
struct Vec {
    float x, y, z;
    __device__ float at(int i) const { return i == 0 ? x : i == 1 ? y : z; }
};

__device__ Vec operator+(Vec a, Vec b) { return {a.x+b.x, a.y+b.y, a.z+b.z}; }
__device__ Vec operator-(Vec a, Vec b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
__device__ Vec operator*(Vec a, float s) { return {a.x*s, a.y*s, a.z*s}; }
__device__ float dot(Vec a, Vec b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
__device__ Vec cross(Vec a, Vec b) {
    return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}
__device__ Vec abs_vec(Vec a) { return {fabsf(a.x), fabsf(a.y), fabsf(a.z)}; }
__device__ Vec max_vec(Vec a, Vec b) { return {fmaxf(a.x,b.x), fmaxf(a.y,b.y), fmaxf(a.z,b.z)}; }
__device__ Vec min_vec(Vec a, Vec b) { return {fminf(a.x,b.x), fminf(a.y,b.y), fminf(a.z,b.z)}; }
__device__ Vec coordinate_axis(int i) { return {float(i == 0), float(i == 1), float(i == 2)}; }
__device__ Vec transform(const Vec* r, Vec d, Vec v) {
    return Vec{dot(r[0],v), dot(r[1],v), dot(r[2],v)} + d;
}

__device__ bool triangle_separated(Vec axis, const Vec* a, const Vec* b) {
    float a0 = dot(axis,a[0]), a1 = dot(axis,a[1]), a2 = dot(axis,a[2]);
    float b0 = dot(axis,b[0]), b1 = dot(axis,b[1]), b2 = dot(axis,b[2]);
    return fmaxf(a0,fmaxf(a1,a2)) < fminf(b0,fminf(b1,b2)) - 1.e-12f ||
           fmaxf(b0,fmaxf(b1,b2)) < fminf(a0,fminf(a1,a2)) - 1.e-12f;
}

__device__ bool triangles_intersect(const Vec* a, const Vec* b) {
    Vec ae[3] = {a[1]-a[0], a[2]-a[1], a[0]-a[2]};
    Vec be[3] = {b[1]-b[0], b[2]-b[1], b[0]-b[2]};
    Vec an = cross(ae[0],ae[1]), bn = cross(be[0],be[1]);
    if (triangle_separated(an,a,b) || triangle_separated(bn,a,b))
        return false;
    for (int i=0;i<3;++i) {
        // In-plane axes cover coplanar triangles as well.
        if (triangle_separated(cross(an,ae[i]),a,b) ||
            triangle_separated(cross(bn,be[i]),a,b))
            return false;
        for (int j=0;j<3;++j)
            if (triangle_separated(cross(ae[i],be[j]),a,b))
                return false;
    }
    return true;
}

__device__ bool box_separated(Vec axis, Vec delta, Vec half, Vec size, const Vec* axes) {
    Vec local{dot(axes[0],axis), dot(axes[1],axis), dot(axes[2],axis)};
    return fabsf(dot(axis,delta)) > dot(abs_vec(axis),half) + dot(abs_vec(local),size) + 1.e-7f;
}

__device__ bool overlaps_obb(Vec delta, Vec half, Vec size, const Vec* axes) {
    for (int i=0;i<3;++i) {
        if (box_separated(coordinate_axis(i),delta,half,size,axes) ||
            box_separated(axes[i],delta,half,size,axes))
            return false;
        for (int j=0;j<3;++j)
            if (box_separated(cross(axes[i],coordinate_axis(j)),delta,half,size,axes))
                return false;
    }
    return true;
}

__device__ __forceinline__ void collide_triangle(
    const Vec* vertices, int2 task, int pair, const int* roots, const int2* nodes,
    const Vec* centers, const Vec* sizes, const Vec* axes, const float* radii,
    const Vec* directions, const float2* slabs, const Vec* rotation, Vec translation,
    int* hits, int2* stat
) {
    constexpr int kind = SOCS_BOUND_KIND;
    Vec a[3];
    for (int i=0;i<3;++i)
        a[i] = transform(rotation, translation, vertices[task.y+i]);
    Vec pad{1.e-7f,1.e-7f,1.e-7f};
    Vec lo = min_vec(a[0],min_vec(a[1],a[2])) - pad;
    Vec hi = max_vec(a[0],max_vec(a[1],a[2])) + pad;
    Vec center = (lo + hi)*0.5f, half = (hi - lo)*0.5f;
    float query_min[13], query_max[13];
    if (kind == 3) {
        for (int i=0;i<13;++i) {
            float mid = dot(center,directions[i]), width = dot(half,abs_vec(directions[i]));
            query_min[i] = mid-width;
            query_max[i] = mid+width;
        }
    }
    int node = roots[task.x], end = nodes[node].x;
    int visits = 0, tests = 0;
    while (node < end) {
        ++visits;
        bool overlap = true;
        if (kind == 0) {
            Vec delta = abs_vec(center-centers[node]), limit = half+sizes[node];
            overlap = delta.x<=limit.x && delta.y<=limit.y && delta.z<=limit.z;
        } else if (kind == 1) {
            overlap = overlaps_obb(centers[node]-center,half,sizes[node],axes+3*node);
        } else if (kind == 2) {
            Vec delta = max_vec(abs_vec(center-centers[node])-half,Vec{0,0,0});
            overlap = dot(delta,delta) <= radii[node]*radii[node];
        } else {
            for (int i=0;i<13;++i) {
                float2 slab = slabs[13*node+i];
                if (query_max[i] < slab.x || slab.y < query_min[i]) {
                    overlap = false;
                    break;
                }
            }
        }
        int2 entry = nodes[node];
        if (!overlap) { node = entry.x; continue; }
        if (entry.y >= 0) {
            ++tests;
            if (triangles_intersect(a,vertices+entry.y)) {
                atomicExch(hits+pair,1);
                break;
            }
        }
        ++node;
    }
    if (stat) *stat = make_int2(visits,tests);
}

extern "C" __global__ void collide(
    const Vec* vertices, const int2* tasks, const int* roots, const int2* nodes,
    const Vec* centers, const Vec* sizes, const Vec* axes, const float* radii,
    const Vec* directions, const float2* slabs, const Vec* rotations, const Vec* translations,
    int pose_count, int task_count, int pair_count, int* hits, int2* stats
) {
    int job = blockIdx.x * blockDim.x + threadIdx.x;
    if (job >= pose_count * task_count) return;
    int2 task = tasks[job % task_count];
    int pair = job / task_count * pair_count + task.x;
    collide_triangle(vertices,task,pair,roots,nodes,centers,sizes,axes,radii,directions,slabs,
                     rotations+3*pair,translations[pair],hits,stats ? stats+job : nullptr);
}

extern "C" __global__ void collide_active_pairs(
    const Vec* vertices, const int2* tasks, const int* roots, const int2* nodes,
    const Vec* centers, const Vec* sizes, const Vec* axes, const float* radii,
    const Vec* directions, const float2* slabs, const Vec* rotations, const Vec* translations,
    const int* active, const int* active_count, const int* offsets, int pair_count, int* hits
) {
    for (int slot = blockIdx.x; slot < *active_count; slot += gridDim.x) {
        int pose_pair = active[slot], pair = pose_pair % pair_count;
        int begin = offsets[pair] + blockIdx.y * blockDim.x + threadIdx.x;
        for (int index = begin; index < offsets[pair+1]; index += gridDim.y * blockDim.x)
            collide_triangle(vertices,tasks[index],pose_pair,roots,nodes,centers,sizes,axes,radii,
                             directions,slabs,rotations+3*slot,translations[slot],hits,nullptr);
    }
}

extern "C" __global__ void forward_kinematics(
    const double* angles, const int* starts, const int* order,
    const int* parents, const int* coordinates, const double* axes,
    const double* offsets, const double* fixed,
    int poses, int groups, int frames, int joints, double* rotations, double* origins
) {
    int job = blockIdx.x * blockDim.x + threadIdx.x;
    if (job >= poses * groups) return;
    int pose = job / groups, group = job % groups;
    for (int step = starts[group]; step < starts[group+1]; ++step) {
        int i = order[step], coord = coordinates[i], parent = parents[i];
        const double* base = fixed + 9*i;
        double local[9];
        if (coord >= 0) {
            double x = axes[3*i], y = axes[3*i+1], z = axes[3*i+2];
            double angle = angles[pose*joints+coord], s = sin(angle), c = cos(angle), g = 1.0-c;
            double motion[9] = {c+x*x*g, x*y*g-z*s, x*z*g+y*s,
                                y*x*g+z*s, c+y*y*g, y*z*g-x*s,
                                z*x*g-y*s, z*y*g+x*s, c+z*z*g};
            for (int row=0;row<3;++row)
                for (int col=0;col<3;++col)
                    local[3*row+col] = base[3*row]*motion[col] +
                        base[3*row+1]*motion[3+col] + base[3*row+2]*motion[6+col];
        } else {
            for (int j=0;j<9;++j) local[j] = base[j];
        }
        int frame = pose*frames+i;
        double* r = rotations+9*frame;
        double* p = origins+3*frame;
        const double* offset = offsets+3*i;
        if (parent < 0) {
            for (int j=0;j<9;++j) r[j] = local[j];
            for (int j=0;j<3;++j) p[j] = offset[j];
            continue;
        }
        const double* pr = rotations+9*(pose*frames+parent);
        const double* pp = origins+3*(pose*frames+parent);
        for (int row=0;row<3;++row) {
            p[row] = pp[row]+pr[3*row]*offset[0]+pr[3*row+1]*offset[1]+pr[3*row+2]*offset[2];
            for (int col=0;col<3;++col)
                r[3*row+col] = pr[3*row]*local[col]+pr[3*row+1]*local[3+col]+pr[3*row+2]*local[6+col];
        }
    }
}

__device__ __forceinline__ void relative_mesh_transform(
    const int2* items, const int* mapping, const double* rotations, const double* origins,
    const double* fixed_r, const double* fixed_p, int pairs, int frames,
    int job, float* result_r, float* result_p
) {
    int pose = job / pairs;
    int2 pair = items[job % pairs];
    int sf = mapping[pair.x], tf = mapping[pair.y];
    const double* sr = sf < 0 ? fixed_r+9*pair.x : rotations+9*(pose*frames+sf);
    const double* tr = tf < 0 ? fixed_r+9*pair.y : rotations+9*(pose*frames+tf);
    const double* sp = sf < 0 ? fixed_p+3*pair.x : origins+3*(pose*frames+sf);
    const double* tp = tf < 0 ? fixed_p+3*pair.y : origins+3*(pose*frames+tf);
    for (int i=0;i<3;++i) {
        result_p[i] = tr[i]*(sp[0]-tp[0])+tr[3+i]*(sp[1]-tp[1])+tr[6+i]*(sp[2]-tp[2]);
        for (int j=0;j<3;++j)
            result_r[3*i+j] = tr[i]*sr[j]+tr[3+i]*sr[3+j]+tr[6+i]*sr[6+j];
    }
}

extern "C" __global__ void relative_meshes(
    const int2* items, const int* mapping, const double* rotations, const double* origins,
    const double* fixed_r, const double* fixed_p, int poses, int pairs, int frames,
    float* result_r, float* result_p
) {
    int job = blockIdx.x * blockDim.x + threadIdx.x;
    if (job >= poses * pairs) return;
    relative_mesh_transform(items, mapping, rotations, origins, fixed_r, fixed_p, pairs, frames,
                            job, result_r+9*job, result_p+3*job);
}

extern "C" __global__ void relative_active_meshes(
    const int2* items, const int* mapping, const double* rotations, const double* origins,
    const double* fixed_r, const double* fixed_p, const int* active, const int* active_count,
    int pairs, int frames, float* result_r, float* result_p
) {
    for (int slot = blockIdx.x * blockDim.x + threadIdx.x;
         slot < *active_count; slot += gridDim.x * blockDim.x)
        relative_mesh_transform(items, mapping, rotations, origins, fixed_r, fixed_p, pairs, frames,
                                active[slot], result_r+9*slot, result_p+3*slot);
}

struct Box { Vec lo, hi; };

__device__ bool overlaps_world(Box a, Box b) {
    return a.lo.x <= b.hi.x && b.lo.x <= a.hi.x &&
           a.lo.y <= b.hi.y && b.lo.y <= a.hi.y &&
           a.lo.z <= b.hi.z && b.lo.z <= a.hi.z;
}

extern "C" __global__ void link_world_bounds(
    const Box* local, const int* mapping, const double* rotations, const double* origins,
    const double* fixed_r, const double* fixed_p, int poses, int items, int frames, Box* own
) {
    int job = blockIdx.x * blockDim.x + threadIdx.x;
    if (job >= poses * items) return;
    int item = job % items, pose = job / items;
    int frame = mapping[item];
    const double* r = frame < 0 ? fixed_r+9*item : rotations+9*(pose*frames+frame);
    const double* p = frame < 0 ? fixed_p+3*item : origins+3*(pose*frames+frame);
    Box box = local[item];
    Vec half = (box.hi-box.lo)*0.5f, center = (box.hi+box.lo)*0.5f;
    float lower[3], upper[3];
    for (int i=0;i<3;++i) {
        const double* axis = r+3*i;
        double mid = axis[0]*center.x+axis[1]*center.y+axis[2]*center.z+p[i];
        double extent = fabs(axis[0])*half.x+fabs(axis[1])*half.y+fabs(axis[2])*half.z;
        double margin = 2.0e-6*(1.0+fabs(mid)+extent);
        lower[i] = float(mid-extent-margin);
        upper[i] = float(mid+extent+margin);
    }
    own[job] = {{lower[0],lower[1],lower[2]}, {upper[0],upper[1],upper[2]}};
}

extern "C" __global__ void flat_aabb_pairs(
    const Box* own, const int2* items, int poses, int item_count, int pair_count,
    int* active, int* active_count
) {
    int job = blockIdx.x * blockDim.x + threadIdx.x;
    if (job >= poses * pair_count) return;
    int2 pair = items[job % pair_count];
    const Box* link = own + (job / pair_count) * item_count;
    if (overlaps_world(link[pair.x], link[pair.y]))
        active[atomicAdd(active_count, 1)] = job;
}

// Preorder spans allow stackless traversal. Refit children before their parent.
extern "C" __global__ void refit_hierarchy(
    const Box* own, const int* item_by_node, const int* parents, const int2* spans,
    int poses, int items, int nodes, int groups, Box* subtree
) {
    int job = blockIdx.x * blockDim.x + threadIdx.x;
    if (job >= poses * groups) return;
    int pose = job / groups;
    int2 group = spans[job % groups];
    Box* boxes = subtree + pose*nodes;
    for (int n=group.x;n<group.y;++n) {
        int item = item_by_node[n];
        if (item >= 0) boxes[n] = own[pose*items+item];
        else {
            float inf = __int_as_float(0x7f800000);
            boxes[n] = {{inf,inf,inf},{-inf,-inf,-inf}};
        }
    }
    for (int n=group.y-1;n>group.x;--n) {
        int p = parents[n];
        boxes[p] = {min_vec(boxes[p].lo,boxes[n].lo),max_vec(boxes[p].hi,boxes[n].hi)};
    }
}

extern "C" __global__ void hierarchy_pairs(
    const Box* own, const Box* subtree, const int* item_by_node, const int* escape,
    const int2* spans, const int2* groups, const int* pair_ids, int poses, int node_count,
    int group_pairs, int item_count, int pair_count, int* active, int* active_count
) {
    int job = blockIdx.x * blockDim.x + threadIdx.x;
    if (job >= poses * group_pairs) return;
    int pose = job / group_pairs;
    int2 group = groups[job % group_pairs];
    int2 a = spans[group.x], b = spans[group.y];
    const Box* sub = subtree+pose*node_count;
    const Box* link = own+pose*item_count;
    for (int i=a.x;i<a.y;) {
        if (!overlaps_world(sub[i],sub[b.x])) { i = escape[i]; continue; }
        int left = item_by_node[i++];
        if (left < 0) continue;
        for (int j=b.x;j<b.y;) {
            if (!overlaps_world(link[left],sub[j])) { j = escape[j]; continue; }
            int right = item_by_node[j++];
            if (right < 0 || (group.x == group.y && left >= right)) continue;
            int pair = pair_ids[left*item_count+right];
            if (pair >= 0 && overlaps_world(link[left],link[right]))
                active[atomicAdd(active_count,1)] = pose*pair_count+pair;
        }
    }
}
