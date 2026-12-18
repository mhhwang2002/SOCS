__device__ unsigned int spread(unsigned int x) {
    x = (x | (x << 16)) & 0x030000ff;
    x = (x | (x << 8)) & 0x0300f00f;
    x = (x | (x << 4)) & 0x030c30c3;
    return (x | (x << 2)) & 0x09249249;
}

extern "C" __global__ void sv_morton(
    const double* centers, const double* lo, const double* hi, int count, unsigned long long* keys
) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= count) return;
    unsigned int code = 0;
    for (int axis = 0; axis < 3; ++axis) {
        double span = hi[axis] - lo[axis];
        double x = span > 0 ? (centers[3*i+axis] - lo[axis]) / span : 0;
        code |= spread((unsigned int)(fmin(1., fmax(0., x)) * 1023.)) << axis;
    }
    keys[i] = ((unsigned long long)code << 32) | (unsigned int)i;
}

extern "C" __global__ void sv_leaves(
    const double2* parts, int directions, const long long* order,
    int leaves, int capacity, double2* boxes
) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= capacity) return;
    const double inf = __longlong_as_double(0x7ff0000000000000LL);
    for (int a = 0; a < 3; ++a)
        boxes[3*(capacity+i)+a] = i < leaves ? parts[order[i]*directions+a] : make_double2(inf,-inf);
}

extern "C" __global__ void sv_merge(double2* boxes, int start) {
    int j = blockIdx.x * blockDim.x + threadIdx.x;
    if (j >= start) return;
    int node = start + j;
    for (int a = 0; a < 3; ++a) {
        double2 l = boxes[6*node+a], r = boxes[6*node+3+a];
        boxes[3*node+a] = make_double2(fmin(l.x,r.x), fmax(l.y,r.y));
    }
}

__device__ bool sv_overlap(const double2* a, const double2* b) {
    for (int d = 0; d < 3; ++d)
        if (a[d].x > a[d].y || b[d].x > b[d].y || a[d].y < b[d].x || b[d].y < a[d].x)
            return false;
    return true;
}

__device__ double sv_surface(const double2* box) {
    double x = box[0].y-box[0].x, y = box[1].y-box[1].x, z = box[2].y-box[2].x;
    return x*y + y*z + z*x;
}

__device__ bool sv_leaf_hit(
    const double2* a, int na, const double2* b, int nb,
    const double* normals, const int* triples, const double* inverses, int triple_count
) {
    if (na == 3 && nb == 3) return true;
    double rhs[26];
    double scale = 0;
    for (int d = 0; d < 13; ++d) {
        double2 slab = na == 13 ? a[d] : b[d];
        if (d < 3 || (na == 13 && nb == 13)) {
            slab.x = fmax(a[d].x,b[d].x);
            slab.y = fmin(a[d].y,b[d].y);
        }
        if (slab.x > slab.y) return false;
        rhs[2*d] = slab.y;
        rhs[2*d+1] = -slab.x;
        scale = fmax(scale, fmax(fabs(slab.x),fabs(slab.y)));
    }
    const double tolerance = 1.e-12 + 1.e-12 * scale;
    for (int t = 0; t < triple_count; ++t) {
        const double* inv = inverses + 9*t;
        double x = rhs[triples[3*t]], y = rhs[triples[3*t+1]], z = rhs[triples[3*t+2]];
        double px = inv[0]*x+inv[1]*y+inv[2]*z;
        double py = inv[3]*x+inv[4]*y+inv[5]*z;
        double pz = inv[6]*x+inv[7]*y+inv[8]*z;
        bool inside = true;
        for (int k = 0; k < 26; ++k) {
            const double* n = normals + 3*k;
            if (n[0]*px+n[1]*py+n[2]*pz > rhs[k]+tolerance) { inside = false; break; }
        }
        if (inside) return true;
    }
    return false;
}

extern "C" __global__ void sv_visit(
    const int2* frontier, int size, const double2* boxes_a, const double2* boxes_b,
    int base_a, int base_b, const long long* order_a, const long long* order_b,
    const double2* parts_a, const double2* parts_b, int dirs_a, int dirs_b,
    const double* normals, const int* triples, const double* inverses, int triple_count,
    int2* children, int* counts, int* status
) {
    int j = blockIdx.x * blockDim.x + threadIdx.x;
    if (j >= size) return;
    counts[j] = 0;
    int2 pair = frontier[j];
    const double2* a = boxes_a+3*pair.x;
    const double2* b = boxes_b+3*pair.y;
    if (!sv_overlap(a,b)) return;
    bool leaf_a = pair.x >= base_a, leaf_b = pair.y >= base_b;
    if (leaf_a && leaf_b) {
        atomicAdd(status+1,1);
        if (sv_leaf_hit(parts_a+dirs_a*order_a[pair.x-base_a], dirs_a,
                        parts_b+dirs_b*order_b[pair.y-base_b], dirs_b,
                        normals, triples, inverses, triple_count))
            atomicExch(status,1);
        return;
    }
    int2 left = pair, right = pair;
    if (!leaf_a && (leaf_b || sv_surface(a) >= sv_surface(b))) {
        left.x *= 2;
        right.x = left.x+1;
    } else {
        left.y *= 2;
        right.y = left.y+1;
    }
    // Ignore empty padding subtrees.
    const double2* left_box = left.x != pair.x ? boxes_a+3*left.x : boxes_b+3*left.y;
    const double2* right_box = right.x != pair.x ? boxes_a+3*right.x : boxes_b+3*right.y;
    if (left_box[0].x <= left_box[0].y)
        children[2*j+counts[j]++] = left;
    if (right_box[0].x <= right_box[0].y)
        children[2*j+counts[j]++] = right;
}

extern "C" __global__ void sv_scatter(
    const int2* children, const int* counts, const int* ends, int size, int2* next
) {
    int j = blockIdx.x * blockDim.x + threadIdx.x;
    if (j >= size) return;
    for (int k = 0; k < counts[j]; ++k)
        next[ends[j]-counts[j]+k] = children[2*j+k];
}
