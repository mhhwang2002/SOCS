struct V3 { double x, y, z; };

__device__ V3 sub(V3 a, V3 b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
__device__ V3 cross_sv(V3 a, V3 b) {
    return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}
__device__ double dot_sv(V3 a, V3 b) { return a.x*b.x+a.y*b.y+a.z*b.z; }

__device__ bool separated(V3 d, const V3* points, V3 half, double slack) {
    double low = dot_sv(d,points[0]), high = low;
    for (int i = 1; i < 4; ++i) {
        double v = dot_sv(d,points[i]);
        low = fmin(low,v);
        high = fmax(high,v);
    }
    double sum = fabs(d.x)+fabs(d.y)+fabs(d.z);
    double radius = fabs(d.x)*half.x+fabs(d.y)*half.y+fabs(d.z)*half.z;
    return low > radius+slack*sum || high < -radius-slack*sum;
}

__device__ bool tetra_box(const V3* points, V3 half, double slack) {
    const V3 axes[3] = {{1,0,0},{0,1,0},{0,0,1}};
    for (V3 axis : axes)
        if (separated(axis,points,half,slack)) return false;
    for (int i = 0; i < 4; ++i) {
        V3 e = sub(points[(i+1)%4],points[i]);
        V3 f = sub(points[(i+2)%4],points[i]);
        if (separated(cross_sv(e,f),points,half,slack)) return false;
        for (int j = i+1; j < 4; ++j) {
            V3 edge = sub(points[j],points[i]);
            for (V3 axis : axes)
                if (separated(cross_sv(edge,axis),points,half,slack)) return false;
        }
    }
    return true;
}

extern "C" __global__ void mesh_sweep_box(
    const V3* vertices, const long long* faces, const double* deviation,
    int vertex_count, int triangles, int segments, const V3* box, int* flags
) {
    int job = blockIdx.x*blockDim.x+threadIdx.x;
    if (job >= triangles*segments) return;
    int segment = job / triangles;
    const long long* face = faces + 3 * (job % triangles);
    double eps = deviation[segment];
    V3 half = box[1];
    double scale = fabs(box[0].x)+fabs(box[0].y)+fabs(box[0].z)+half.x+half.y+half.z;
    double slack = 1.e-12 * (1+scale);
    V3 expanded = {half.x+eps,half.y+eps,half.z+eps};
    V3 points[6];
    double lx=0, ly=0, lz=0, hx=0, hy=0, hz=0;
    for (int k = 0; k < 6; ++k) {
        V3 p = sub(vertices[(segment+k/3)*vertex_count+face[k%3]],box[0]);
        points[k] = p;
        lx=k?fmin(lx,p.x):p.x; ly=k?fmin(ly,p.y):p.y; lz=k?fmin(lz,p.z):p.z;
        hx=k?fmax(hx,p.x):p.x; hy=k?fmax(hy,p.y):p.y; hz=k?fmax(hz,p.z):p.z;
    }
    if (lx>expanded.x+slack || ly>expanded.y+slack || lz>expanded.z+slack ||
        hx<-expanded.x-slack || hy<-expanded.y-slack || hz<-expanded.z-slack) return;
    const int tetra[3][4] = {{0,1,2,5},{0,1,4,5},{0,3,4,5}};
    V3 shrunken = {half.x-eps-2*slack,half.y-eps-2*slack,half.z-eps-2*slack};
    for (int i = 0; i < 3; ++i) {
        V3 cell[4] = {points[tetra[i][0]], points[tetra[i][1]], points[tetra[i][2]], points[tetra[i][3]]};
        if (tetra_box(cell,expanded,slack)) {
            atomicExch(flags,1);
            if (shrunken.x >= 0 && shrunken.y >= 0 && shrunken.z >= 0 &&
                tetra_box(cell,shrunken,slack)) {
                atomicExch(flags+1,1);
                return;
            }
        }
    }
}

// Mark voxels touched by any tetrahedron expanded by its segment error.
extern "C" __global__ void mesh_sweep_voxels(
    const V3* vertices, const long long* faces, const double* deviation,
    int vertex_count, int triangles, int segments, const double* grid,
    int nx, int ny, int nz, unsigned int* bits, int* overflow
) {
    int job = blockIdx.x*blockDim.x+threadIdx.x;
    if (job >= triangles*segments) return;
    int segment = job / triangles;
    const long long* face = faces + 3*(job%triangles);
    V3 p[6];
    double low[3], high[3];
    for (int k = 0; k < 6; ++k) {
        p[k] = vertices[(segment+k/3)*vertex_count+face[k%3]];
        double v[3] = {p[k].x,p[k].y,p[k].z};
        for (int d = 0; d < 3; ++d) {
            low[d] = k ? fmin(low[d],v[d]) : v[d];
            high[d] = k ? fmax(high[d],v[d]) : v[d];
        }
    }
    double pitch = grid[3];
    double scale = fmax(fabs(low[0]),fabs(high[0])) +
                   fmax(fabs(low[1]),fabs(high[1])) +
                   fmax(fabs(low[2]),fabs(high[2]));
    double slack = 1.e-11*(1.+scale);
    double padding = deviation[segment] + slack;
    int first[3], last[3], dims[3] = {nx,ny,nz};
    for (int d = 0; d < 3; ++d) {
        double lo = floor((low[d]-padding-grid[d])/pitch);
        double hi = floor((high[d]+padding-grid[d])/pitch);
        if (lo < 0 || hi >= dims[d] || !isfinite(lo) || !isfinite(hi)) {
            atomicExch(overflow,1);
            return;
        }
        first[d] = int(lo);
        last[d] = int(hi);
    }
    double extent = pitch*0.5+padding;
    V3 half = {extent,extent,extent};
    const int tetra[3][4] = {{0,1,2,5},{0,1,4,5},{0,3,4,5}};
    for (int z = first[2]; z <= last[2]; ++z)
        for (int y = first[1]; y <= last[1]; ++y)
            for (int x = first[0]; x <= last[0]; ++x) {
                long long id = (static_cast<long long>(z)*ny+y)*nx+x;
                unsigned int mask = 1U << (id%32);
                // The final value only grows. An atomic read avoids duplicate SAT work.
                if (atomicOr(bits+id/32,0) & mask) continue;
                V3 center = {grid[0]+(x+0.5)*pitch,grid[1]+(y+0.5)*pitch,
                             grid[2]+(z+0.5)*pitch};
                for (int t = 0; t < 3; ++t) {
                    V3 cell[4] = {sub(p[tetra[t][0]],center),sub(p[tetra[t][1]],center),
                                  sub(p[tetra[t][2]],center),sub(p[tetra[t][3]],center)};
                    if (tetra_box(cell,half,slack)) {
                        atomicOr(bits+id/32,mask);
                        break;
                    }
                }
            }
}
