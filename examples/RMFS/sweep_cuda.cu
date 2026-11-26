#include <cuda_runtime.h>
#include <cstddef>
#include <cstdint>
#include <new>

#ifdef _WIN32
#define RMFS_EXPORT __declspec(dllexport)
#else
#define RMFS_EXPORT __attribute__((visibility("default")))
#endif

// Each box is packed as lower x/y followed by upper x/y.
__global__ void intersect_boxes(const double* boxes, size_t first_count,
                                size_t pair_count, double tolerance, int* hit) {
    for (size_t pair = blockIdx.x * blockDim.x + threadIdx.x;
         pair < pair_count; pair += gridDim.x * blockDim.x) {
        const double* a = boxes + 4 * (pair % first_count);
        const double* b = boxes + 4 * (first_count + pair / first_count);
        if (a[0] <= b[2] + tolerance && b[0] <= a[2] + tolerance &&
            a[1] <= b[3] + tolerance && b[1] <= a[3] + tolerance) {
            atomicExch(hit, 1);
            return;
        }
    }
}

extern "C" RMFS_EXPORT const char* rmfs_cuda_error(int code) {
    return cudaGetErrorString(static_cast<cudaError_t>(code));
}

extern "C" RMFS_EXPORT int rmfs_cuda_check_device() {
    int count = 0;
    const auto status = cudaGetDeviceCount(&count);
    if (status != cudaSuccess) return status;
    return count > 0 ? cudaSuccess : cudaErrorNoDevice;
}

extern "C" RMFS_EXPORT int rmfs_cuda_intersects(
    const double* boxes, size_t first_count, size_t second_count,
    double tolerance, int* hit) {
    if (first_count == 0 || second_count == 0) {
        *hit = 0;
        return cudaSuccess;
    }
    if (first_count > SIZE_MAX / second_count ||
        second_count > SIZE_MAX / (4 * sizeof(double)) ||
        first_count > SIZE_MAX / (4 * sizeof(double)) - second_count) {
        return cudaErrorInvalidValue;
    }
    const size_t bytes = 4 * sizeof(double) * (first_count + second_count);
    const size_t pairs = first_count * second_count;
    double* device_boxes = nullptr;
    int* device_hit = nullptr;
    auto status = cudaMalloc(&device_boxes, bytes);
    if (status == cudaSuccess) status = cudaMalloc(&device_hit, sizeof(int));
    if (status == cudaSuccess) {
        status = cudaMemcpy(device_boxes, boxes, bytes, cudaMemcpyHostToDevice);
    }
    if (status == cudaSuccess) status = cudaMemset(device_hit, 0, sizeof(int));
    if (status == cudaSuccess) {
        constexpr int threads = 256;
        const size_t blocks = (pairs - 1) / threads + 1;
        intersect_boxes<<<blocks < 256 ? blocks : 256, threads>>>(
            device_boxes, first_count, pairs, tolerance, device_hit);
        status = cudaGetLastError();
    }
    if (status == cudaSuccess) {
        status = cudaMemcpy(hit, device_hit, sizeof(int), cudaMemcpyDeviceToHost);
    }
    const auto free_hit = cudaFree(device_hit);
    const auto free_boxes = cudaFree(device_boxes);
    if (status != cudaSuccess) return status;
    return free_hit != cudaSuccess ? free_hit : free_boxes;
}

// One block per admission query. Each metadata row holds candidate offset,
// candidate count, occupied count. Both box ranges are adjacent.
__global__ void intersect_queries(const double* boxes, const size_t* queries,
                                  double tolerance, int* hits) {
    const size_t* query = queries + 3 * blockIdx.x;
    const double* first = boxes + 4 * query[0];
    const size_t count = query[1];
    for (size_t pair = threadIdx.x; pair < count * query[2]; pair += blockDim.x) {
        const double* a = first + 4 * (pair % count);
        const double* b = first + 4 * (count + pair / count);
        if (a[0] <= b[2] + tolerance && b[0] <= a[2] + tolerance &&
            a[1] <= b[3] + tolerance && b[1] <= a[3] + tolerance) {
            atomicExch(hits + blockIdx.x, 1);
            return;
        }
    }
}

extern "C" RMFS_EXPORT int rmfs_cuda_intersects_many(
    const double* boxes, size_t box_count, const size_t* queries, unsigned int count,
    double tolerance, int* hits) {
    if (count == 0) return cudaSuccess;
    const size_t box_bytes = 4 * sizeof(double) * box_count;
    const size_t query_bytes = 3 * sizeof(size_t) * count;
    const size_t hit_bytes = sizeof(int) * count;
    double* device_boxes = nullptr;
    size_t* device_queries = nullptr;
    int* device_hits = nullptr;
    auto status = cudaMalloc(&device_boxes, box_bytes);
    if (status == cudaSuccess) status = cudaMalloc(&device_queries, query_bytes);
    if (status == cudaSuccess) status = cudaMalloc(&device_hits, hit_bytes);
    if (status == cudaSuccess) status = cudaMemcpy(device_boxes, boxes, box_bytes, cudaMemcpyHostToDevice);
    if (status == cudaSuccess) status = cudaMemcpy(device_queries, queries, query_bytes, cudaMemcpyHostToDevice);
    if (status == cudaSuccess) status = cudaMemset(device_hits, 0, hit_bytes);
    if (status == cudaSuccess) {
        intersect_queries<<<count, 128>>>(device_boxes, device_queries, tolerance, device_hits);
        status = cudaGetLastError();
    }
    if (status == cudaSuccess) status = cudaMemcpy(hits, device_hits, hit_bytes, cudaMemcpyDeviceToHost);
    const auto free_hits = cudaFree(device_hits);
    const auto free_queries = cudaFree(device_queries);
    const auto free_boxes = cudaFree(device_boxes);
    if (status != cudaSuccess) return status;
    if (free_hits != cudaSuccess) return free_hits;
    return free_queries != cudaSuccess ? free_queries : free_boxes;
}

struct SweepArena {
    double* boxes = nullptr;
    size_t* metadata = nullptr;
    int* hits = nullptr;
    size_t box_capacity = 0;
    size_t metadata_capacity = 0;
    size_t hit_capacity = 0;
};

template <typename T>
cudaError_t reserve(T*& buffer, size_t& capacity, size_t needed, size_t preserve = 0) {
    if (needed <= capacity) return cudaSuccess;
    const size_t size = needed > 2 * capacity ? needed : 2 * capacity;
    T* replacement = nullptr;
    auto status = cudaMalloc(&replacement, size * sizeof(T));
    if (status == cudaSuccess && preserve) {
        status = cudaMemcpy(replacement, buffer, preserve * sizeof(T), cudaMemcpyDeviceToDevice);
    }
    if (status != cudaSuccess) {
        cudaFree(replacement);
        return status;
    }
    cudaFree(buffer);
    buffer = replacement;
    capacity = size;
    return cudaSuccess;
}

extern "C" RMFS_EXPORT SweepArena* rmfs_cuda_arena_create() {
    return new (std::nothrow) SweepArena();
}

extern "C" RMFS_EXPORT void rmfs_cuda_arena_destroy(SweepArena* arena) {
    cudaFree(arena->boxes);
    cudaFree(arena->metadata);
    cudaFree(arena->hits);
    delete arena;
}

// The first count+1 entries delimit queries. Each query contains the
// candidate range followed by the occupied ranges, all in the same arena.
__global__ void intersect_resident(const double* boxes, const size_t* offsets,
                                   double tolerance, int* hits) {
    const size_t* request = offsets + offsets[blockIdx.x];
    const size_t* end = offsets + offsets[blockIdx.x + 1];
    const size_t count = request[1];
    const double* first = boxes + 4 * request[0];
    for (const size_t* other = request + 2; other < end; other += 2) {
        const double* occupied = boxes + 4 * other[0];
        for (size_t pair = threadIdx.x; pair < count * other[1]; pair += blockDim.x) {
            const double* a = first + 4 * (pair % count);
            const double* b = occupied + 4 * (pair / count);
            if (a[0] <= b[2] + tolerance && b[0] <= a[2] + tolerance &&
                a[1] <= b[3] + tolerance && b[1] <= a[3] + tolerance) {
                atomicExch(hits + blockIdx.x, 1);
                return;
            }
        }
    }
}

extern "C" RMFS_EXPORT int rmfs_cuda_arena_intersects(
    SweepArena* arena, const double* new_boxes, size_t first_new_box, size_t new_count,
    const size_t* metadata, size_t metadata_count, unsigned int count,
    double tolerance, int* hits) {
    if (!arena || !count) return cudaErrorInvalidValue;
    auto status = reserve(arena->boxes, arena->box_capacity,
                          4 * (first_new_box + new_count), 4 * first_new_box);
    if (status == cudaSuccess) {
        status = reserve(arena->metadata, arena->metadata_capacity, metadata_count);
    }
    if (status == cudaSuccess) status = reserve(arena->hits, arena->hit_capacity, count);
    if (status == cudaSuccess && new_count) {
        status = cudaMemcpy(arena->boxes + 4 * first_new_box, new_boxes,
                            4 * new_count * sizeof(double), cudaMemcpyHostToDevice);
    }
    if (status == cudaSuccess) {
        status = cudaMemcpy(arena->metadata, metadata, metadata_count * sizeof(size_t),
                            cudaMemcpyHostToDevice);
    }
    if (status == cudaSuccess) status = cudaMemset(arena->hits, 0, count * sizeof(int));
    if (status == cudaSuccess) {
        intersect_resident<<<count, 128>>>(arena->boxes, arena->metadata, tolerance, arena->hits);
        status = cudaGetLastError();
    }
    if (status == cudaSuccess) {
        status = cudaMemcpy(hits, arena->hits, count * sizeof(int), cudaMemcpyDeviceToHost);
    }
    return status;
}
