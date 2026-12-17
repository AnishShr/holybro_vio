// gpu_check.cu: CUDA, cuBLAS and cuDNN on the Jetson's GPU (validate.py's host and gpu steps compile and run it).
// Prints the versions and the device, runs a kernel, a cuBLAS SGEMM and a cuDNN ReLU, each checked against the
// expected numbers. Last line "gpu_check: PASS" (exit 0) or "gpu_check: FAIL <what>" (exit 1).
#include <cstdio>
#include <vector>

#include <cublas_v2.h>
#include <cuda_runtime.h>
#include <cudnn.h>

#define CHECK_CUDA(call)                                                                                    \
  do {                                                                                                      \
    cudaError_t e_ = (call);                                                                                \
    if (e_ != cudaSuccess) {                                                                                \
      std::printf("gpu_check: FAIL %s: %s (%d)\n", #call, cudaGetErrorString(e_), static_cast<int>(e_));    \
      return 1;                                                                                             \
    }                                                                                                       \
  } while (0)
#define CHECK_CUBLAS(call)                                                                                  \
  do {                                                                                                      \
    cublasStatus_t s_ = (call);                                                                             \
    if (s_ != CUBLAS_STATUS_SUCCESS) {                                                                      \
      std::printf("gpu_check: FAIL %s: cuBLAS status %d\n", #call, static_cast<int>(s_));                   \
      return 1;                                                                                             \
    }                                                                                                       \
  } while (0)
#define CHECK_CUDNN(call)                                                                                   \
  do {                                                                                                      \
    cudnnStatus_t s_ = (call);                                                                              \
    if (s_ != CUDNN_STATUS_SUCCESS) {                                                                       \
      std::printf("gpu_check: FAIL %s: %s\n", #call, cudnnGetErrorString(s_));                              \
      return 1;                                                                                             \
    }                                                                                                       \
  } while (0)

__global__ void saxpy(int n, float a, const float *x, float *y) {
  int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i < n) y[i] = a * x[i] + y[i];
}

int main() {
  int driver = 0, runtime = 0, devices = 0;
  CHECK_CUDA(cudaDriverGetVersion(&driver));
  CHECK_CUDA(cudaRuntimeGetVersion(&runtime));
  std::printf("CUDA: driver %d.%d, runtime %d.%d\n", driver / 1000, (driver % 1000) / 10, runtime / 1000,
              (runtime % 1000) / 10);
  CHECK_CUDA(cudaGetDeviceCount(&devices));
  cudaDeviceProp p;
  CHECK_CUDA(cudaGetDeviceProperties(&p, 0));
  std::printf("device 0 of %d: %s, sm_%d%d, %.1f GB, integrated %d\n", devices, p.name, p.major, p.minor,
              p.totalGlobalMem / 1e9, p.integrated);

  // A kernel: y = 3 x + y with x = 1, y = 2 -> 5 everywhere
  const int n = 1 << 20;
  std::vector<float> x(n, 1.0f), y(n, 2.0f);
  float *dx = nullptr, *dy = nullptr;
  CHECK_CUDA(cudaMalloc(&dx, n * sizeof(float)));
  CHECK_CUDA(cudaMalloc(&dy, n * sizeof(float)));
  CHECK_CUDA(cudaMemcpy(dx, x.data(), n * sizeof(float), cudaMemcpyHostToDevice));
  CHECK_CUDA(cudaMemcpy(dy, y.data(), n * sizeof(float), cudaMemcpyHostToDevice));
  saxpy<<<(n + 255) / 256, 256>>>(n, 3.0f, dx, dy);
  CHECK_CUDA(cudaGetLastError());
  CHECK_CUDA(cudaMemcpy(y.data(), dy, n * sizeof(float), cudaMemcpyDeviceToHost));
  for (int i = 0; i < n; ++i) {
    if (y[i] != 5.0f) {
      std::printf("gpu_check: FAIL kernel: y[%d] = %g, not 5\n", i, y[i]);
      return 1;
    }
  }
  std::printf("kernel: saxpy on %d floats OK\n", n);

  // cuBLAS: C = A B with A = 1, B = 0.5 (64 x 64) -> 32 everywhere
  const int m = 64;
  std::vector<float> a(m * m, 1.0f), b(m * m, 0.5f), c(m * m, 0.0f);
  float *da = nullptr, *db = nullptr, *dc = nullptr;
  CHECK_CUDA(cudaMalloc(&da, m * m * sizeof(float)));
  CHECK_CUDA(cudaMalloc(&db, m * m * sizeof(float)));
  CHECK_CUDA(cudaMalloc(&dc, m * m * sizeof(float)));
  CHECK_CUDA(cudaMemcpy(da, a.data(), m * m * sizeof(float), cudaMemcpyHostToDevice));
  CHECK_CUDA(cudaMemcpy(db, b.data(), m * m * sizeof(float), cudaMemcpyHostToDevice));
  cublasHandle_t blas;
  CHECK_CUBLAS(cublasCreate(&blas));
  int blas_version = 0;
  CHECK_CUBLAS(cublasGetVersion(blas, &blas_version));
  const float one = 1.0f, zero = 0.0f;
  CHECK_CUBLAS(cublasSgemm(blas, CUBLAS_OP_N, CUBLAS_OP_N, m, m, m, &one, da, m, db, m, &zero, dc, m));
  CHECK_CUDA(cudaMemcpy(c.data(), dc, m * m * sizeof(float), cudaMemcpyDeviceToHost));
  for (int i = 0; i < m * m; ++i) {
    if (c[i] != 32.0f) {
      std::printf("gpu_check: FAIL cuBLAS: C[%d] = %g, not 32\n", i, c[i]);
      return 1;
    }
  }
  CHECK_CUBLAS(cublasDestroy(blas));
  std::printf("cuBLAS %d: %dx%d SGEMM OK\n", blas_version, m, m);

  // cuDNN: ReLU of -1, 2, -3, 4, ... (16 values) -> 0, 2, 0, 4, ...
  cudnnHandle_t dnn;
  CHECK_CUDNN(cudnnCreate(&dnn));
  const size_t v = cudnnGetVersion();
  cudnnTensorDescriptor_t t;
  CHECK_CUDNN(cudnnCreateTensorDescriptor(&t));
  CHECK_CUDNN(cudnnSetTensor4dDescriptor(t, CUDNN_TENSOR_NCHW, CUDNN_DATA_FLOAT, 1, 1, 4, 4));
  cudnnActivationDescriptor_t relu;
  CHECK_CUDNN(cudnnCreateActivationDescriptor(&relu));
  CHECK_CUDNN(cudnnSetActivationDescriptor(relu, CUDNN_ACTIVATION_RELU, CUDNN_NOT_PROPAGATE_NAN, 0.0));
  std::vector<float> in(16), out(16, -9.0f);
  for (int i = 0; i < 16; ++i) in[i] = (i % 2 ? 1.0f : -1.0f) * (i + 1);
  CHECK_CUDA(cudaMemcpy(dx, in.data(), 16 * sizeof(float), cudaMemcpyHostToDevice));
  CHECK_CUDNN(cudnnActivationForward(dnn, relu, &one, t, dx, &zero, t, dy));
  CHECK_CUDA(cudaMemcpy(out.data(), dy, 16 * sizeof(float), cudaMemcpyDeviceToHost));
  for (int i = 0; i < 16; ++i) {
    const float want = in[i] > 0.0f ? in[i] : 0.0f;
    if (out[i] != want) {
      std::printf("gpu_check: FAIL cuDNN: ReLU[%d] = %g, not %g\n", i, out[i], want);
      return 1;
    }
  }
  CHECK_CUDNN(cudnnDestroyActivationDescriptor(relu));
  CHECK_CUDNN(cudnnDestroyTensorDescriptor(t));
  CHECK_CUDNN(cudnnDestroy(dnn));
  std::printf("cuDNN %zu.%zu.%zu: ReLU OK\n", v / 10000, (v % 10000) / 100, v % 100);

  cudaFree(dx);
  cudaFree(dy);
  cudaFree(da);
  cudaFree(db);
  cudaFree(dc);
  std::printf("gpu_check: PASS\n");
  return 0;
}
