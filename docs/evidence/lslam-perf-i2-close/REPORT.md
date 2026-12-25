# LSLAM-PERF-I2-CLOSE — OpenBLAS production promotion

**Verdict:** PASS (promotion + baseline commit)  
**Predecessor baseline:** `e3bfb347070d2e0b5b633cf799a9be4c544f7a24`  
**No push**

## Production backend

- Preferred: OpenBLAS, single-threaded (`LSLAM_BLAS_BACKEND=auto|openblas|system`)
- Mechanism: `tools/ensure_localslam_blas.sh` (stacks) + `src/localslam/launch/blas_env.py` (standalone launch)
- Install: `sudo apt-get install -y libopenblas0-pthread` or `./tools/setup_localslam_openblas.sh` → `deps/openblas-pthread`
- Netlib/system remains supported; OpenBLAS is not a mandatory build dependency
- Startup logs effective backend once (`blas_runtime_report`)
- System `update-alternatives` unchanged

## Cumulative performance (I1c+I2 live oval)

| Metric | Original | Structured + OpenBLAS |
|--------|---------:|----------------------:|
| Quad visual median | 21.95 ms | 10.95 ms |
| FW visual median | 23.80 ms | 11.67 ms |
| Quad correct median | 11.76 ms | 1.15 ms |
| FW correct median | 13.29 ms | 1.34 ms |

See `docs/design/localslam-computational-performance.md` and `docs/evidence/lslam-perf-i2/REPORT.md`.

## Commit scope

Accepted I1a/I1b structured visual math, I2 stage profiling (default off), OpenBLAS selection utilities, docs, compact evidence.
