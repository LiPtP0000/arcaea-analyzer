# Native dependencies

- `json.hpp`: nlohmann/json v3.11.3, MIT; license embedded in the header.
- `httplib.h`: cpp-httplib v0.18.3, MIT; license embedded in the header.
- SQLite: system `libsqlite3.so.0`; header discovered from the existing conda prefix or `libsqlite3-dev`. No conda shared-library search path is injected into the executable.
- OpenSSL: system libcrypto, used through the EVP digest interface.
- TCMalloc: optional existing system `libtcmalloc_minimal`; default enabled when found, switch `ARCAEA_ENABLE_TCMALLOC=OFF` uses the default allocator. No package is installed by the build; the build reports its selected path.

Build with `clang++` and two build jobs, or one job when resources are limited. The core library and native tests precompile `json.hpp`; an available `ccache` uses `build/ccache` with a 512 MiB capacity limit. Release builds retain strict floating-point flags.

## Frozen JavaScript numeric compatibility

`ieee754.cpp` contains only the argument reduction, sine, cosine and arc cosine
subset adapted from Node v24.22.3's V8 `deps/v8/src/base/ieee754.cc`.
Upstream SHA256: `1bf999809d4c4c1d31ad5ff3578d32614796f159e08b9e7782560d017721a0c2`.
Upstream: https://github.com/nodejs/node/blob/v24.22.3/deps/v8/src/base/ieee754.cc
Sun/fdlibm notice remains in the file; V8 BSD terms are in `V8-LICENSE`.
V8 bit casts are replaced by C++17 `memcpy`; runtime includes and unused functions
are removed. These arithmetic routines do not embed JavaScript or link Node/V8.
