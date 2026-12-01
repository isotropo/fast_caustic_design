# Fast Caustic Design

A C++17 command-line prototype for designing freeform lens surfaces whose projected light forms a target image. The implementation combines grid-based optimal transport (OT), inverse Snell-law normal computation, and Ceres-based normal integration.

This repository is an early open-source prototype with significant limitations. A fully reworked commercial version supporting generic shapes and nearby point light sources is in active development. For custom pieces or professional enquiries, visit [dyopton.be](https://dyopton.be/) or contact dylan@dyopton.be.

## What the program does

The executable takes a target brightness image and produces a solid Wavefront OBJ lens:

```text
target image
    ↓
pixel-density field
    ↓
optimal-transport map
    ↓
2D ray destinations
    ↓
inverse Snell law
    ↓
desired surface normals
    ↓
Ceres normal integration
    ↓
solid OBJ lens
```

The target image is treated as a light-intensity distribution. A supplied source image can describe a non-uniform input distribution; without one, the source is intended to be uniform.

## Quick start

### Prebuilt release

Download a build from [Releases](https://github.com/dylanmsu/fast_caustic_design/releases), then run it with paths appropriate for your installation.

### Example

When running from a `build/` directory:

```bash
./caustic_design \
  -res 512 \
  -focal_l 1.5 \
  -thickness 0.2 \
  -mesh_width 1 \
  -in_trg ../data/ring.png \
  -output ./ring.obj
```

The program writes the generated solid model to the path given by `-output`. If that path does not end in `.obj`, it is treated as a directory and `output.obj` is appended.

The executable also accepts procedural density fields:

```bash
./caustic_design -in_trg :8:256: -res 150
```

The procedural syntax is `:pattern_id:resolution:`. The available pattern IDs are defined in `apps/common/analytical_functions.cpp`; the CLI help lists the commonly used IDs.

## Command-line options

Required:

```text
-in_trg <file|:id:resolution:>  Target image or procedural density
```

Common geometry and input options:

```text
-in_src <file>       Optional source-light image; omitted means uniform source
-res <integer>       Surface grid resolution; default 100
-focal_l <number>    Projection-plane distance; default 1.0
-thickness <number>  Solid-lens thickness; default 0.2
-mesh_width <number> Lens width and height; default 1.0
-output <path>       OBJ file or output directory; default ./output.obj
```

Optimal-transport options:

```text
-beta <cj|0>         Conjugate-Jacobian or zero search-direction update
-itr <integer>       Maximum OT iterations; default 1000
-th <number>         OT residual threshold; default 1e-7
-ratio <number>      Maximum density ratio
-v <integer>         Verbosity level from 0 to 10; default 1
```

Input images must be square. Supported image formats depend on the CImg build and enabled image libraries; PNG is required by the current CMake configuration, and JPEG support is optional.

## Build from source

### Dependencies

The repository contains or references:

- [Eigen](https://eigen.tuxfamily.org/) as a git submodule at `extern/eigen`
- [CImg](http://cimg.eu/) at `extern/CImg`
- an embedded `surface_mesh` implementation under `otlib/surface_mesh`
- [Ceres Solver](http://ceres-solver.org/) for normal integration
- libpng for image IO
- optional SuiteSparse/Cholmod for faster sparse solves

Initialize the Eigen submodule before configuring:

```bash
git submodule update --init --recursive
```

The CMake configuration requires Ceres and PNG. Cholmod is optional; without it, the OT solver falls back to Eigen's `SimplicialLDLT` and can be significantly slower.

### Generic CMake build

```bash
git clone --recursive git@github.com:isotropo/fast_caustic_design.git
cd fast_caustic_design
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

Run:

```bash
./build/caustic_design \
  -res 128 \
  -focal_l 1.5 \
  -thickness 0.2 \
  -mesh_width 1 \
  -in_trg data/ring.png \
  -output build/ring.obj
```

### Windows with vcpkg

Install vcpkg and its dependencies:

```powershell
git clone https://github.com/microsoft/vcpkg.git C:\vcpkg
cd C:\vcpkg
.\bootstrap-vcpkg.bat
.\vcpkg.exe install ceres[core] --triplet x64-windows-static
.\vcpkg.exe install libpng --triplet x64-windows-static
```

Configure and build:

```powershell
cmake -S . -B build `
  -DCMAKE_TOOLCHAIN_FILE=C:\vcpkg\scripts\buildsystems\vcpkg.cmake `
  -DVCPKG_TARGET_TRIPLET=x64-windows-static `
  -DCMAKE_MSVC_RUNTIME_LIBRARY=MultiThreaded `
  -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

## How the implementation works

### 1. Density loading

`apps/common/generic_tasks.cpp` loads an image into an Eigen matrix or evaluates a procedural pattern. `apps/caustic_design.cpp` rotates the matrices to match the mesh coordinate convention and rescales them to `[0, 1]`.

### 2. Optimal transport

`otlib/otsolver_2dgrid.cpp` uses a regular `n × n` face grid and solves for a transport potential:

1. Construct a sparse pseudo-Laplacian on the face grid.
2. Factorize it with Cholmod or Eigen.
3. Compute vertex gradients of the current potential.
4. Measure each forward face area.
5. Compare those areas with the requested density.
6. Iterate using a line search and optional conjugate-Jacobian update.

`otlib/transport_map.cpp` stores corresponding origin and forward meshes. BVHs provide point-to-face lookup for forward and inverse interpolation.

The application solves separate maps for source and target densities when `-in_src` is supplied, then composes/interpolates those maps to move the lens parameter vertices.

### 3. Ray targets and inverse Snell law

The moved mesh vertices become XY destinations on a plane at `-focal_l`. The current application assumes:

- parallel incoming light `(0, 0, -1)`
- refractive index `1.55`
- transmissive, not reflective, caustics

`fresnelMapping()` computes a desired normal for each vertex.

### 4. Normal integration

`apps/normal_integration/normal_integration.cpp` builds a Ceres problem over the structured triangular mesh. Each vertex receives residuals for:

- matching its computed vertex normal to the desired normal
- preserving boundary/source positions
- Laplacian-based Z regularization

The application repeats this process ten times because changing the surface changes the incident geometry and therefore the desired normals.

### 5. OBJ export

`Mesh::save_solid_obj_source()` writes the curved surface, a flat offset surface, and side-wall triangles as one closed OBJ solid.

## Repository map

| Path | Responsibility |
| --- | --- |
| `apps/caustic_design.cpp` | CLI and end-to-end pipeline |
| `apps/common/` | image loading, procedural fields, parser, shared OT helpers |
| `apps/normal_integration/` | structured lens mesh and Ceres optimization |
| `otlib/otsolver_2dgrid.*` | grid-based OT solver |
| `otlib/transport_map.*` | forward/inverse mesh maps |
| `otlib/details/` | OT line search and nested-dissection ordering |
| `otlib/utils/` | rasterization, BVH, mesh utilities, timing |
| `otlib/surface_mesh/` | embedded mesh data structure |
| `extern/CImg/` | image implementation |
| `extern/eigen/` | Eigen submodule |
| `data/` | example images and sampling data |

The CMake target layout is:

```text
otlib       OT and mesh implementation
otapputils  image/parser/normal-integration utilities
caustic_design  final executable
```

## Known limitations and engineering findings

This section records the current prototype behavior, not promises about a production optical solver.

- **No automated test target exists.** Validation currently requires running the executable and inspecting the generated geometry or a simulated projection.
- **The Eigen submodule must be initialized.** A fresh checkout without `git submodule update --init --recursive` cannot use the expected Eigen headers.
- **Ceres is mandatory.** CMake declares it required because normal integration depends on it.
- **Cholmod is optional but important for performance.** The fallback sparse factorization is expected to be slower at high resolutions.
- **The transport direction needs explicit regression coverage.** The solver represents density through forward-mesh face areas, while the application composes forward and inverse maps in several places. A uniform target and a single-dot target should be used to verify coordinate direction before changing optical code.
- **The source and target matrices are normalized independently.** This makes the solver robust to image brightness ranges but discards absolute energy scaling.
- **Geometry and optics are hardcoded in the executable.** Point light sources, arbitrary incident directions, reflective caustics, generic domains, and configurable refractive indices are not exposed through the current CLI.
- **Degenerate geometry is not defended everywhere.** Normalization paths assume non-zero vectors; folded or degenerate surfaces can produce invalid values.
- **Normal integration is prototype-oriented.** It uses fixed residual weights, ten outer iterations, a fixed Ceres iteration limit, and a fixed thread count.
- **README examples must use `-mesh_width`.** The older `-width` spelling is not parsed by the current executable.

## Verification status

Repository inspection confirms the source layout, CMake target graph, CLI defaults, OT pipeline, normal-integration pipeline, and OBJ export path described above.

The following were not established by repository inspection alone:

- a successful local CMake configure
- a successful full build
- a successful end-to-end OBJ generation run
- optical accuracy against the example simulation images

## License

The core transport solver and caustic-design utility are provided under the [GNU General Public License v3](https://www.gnu.org/licenses/gpl-3.0.html). Some imported OT utility code is provided under the [Mozilla Public License 2.0](https://www.mozilla.org/en-US/MPL/2.0/); retain the applicable file headers when redistributing.

## References

[1] Georges Nader and Gael Guennebaud. _Instant Transport Maps on 2D Grids_. ACM Transactions on Graphics (Proceedings of SIGGRAPH Asia 2018). [[paper]](https://hal.inria.fr/hal-01884157) [[video]](https://www.youtube.com/watch?v=Ofz4-reJQRk)
