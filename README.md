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

The CMake configuration requires Ceres and PNG. Cholmod is optional; without it, the OT solver falls back to Eigen's `SimplicialLDLT` and can be significantly slower. The project requires C++17 and CMake 3.10 or newer.

### macOS with Homebrew

Install Xcode Command Line Tools and the required packages on either Intel or Apple Silicon:

```bash
xcode-select --install
brew install cmake ninja ceres-solver libpng suite-sparse
```

On current AppleClang/libc++ toolchains, the repository's original Eigen development snapshot can fail in sparse-matrix iterator code. Both architectures should use the stable Eigen 3.4.1 checkout:

```bash
git submodule update --init --recursive
git -C extern/eigen checkout 3.4.1
```

The second command changes only the local checkout inside the submodule; it does not update the Eigen revision recorded by this parent repository. Until the parent gitlink is moved to Eigen 3.4.1, fresh clones must repeat the checkout command after initializing submodules.

#### Apple Silicon

Build natively for arm64:

```bash
cmake -S . -B build-macos-arm64 -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build-macos-arm64 --parallel
```

The executable is `build-macos-arm64/caustic_design`. The x86 SSE control path is disabled automatically on Apple Silicon.

#### Intel macOS

Build natively for x86_64:

```bash
cmake -S . -B build-macos-x86_64 -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build-macos-x86_64 --parallel
```

The executable is `build-macos-x86_64/caustic_design`. The x86 SSE control path is enabled automatically on Intel macOS.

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

## Notes for coding agents and contributors

- Read the relevant source and CMake files before editing; keep changes narrow and preserve the Eigen and CImg submodules.
- Use a separate build directory such as `build-macos` or `build-agent` rather than changing the generator of an existing build directory.
- There is currently no automated test target. After code changes, run the narrowest relevant build or CLI smoke test and inspect generated output when applicable.
- A successful compilation does not establish optical correctness, fabrication suitability, or end-to-end OBJ quality. State those validations separately.
- On Apple Silicon, follow the macOS build instructions above. The stable Eigen 3.4.1 checkout may be required with current AppleClang/libc++.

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

Local macOS verification completed on Apple Silicon with:

- CMake 4.4.5
- Apple Clang 21
- C++17
- Homebrew Ceres 2.2.0, libpng, and SuiteSparse/Cholmod
- stable Eigen 3.4.1 checked out in `extern/eigen`

The project configured successfully with Ninja, built `caustic_design` successfully, and launched the executable to display its CLI usage. Configuration emits a non-fatal package-name warning from `cmake/FindCholmod.cmake`. No end-to-end OBJ generation or optical accuracy validation has been established.

## Research context and open-source ecosystem

### Position in the field
This snapshot reflects the open-source tools and papers reviewed in 2026; availability, APIs, and maintenance status can change.

This project is a specialized geometric-optics caustic designer, not a general optical-design package. Its distinctive choice is a two-stage solver:

1. use optimal transport to create an energy-aware 2D correspondence between source and target irradiance;
2. use inverse Snell law plus normal integration to recover a 3D refractive surface.

That remains a strong baseline for parallel or effectively collimated illumination and high-contrast image caustics. The current frontier is increasingly hybrid: global OT or visibility-based transport supplies a good large-scale assignment, while differentiable ray/flux rendering supplies local image losses, finite-source modeling, and fabrication constraints.

No single open-source project found in this review is a drop-in replacement that combines high-contrast caustic-specific OT, robust finite-source modeling, differentiable rendering, and manufacturing validation in one maintained package. The projects below are complementary rather than interchangeable.

### Main algorithm families

| Approach | Strengths | Trade-offs and relevance here |
| --- | --- | --- |
| **Poisson / continuous height-field integration** | Simple implementation, few dependencies, good teaching baseline | Smooth height fields and globally constrained mappings make high-contrast transitions and singular caustics difficult. See the predecessor [`poisson_caustic_design`](https://github.com/dylanmsu/poisson_caustic_design). |
| **Semi-discrete OT / power diagrams** | Mass conservation, globally coherent maps, discontinuities, black regions, and point/curve concentration | Power-diagram geometry and adaptive sampling are more complex. The 2014 EPFL method is the foundational high-contrast reference; this repository trades some generality for a faster regular-grid solver. |
| **Visibility diagrams and generalized transport** | Handles multiple reflector/refractor configurations, directional or finite-distance targets, and convexity/concavity constraints | More general geometry and visibility bookkeeping; not the implementation used here. See *Light in Power*. |
| **End-to-end differentiable ray tracing** | Optimizes the actual rendered distribution and can include arbitrary parameterizations and fabrication losses | Gradients can be noisy or memory-intensive, and optimization is local without a strong initialization. See *dO*, *End-to-end Surface Optimization for Light Control*, and *DiffRayFlow*. |
| **Finite-area or surface-source modeling** | Represents the multiple incident directions that blur a caustic under nearby LEDs or extended emitters | Requires a source model and flux-aware rendering; the current executable assumes one parallel incident direction. See *Computational Caustic Design for Surface Light Source*. |
| **Wave-optics / differentiable Fourier propagation** | Captures diffraction, interference, phase, coherence, and diffractive optical elements | It is not a replacement for this geometric caustic solver at large-scale refractive surfaces, but it is the correct validation or design layer when feature sizes approach the wavelength. |

### Open-source projects in and around computational caustics

The first subsection contains direct caustic implementations. The following subsections are adjacent infrastructure: they solve broader optical or rendering problems and are useful when extending, validating, or replacing one stage of this pipeline.

#### Direct computational-caustics implementations
- [EPFL Computational Caustics project](https://www.epfl.ch/labs/gcm/research-projects/computational-caustics/) — project overview, physical prototypes, and the foundational publication list. The [prototype gallery](https://www.epfl.ch/labs/gcm/research-projects/computational-caustics/caustics-prototypes/) is useful for understanding the intended fabricated output.

- [`dylanmsu/poisson_caustic_design`](https://github.com/dylanmsu/poisson_caustic_design) — MIT-licensed C++ predecessor. It implements the Poisson-based continuous-surface method, exports solid OBJ geometry, and is easier to build than this project. Its own README identifies `fast_caustic_design` as the faster, higher-contrast successor.
- [`isotropo/fast_caustic_design`](https://github.com/isotropo/fast_caustic_design) — this fork. The implementation is compact and useful for studying regular-grid OT, transport-map interpolation, inverse Snell law, and Ceres normal integration.
- [`Graysonnwu/Caustic-Design`](https://github.com/Graysonnwu/Caustic-Design) — an older GUI-oriented C++ project with separate OT and target-surface stages, CGAL power diagrams, SuiteSparse, and Ceres. It is useful for historical comparison, but its Qt4/CGAL-era build instructions and repository-scale dependencies make it a poor modern default. Check the repository before reusing code; no clear license was exposed in the repository metadata reviewed here.

#### Adjacent geometric and differentiable optics

- [`vccimaging/DiffOptics`](https://github.com/vccimaging/DiffOptics) — MIT-licensed PyTorch implementation of **dO**, with memory-efficient differentiable ray/surface intersections, adjoint backpropagation, and an included [`caustic_pyramid.py`](https://github.com/vccimaging/DiffOptics/blob/master/examples/caustic_pyramid.py) example. Strong starting point for replacing the fixed normal-integration loop with image-loss optimization.
- [`optiland/optiland`](https://github.com/optiland/optiland) — MIT-licensed Python optical-design platform with NumPy and PyTorch backends, freeform surfaces, analysis tools, and differentiable ray tracing. It is broader than caustics and its non-sequential features are still marked pre-release, but it is useful for material models, ray diagnostics, and comparative forward simulation.
- [`mitsuba-renderer/mitsuba3`](https://github.com/mitsuba-renderer/mitsuba3) — research renderer with scalar, spectral, polarized, CPU, GPU, and differentiable variants. Use it as a high-quality forward/inverse-rendering reference or validation backend, not as a ready-made prescribed-irradiance caustic optimizer. Its BSD-style license includes an additional enhancements clause; read the upstream `LICENSE` before embedding it.
- [`vccimaging/DeepLens`](https://github.com/vccimaging/DeepLens) — Apache-2.0 PyTorch simulator spanning geometric ray tracing, wave propagation, hybrid ray-wave models, and surrogate PSFs. It targets computational imaging and automated lens design rather than projected caustic artwork, but its modular differentiable models are relevant for extending this project.

#### Adjacent wave and Fourier optics

- [`MatthewFilipovich/torchoptics`](https://github.com/MatthewFilipovich/torchoptics) — MIT-licensed PyTorch library for differentiable Fourier optics, including scalar propagation, polarization, arbitrary spatial coherence, and trainable optical elements. Use it when diffraction or phase optimization matters; it does not solve this repository's geometric surface inverse problem.
- [HCIPy](https://github.com/ehpor/hcipy) — MIT-licensed Python framework for wavefront propagation, adaptive optics, coronagraphy, and high-contrast imaging. It is an analysis and propagation toolkit, not a refractive-caustic surface designer.
- [LightPipes for Python](https://github.com/opticspy/lightpipes) — BSD-3-Clause scalar wave-optics propagation package. Useful for an independent diffraction sanity check after exporting a surface, subject to the geometric-to-wave conversion required by the experiment.

### Guides, project pages, and documentation

- [Matt Ferraro's caustics engineering write-up](https://mattferraro.dev/posts/caustics-engineering) — an accessible implementation-oriented explanation of the Poisson-based approach.
- [Mitsuba 3 inverse-rendering tutorial](https://mitsuba.readthedocs.io/en/latest/src/inverse_rendering/gradient_based_opt.html) — a practical differentiable-rendering example and optimization guide.
- [Optiland documentation](https://www.optiland.org/docs/) — API, examples, validation, and differentiable ray-tracing workflows.
- [TorchOptics documentation](https://torchoptics.readthedocs.io/en/stable/) — installation, Fourier propagation, and differentiable optical-element examples.

### Practical decision guide

- **Reproduce the current high-contrast image workflow:** start with this repository and the Schwartzburg et al. paper; validate transport direction with a uniform target and a single-dot target before increasing resolution.
- **Learn the minimum viable algorithm:** start with `poisson_caustic_design`, then compare its Poisson integration against this project's OT map and Ceres integration.
- **Optimize against the rendered image directly:** use dO or a custom PyTorch renderer. Keep OT as initialization or a coarse global update instead of asking gradient descent to discover the correspondence from scratch.
- **Support nearby LEDs or other extended emitters:** model finite sources explicitly and use flux-conserving rendering. The 2026 surface-source paper is the most directly relevant recent reference found in this review; its paper provides the method, but no maintained public implementation was linked from the paper page.
- **Design mirrors, directional outputs, or finite-distance receivers:** study *Light in Power* and visibility-diagram methods rather than assuming the quadratic-cost planar map used here.
- **Account for diffraction or sub-wavelength structure:** use TorchOptics, LightPipes, or DeepLens for wave-aware simulation. Geometric Snell-law output alone cannot predict interference fringes.
- **Validate fabrication and robustness:** add a forward renderer, manufacturability penalties, mesh/normal diagnostics, and measured-vs-simulated irradiance comparisons. A visually plausible OBJ is not evidence that the physical caustic will match.

### Recommended reading order

1. [High-contrast Computational Caustic Design](https://doi.org/10.1145/2601097.2601200) — problem definition, semi-discrete OT, singularities, discontinuities, and 3D optimization.
2. [Poisson-Based Continuous Surface Generation for Goal-Based Caustics](http://www.cs.columbia.edu/~yonghao/tog14/yue-continuous-caustics-lens.pdf) — the simpler continuous/Poisson alternative and its limitations.
3. [Instant Transport Maps on 2D Grids](https://hal.inria.fr/hal-01884157) — the grid-based transport-map technique used as the foundation for this repository.
4. [Light in Power](https://doi.org/10.1145/3272127.3275056) — generalized visibility-diagram formulation for eight optical-component design problems.
5. [End-to-end Surface Optimization for Light Control](https://doi.org/10.1145/3732284) — hybrid face-based OT updates plus differentiable rendering and fabrication constraints.
6. [DiffRayFlow](https://doi.org/10.3390/photonics12121243) — discrete OT, differentiable ray tracing, finite-difference height fields, and adaptive multi-scale optimization.
7. [Computational Caustic Design for Surface Light Source](https://doi.org/10.1109/TVCG.2025.3633081) — finite-area source modeling with optimized point-source mixtures and flux rendering.
8. [dO / DiffOptics](https://doi.org/10.1109/TCI.2022.3212837) and [TorchOptics](https://arxiv.org/abs/2411.18591) — practical differentiable geometric and wave-optics building blocks.

### Implications for this codebase

The lowest-risk modernization path is hybrid rather than a rewrite:

1. retain the current OT solver as a global, energy-aware initializer;
2. add a deterministic forward caustic renderer and image/flux metrics;
3. expose incident-source geometry, refractive index, receiver pose, and material loss;
4. use differentiable local optimization for the surface after OT initialization;
5. add finite-source and multi-wavelength validation before claiming physical accuracy;
6. add fabrication constraints and measured irradiance regression tests.

This sequence preserves the current algorithm's strongest property—globally coherent transport—while addressing its main gaps: idealized illumination, hardcoded optics, weak forward validation, and fixed integration heuristics.

## Manufacturing and physical application considerations

The exported OBJ is design geometry, not a validated optical part. Manufacturing changes the surface shape, refractive index, roughness, scattering, reflectance, and alignment. Treat fabrication as part of the optical loop: measure a sample, update the model, and compare the measured projection with a forward simulation.

### First prototype: clear SLA resin

Clear SLA is a sensible first prototype route because it is fast and can reproduce complex freeform geometry. It is not automatically optical-grade. Layer stair-stepping, support scars, trapped or incompletely washed resin, haze, surface roughness, and post-cure dimensional changes can dominate the projected image.

- Print a small calibration coupon and a low-resolution lens before committing to a large or high-contrast design.
- Keep supports and their removal marks away from the optical faces where the process allows. Record print orientation, layer height, resin batch, wash procedure, and cure schedule.
- Wash, dry, and post-cure according to the resin manufacturer's process. The [Formlabs post-curing guide](https://formlabs-media.formlabs.com/rs/060-UIG-504/images/A-Guide-to-Post-Curing-Formlabs-Resins.pdf) documents why cure conditions affect final part properties.
- Do not assume that a resin's marketing name or visual transparency gives the refractive index needed by the solver. For example, [Formlabs' published data for Clear Resin V4](https://formlabs.com/global/support/Optical-properties-of-selected-Formlabs-SLA-resins/) lists an index of about 1.508 at 589 nm, while this prototype currently assumes `1.55`. Measure or obtain the value for the exact resin, wavelength, and cure state.
- Sanding, polishing, coating, or solvent treatment can improve transmission while changing the designed surface. Measure the resulting geometry rather than treating the post-processing step as optically neutral.
- Validate with a projected grid and the intended source/receiver arrangement. A clear-looking part can still produce haze, blur, or a shifted caustic.

### Manufacturing options

| Process | Useful first application | Main risks | Fit with this repository |
| --- | --- | --- | --- |
| **Clear SLA** | Fast geometry and projection prototypes | Layer texture, supports, haze, cure/shrinkage, resin-dependent index | Good for qualitative validation after calibration; not proof of optical accuracy |
| **CNC milling plus polishing** | Durable plastic or metal freeform surfaces | Tool-radius and toolpath limits, scallops, access, polishing-induced shape error | Requires manufacturing-aware offsets, surface metrology, and forward optical validation |
| **Laser etching or ablation** | Planar image marks, textures, or controlled scattering on suitable materials | Heat-affected zones, roughness, limited depth control, diffuse rather than specular output | Not a drop-in replacement for the current transmissive lens geometry |
| **Machined and polished metal mirror** | Reflective caustics or shaped specular projections | Reflective rather than transmissive physics, BRDF/roughness, alignment, self-occlusion | Requires a reflection-specific solver or optimization path |

CNC is most useful when the optical surface can be reached by the cutter and the remaining tool marks are either acceptable or removed by a controlled finishing process. Laser processing is often better treated as patterning or roughness control than as a way to reproduce the current freeform refractive surface.

### Reflective image projections

The current executable designs a transmissive refractive lens under parallel incident light and a fixed refractive index. A metal projection surface cannot be enabled by changing the material label: the mapping must use the reflection law, source direction, receiver pose, visibility and self-occlusion, and a model of mirror roughness or the bidirectional reflectance distribution. The [Light in Power](https://doi.org/10.1145/3272127.3275056) formulation is a relevant starting point for generalized reflective and refractive caustics.

For a reflective branch, begin with a polished planar or low-curvature metal sample and a controlled collimated source. Compare the measured spot or image against a ray-traced forward model before adding texture, diffuse scattering, finite sources, or complex multi-bounce geometry.

### Recommended fabrication path

1. Characterize one clear resin with calibration geometry, measured dimensions, cure state, and refractive index.
2. Add the actual material index, source geometry, receiver pose, and measured surface finish to the forward model.
3. Compare low-resolution predicted and measured irradiance before increasing OT or mesh resolution.
4. Add manufacturing penalties for minimum feature size, slope, curvature, support access, and post-processing allowance.
5. Treat CNC, laser-etched, and reflective-metal workflows as separate calibrated process branches rather than assuming the SLA model transfers unchanged.

These steps are future engineering guidance; the current repository does not implement resin calibration, manufacturing compensation, reflective caustic design, or measured-image optimization.

## License

The core transport solver and caustic-design utility are provided under the [GNU General Public License v3](https://www.gnu.org/licenses/gpl-3.0.html). Some imported OT utility code is provided under the [Mozilla Public License 2.0](https://www.mozilla.org/en-US/MPL/2.0/); retain the applicable file headers when redistributing.

## References

[1] Georges Nader and Gael Guennebaud. _Instant Transport Maps on 2D Grids_. ACM Transactions on Graphics (Proceedings of SIGGRAPH Asia 2018). [[paper]](https://hal.inria.fr/hal-01884157) [[video]](https://www.youtube.com/watch?v=Ofz4-reJQRk)
[2] Yuliy Schwartzburg, Romain Testuz, Andrea Tagliasacchi, and Mark Pauly. _High-contrast Computational Caustic Design_. ACM Transactions on Graphics, 2014. [[DOI]](https://doi.org/10.1145/2601097.2601200) [[EPFL record]](https://infoscience.epfl.ch/entities/publication/d13e8a01-c1e9-4e8e-ae52-f5cad3ada804) [[open PDF]](https://theialab.ca/pubs/schwartzburg2014caustics.pdf)

[3] Yonghao Yue, Kei Iwasaki, Bing-Yu Chen, Yoshinori Dobashi, and Tomoyuki Nishita. _Poisson-Based Continuous Surface Generation for Goal-Based Caustics_. ACM Transactions on Graphics, 2014. [[open PDF]](http://www.cs.columbia.edu/~yonghao/tog14/yue-continuous-caustics-lens.pdf) [[code derived from this method]](https://github.com/dylanmsu/poisson_caustic_design)

[4] Jocelyn Meyron, Quentin Mérigot, and Boris Thibert. _Light in Power: A General and Parameter-free Algorithm for Caustic Design_. ACM Transactions on Graphics, 2018. [[DOI]](https://doi.org/10.1145/3272127.3275056) [[arXiv]](https://arxiv.org/abs/1708.04820)

[5] Yuou Sun, Bailin Deng, and Juyong Zhang. _End-to-end Surface Optimization for Light Control_. ACM Transactions on Graphics, 2025. [[DOI]](https://doi.org/10.1145/3732284)

[6] Liang Wang, Jun Chang, Yunan Wu, Ning Ma, and Yanhong Xie. _DiffRayFlow: A Differentiable Freeform Optical Design Engine Based on Discrete Optimal Transport_. Photonics, 2025. [[DOI]](https://doi.org/10.3390/photonics12121243) [[open article]](https://www.mdpi.com/2304-6732/12/12/1243)

[7] Sizhuo Zhou, Yuou Sun, Bailin Deng, and Juyong Zhang. _Computational Caustic Design for Surface Light Source_. IEEE Transactions on Visualization and Computer Graphics, 2026. [[DOI]](https://doi.org/10.1109/TVCG.2025.3633081) [[arXiv]](https://arxiv.org/abs/2511.09361)

[8] Congli Wang, Ni Chen, and Wolfgang Heidrich. _dO: A differentiable engine for Deep Lens design of computational imaging systems_. IEEE Transactions on Computational Imaging, 2022. [[DOI]](https://doi.org/10.1109/TCI.2022.3212837) [[code]](https://github.com/vccimaging/DiffOptics)

[9] Matthew J. Filipovich and A. I. Lvovsky. _TorchOptics: An open-source Python library for differentiable Fourier optics simulations_. Computer Physics Communications. [[arXiv]](https://arxiv.org/abs/2411.18591) [[code]](https://github.com/MatthewFilipovich/torchoptics)

[10] Formlabs. _Optical properties of selected Formlabs SLA resins_. [[documentation]](https://formlabs.com/global/support/Optical-properties-of-selected-Formlabs-SLA-resins/)

[11] Formlabs. _A Guide to Post-Curing Formlabs Resins_. [[guide]](https://formlabs-media.formlabs.com/rs/060-UIG-504/images/A-Guide-to-Post-Curing-Formlabs-Resins.pdf)
