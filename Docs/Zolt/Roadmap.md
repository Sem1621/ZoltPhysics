# Zolt Roadmap

The plan for porting Jolt Physics (~91k lines of C++ in scope) to Zig 0.16. Phases follow the
`#include` dependency graph, so every phase can be compiled and tested on its own. Per-file status
lives in [Progress.md](Progress.md) (generated); `python3 tools/port_status.py --next` lists the
files whose dependencies are already ported.

## Strategy

- **Bottom-up, file by file.** Port a header together with its `.inl`/`.cpp` and its unit tests,
  then move up the dependency graph. Never port a file before its dependencies (stub them if a
  cycle forces it, and mark the stub `//! Status: stub`).
- **Faithful first, idiomatic second.** Same algorithms and FP operation order as Jolt
  (see [PortingGuide.md](PortingGuide.md)). Optimizations and API redesigns come after the
  port reproduces Jolt bit for bit, never during.
- **Tests are the spec.** Each phase ports the matching `UnitTests/` files. A file is
  `complete` only when its tests pass in single and double precision.
- **Parity with the C++ library at every step.** `zig build parity` compiles `Jolt/` with Zig's
  C++ compiler and compares Zolt with it bit for bit (`ZoltParity/`). Each phase extends it: math
  functions, then geometry (GJK/EPA results), collision queries, and finally full simulation steps
  (state hash per step), so a divergence is caught where it is introduced instead of in the final
  determinism hashes.
- **Determinism is the acceptance test.** Jolt's CI publishes the hashes that a
  `CROSS_PLATFORM_DETERMINISTIC` build produces for 5 PerformanceTest scenes
  (`.github/workflows/determinism_check.yml`). Reproducing them proves the port is exact:

  | Scene            | Single precision       | Double precision       | Needs                                      |
  |------------------|------------------------|------------------------|--------------------------------------------|
  | Pyramid          | `0x74d0118836ac0892`   | `0xf07f04597a102a82`   | BoxShape, core simulation                  |
  | HighSpeed        | `0x58d8d892536f4021`   | `0x183f48cb94739ce`    | + Sphere/Capsule, StaticCompound, LinearCast, Mt19937 |
  | ConvexVsMesh     | `0x918f27cacae9752b`   | `0x3729e7890b93a289`   | + MeshShape, convex shapes                 |
  | CharacterVirtual | `0xc1d4e05b164b1221`   | `0xa0b16727aa16fdb0`   | + CharacterVirtual                         |
  | Ragdoll          | `0x3be6ea76c07a2ac8`   | `0x8dd6bc501859a228`   | + Skeleton, Ragdoll, constraints, ObjectStream loading of `Assets/` |

  The hash is FNV-1a (`HashBytes`) over each body's position (3 `Real`s) and rotation (`Quat`)
  in body ID order, plus the scene's own `UpdateHash`, see `PerformanceTest/PerformanceTest.cpp`.
  The scenes run with the `-q=LinearCast` (or `-q=Discrete` for CharacterVirtual) motion quality.
- **Parallel work.** Independent subtrees (e.g. shapes vs. constraints) can be ported in parallel
  in separate git worktrees (one branch per worker, based on the current port branch). The
  registry files (`Zolt/zolt.zig`, `ZoltTests/unit_tests.zig`, `ZoltParity/parity.zig`,
  `ZoltParity/reference_sources.zig`) are the only shared files; git
  merges them with the `union` driver (`.gitattributes`), after which `python3 tools/tidy_registry.py`
  removes duplicates and restores the sort order. Workers must never "fix" shared code they don't
  own; they report the problem instead.

## Phases

### Phase 0: Infrastructure ✅
`build.zig` (options `double_precision`, `object_layer_bits`), module layout, porting guide,
`tools/strip_isa.py`, `tools/port_status.py`, `tools/tidy_registry.py`, `tools/install_zig.sh`,
CI, SessionStart hook, and the parity harness (`zig build parity`, `ZoltParity/`).

### Phase 1: Math (`Jolt/Math`, `UnitTests/Math`) ✅
Vec3, Vec4, UVec4, Float2/3/4, Swizzle, Math, Trigonometry, Quat, Mat44, DVec3, Double3, DMat44,
Real, BVec16, HalfFloat, Vector, Matrix, DynMatrix, GaussianElimination, EigenValueSymmetric,
FindRoot. Plus `Core/HashCombine` and `Core/Mt19937` (std::mt19937 replacement).
**Milestone M1:** all of `UnitTests/Math` passes in both precisions. ✅ Reached: every Math
function also has parity tests against the C++ library (bit exact, both precisions).

### Phase 2: Core (`Jolt/Core`, `UnitTests/Core`) ✅
HashCombine, Mt19937, QuickSort, InsertionSort, BinaryHeap, StaticArray, Reference, Color, Atomics,
Prefetch, plus five groups ported in parallel:
- Containers: HashTable, UnorderedMap, UnorderedSet, ObjectToIDMap (Jolt's own, for deterministic
  iteration order; parity tests compare bucket indices and iteration order with the C++).
- Concurrency: Mutex/SharedMutex, MutexArray, Semaphore, FixedSizeFreeList, LockFreeHashMap
  (parity tests compare free list indices, hash map handles and iteration order).
- Job system: JobSystem, JobSystemWithBarrier, JobSystemThreadPool, JobSystemSingleThreaded
  (std.Thread + std.Io primitives, see the guide's Threading section).
- Memory: TempAllocator (TempAllocatorImpl, TempAllocatorMalloc, TempAllocatorImplWithMallocFallback),
  STLTempAllocator, STLLocalAllocator (as `std.mem.Allocator` adapters), ByteBuffer, StridedPtr.
- Misc: StringTools, TickCounter, FPControlWord, FPFlushDenormals, StreamIn/StreamOut/StreamWrapper
  (over std.Io.Reader/Writer), LinearCurve, ConfigurationString.
Partial: `Core.zig` (only what ported code needs). Deferred: Profiler (developer tooling, compiled out in
the Distribution configuration). RTTI, Factory, StreamUtils and the ObjectStream declarations of LinearCurve
came with Phase 8.
**Milestone M2:** `UnitTests/Core` passes, including JobSystemTest. ✅ Reached: all of `UnitTests/Core`
passes in both precisions. Parity tests against the C++ library cover the sorts, BinaryHeap, the hashes,
Mt19937, the hash containers, FixedSizeFreeList, LockFreeHashMap, MutexArray, Semaphore, the streams,
LinearCurve and StringTools (TempAllocator offsets are tested against values derived from the C++).

Notes for later phases:
- `LockFreeHashMap` stores `KeyValue` as an extern struct (the value must be the last field, followed by
  the extra bytes, and handles are byte offsets as in Jolt), so its key and value types must be extern
  compatible: `BodyPair`, `SubShapeIDPair` and the cached manifold types of the ContactConstraintManager
  have to be `extern struct`s.
- Out of memory is `error.OutOfMemory` where Jolt aborts or does not check (`TempAllocator.allocate`,
  `FixedSizeFreeList.constructObject`, `JobSystem.createJob`), so physics code that uses them returns an
  error union.

### Phase 3: Geometry (`Jolt/Geometry`, `Jolt/AABBTree`, `Jolt/TriangleSplitter`) ✅
Five groups, in dependency order:
- Primitives: Triangle, IndexedTriangle, Plane, AABox, Sphere, OrientedBox, AABox4, ClipPoly,
  MortonCode, Indexify, Ellipse.
- Queries: ClosestPoint, RayAABox, RayTriangle, RaySphere, RayCylinder, RayCapsule, ConvexSupport,
  ConvexHullBuilder2D.
- GJK / EPA: GJKClosestPoint, EPAConvexHullBuilder, EPAPenetrationDepth.
- ConvexHullBuilder.
- AABB tree: TriangleSplitter (+ Binning, Mean), AABBTreeBuilder, AABBTreeToBuffer,
  NodeCodecQuadTreeHalfFloat, TriangleCodecIndexed8BitPackSOA4Flags (used by MeshShape).
**Milestone M3:** `UnitTests/Geometry` passes. ✅ Reached, except the four `TestGJKRay*Shape` cases of
`GJKTests`, which needed the convex shapes. Phase 9 ported them (group F0). Every Geometry function has parity
tests against the C++ library (bit exact, both precisions), including GJK/EPA results on separated,
touching and penetrating pairs, the complete face lists of the 3D hull builder and the AABB tree buffers
byte for byte.

Notes for later phases:
- `SortReverseAndStore` / `CountAndSortTrues` (`Physics/Collision/SortReverseAndStore.h`) have private
  copies in the AABB tree tests; replace them with the real port in Phase 4.
- Jolt asserts on some degenerate inputs that its release build tolerates (EPA near-zero vectors,
  near-degenerate hulls, empty meshes). Zolt panics on them with asserts enabled, like an assert-enabled
  Jolt build, and matches Jolt's release behavior in ReleaseFast (guide section 7). The hull builder no longer
  does: every build mode gives a hull or an error ("Degenerate input" below).

### Phase 4: Collision (`Jolt/Physics/Collision`) ✅
Architecture: [CollisionArchitecture.md](CollisionArchitecture.md) (decided by three competing compiled
prototypes, two judges and a synthesis). Port order:
1. Foundation F1: `Core/Virtual.zig`, `Core/PlacementBuffer.zig`, `Core/Result.zig`, BodyID,
   MassProperties, a `Body` stub, PhysicsSettings, ObjectLayer, BroadPhaseLayer, the mode enums,
   SubShapeID(Pair), RayCast, AABoxCast, CastResult, CollidePointResult, CollideShape, ShapeCast,
   SortReverseAndStore, CollisionCollector(Impl), ShapeFilter, SimShapeFilter, PhysicsMaterial(Simple).
2. Foundation F2: Shape (+ ShapeSettings, ShapeFunctions), ConvexShape, DecoratedShape, CompoundShape,
   CompoundShapeVisitors, ScaleHelpers, GetTrianglesContext, CollisionDispatch, TransformedShape,
   RegisterTypes with a stub for every shape.
3. Wave A (parallel): the convex shapes (Sphere, Box, Capsule, TaperedCapsule, Cylinder,
   TaperedCylinder, ConvexHull + PolyhedronSubmergedVolumeCalculator, Plane, Empty), the decorated
   shapes (Scaled, RotatedTranslated, OffsetCenterOfMass), the triangle algorithms (ActiveEdges,
   ManifoldBetweenTwoFaces, Collide/Cast Convex/Sphere VsTriangles, CollideShapeVsShapePerLeaf,
   InternalEdgeRemovingCollector), filters and groups (GroupFilter(Table), CollisionGroup,
   ObjectLayerPairFilter*, BroadPhaseLayerInterface*, ObjectVsBroadPhaseLayerFilter*) and the
   ContactListener types.
4. Wave B: TriangleShape, StaticCompoundShape, MutableCompoundShape, MeshShape, HeightFieldShape.
The broad phase, NarrowPhaseQuery and EstimateCollisionResponse need `BodyManager` and move to Phase 5.
Most `UnitTests/Physics` files mix pure shape cases with cases that need `PhysicsTestContext`
(a `PhysicsSystem`): Phase 4 ports the pure cases and marks the files partial; parity tests against the
C++ library carry most of the verification.
**Milestone M4:** ✅ reached. Every shape and collision algorithm is ported and reviewed; besides the
per-shape parity tests, `ZoltParity/Physics/PairwiseParity.zig` sweeps every ordered pair of 61 catalogue
shapes (all shape types, decorators, nested compounds, meshes, height fields) through collide, cast,
ray and point queries bit exact in both precisions and in Debug / ReleaseFast. The PhysicsTestContext
parts of the shared test files are listed in their `//! Missing:` headers for Phase 5. Definition:
every collision function has bit exact parity tests, and the shape-only cases of
`ShapeTests`, `RayShapeTests`, `CollideShapeTests`, `CastShapeTests`, `ConvexVsTrianglesTest`,
`CollidePointTests`, `SubShapeIDTest`, `CollisionGroupTests`, `ObjectLayerPairFilter*Tests`,
`HeightFieldShapeTests`, `MutableCompoundShapeTests`, `OffsetCenterOfMassShapeTests`,
`TaperedCylinderShapeTests`, `TransformedShapeTests`, `ShapeFilterTests` and `ActiveEdgesTests` pass.

### Phase 5: Bodies and simulation (`Jolt/Physics`, `Jolt/Physics/Body`, `Jolt/Physics/Constraints` core) ✅
Architecture and port order: [SimulationArchitecture.md](SimulationArchitecture.md) (decided by three
competing compiled prototypes, a judge and a synthesis).
BroadPhase, BroadPhaseQuery, QuadTree, BroadPhaseQuadTree, BroadPhaseBruteForce, NarrowPhaseQuery,
EstimateCollisionResponse, SimShapeFilterWrapper (moved from Phase 4), then the remaining
`PhysicsTestContext` cases of the Phase 4 test files.
MotionType, MotionQuality, AllowedDOFs, BodyID, MassProperties, MotionProperties, Body,
BodyCreationSettings, BodyManager, BodyLock*, BodyInterface, BodyFilter, PhysicsSettings,
ContactConstraintManager, ConstraintPart/*, CalculateSolverSteps, ConstraintManager, IslandBuilder,
LargeIslandSplitter, PhysicsUpdateContext, PhysicsSystem, StateRecorder(Impl), PhysicsScene.
**Milestone M5:** a Zig port of `HelloWorld/HelloWorld.cpp` runs and prints the same positions
and velocities as the C++ version (step by step, bit for bit). ✅ Reached:
- `zig build hello-world-check` (part of `zig build parity`) runs both programs and finds their stdout
  byte identical in both precisions.
- HelloWorldParity compares the state bits after every step.

**Milestone M6:** a Zig port of `PerformanceTest` (`ZoltPerformanceTest/`) reproduces the
**Pyramid** hashes in single and double precision, single and multithreaded. ✅ Reached and
exceeded:
- The Pyramid, **ConvexVsMesh** and **HighSpeed** hashes of `determinism_check.yml` all match, in both
  precisions, with `-t=max`, `-t=1` and `-t=2`. No library fix was needed. Zolt's CI checks them.
- Every Phase 5 file is ported, apart from the soft body parts, which Phase 9 ported.
- The simulation parity compares Zolt with the C++ PhysicsSystem after every update over about 120
  scenes (gravity, contacts, CCD, the ported unit test cases, HelloWorld, the PerformanceTest scenes).
  It runs in a thread matrix and with failure sweeps.
- The PhysicsTests, PhysicsDeterminismTests, ContactListenerTests, SensorTests, BroadPhaseTests,
  MotionQualityLinearCastTests and PhysicsStepListenerTests suites, and the simulating cases of the
  Phase 4 test files, are ported. Only the cases that need concrete constraint types are left.
- Design and settled decisions: [SimulationArchitecture.md](SimulationArchitecture.md).

### Phase 6: Constraints (`Jolt/Physics/Constraints`) ✅
Fixed, Point, Distance, Hinge, Slider, Cone, SwingTwist, SixDOF, Path (+ PathConstraintPath,
Hermite), Gear, RackAndPinion, Pulley. MotorSettings, SpringSettings, every ConstraintPart and
CalculateSolverSteps were ported in Phase 5. The concrete classes declare `overrides` (D8). Their
settings types went into a comptime `constraint_settings_types` list; Phase 8 replaced it with
`RegisterTypes.factory`.
**Milestone M7:** the constraint unit tests and the constraint cases of PhysicsTests pass. The
simulation parity scene `constraints_chain`, and the constraint part of the PhysicsScene parity, run
bit exact. (The HighSpeed and ConvexVsMesh hashes already match since M6.) ✅ Reached and exceeded:
- All 14 files of the phase are ported; `Jolt/Physics/Constraints` is complete. The parity found no
  numeric bug in the ported classes. The reviews found one safety bug: PhysicsScene unwrapped the
  null settings of a PathConstraint.
- The constraint unit tests of `UnitTests/Physics` are ported (Distance, Hinge, Path, SixDOF, Slider),
  and so are the constraint cases of PhysicsTests (TestPhysicsConstraintUserData) and
  PhysicsDeterminismTests (TestGridOfBoxesConstrained). Zolt adds simulation tests for the seven
  classes without a Jolt test file, and ConstraintManagerTests.
- ConstraintsParity compares every class with the C++ library after every call: creation between
  bodies of every supported motion type, every setter, the solver calls, the state and the settings
  binary state.
- The simulation parity runs about 100 constraint scenes bit exact in its thread matrix with the
  D12 failure sweeps: every class, its limits, springs and motors, mixed islands with contacts,
  LargeIslandSplitter islands, sleeping and waking, cross save / restore. The PhysicsScene parity
  creates random constraints of every class but Path (Jolt's PathConstraint cannot return its
  settings).
- Settled points, the Jolt bugs that are reproduced on purpose and the degenerate cases that the
  harnesses avoid: [SimulationArchitecture.md](SimulationArchitecture.md), section 9.

### Phase 7: Character, Skeleton, Ragdoll, Vehicles ✅
Character, CharacterVirtual, CharacterBase, Skeleton, SkeletalAnimation, SkeletonMapper,
SkeletonPose, Ragdoll, Vehicle* (wheeled, tracked, motorcycle).
Design, groups and harness plan: [CharacterVehicleArchitecture.md](CharacterVehicleArchitecture.md).
**Milestone M8:** **CharacterVirtual** hash matches. ✅ Reached and exceeded:
- All 21 files of the phase are ported: `Jolt/Skeleton` (4 files), `Jolt/Physics/Character` (4),
  `Jolt/Physics/Ragdoll` (1) and `Jolt/Physics/Vehicle` (12) are complete.
- ZoltPerformanceTest runs PerformanceTest's CharacterVirtual scene. With `-q=Discrete` it gives Jolt's hashes
  `0xc1d4e05b164b1221` (single precision) and `0xa0b16727aa16fdb0` (double precision), with `-t=max`, `-t=1` and
  `-t=2`. Zolt's CI checks them.
- CharacterVirtualTests and WheeledVehicleTests are ported, with LoggingCharacterContactListener. Jolt has no unit
  tests for the other classes. Zolt adds inline tests for every class, with allocation failure sweeps.
- SkeletonParity, CharacterBaseParity, RagdollParity and VehiclePartsParity compare the pure functions with the C++
  library bit for bit: animation sampling, poses and skeleton mapping; the character base; the ragdoll settings with
  Stabilize, the constraint priorities and the collision filtering; the engine, transmission, differentials, track
  syncing and the binary state of every settings class.
- The simulation parity runs 62 scenes with characters, character virtuals, ragdolls and wheeled, tracked and
  motorcycle vehicles. They run bit exact in the thread matrix, all but three with the D12 sweeps, and hit no Jolt
  assert (`-Dreference_asserts=true`). After every update the parity also compares each object's state (its SaveState
  bytes and getters) and the character listener records in call order. `perf_character_virtual` compares the first 100
  updates of the M8 scene.
- The reviews found no result difference from Jolt in library code. They found crashes on input that Jolt accepts (a
  ragdoll joint that is its own parent, SkeletonMapper chains of 1 or 2 joints, a wheeled vehicle with many
  differentials), no way to change the number of differentials, coverage gaps and wrong docs. Each was fixed or
  documented before the merges. A last audit of the merged phase against the Jolt headers found no missing API. It
  found one more Zolt-only bug (`createRagdoll` read its settings after releasing them when out of bodies) and doc
  errors, which are fixed.
- The Ragdoll hash stayed M9: PerformanceTest's RagdollScene loads `Assets/Human.tof` through ObjectStream (Phase 8).
  The Ragdoll class itself is complete and compared.
- Settled points, the Jolt bugs that are reproduced on purpose and the harness rules:
  [CharacterVehicleArchitecture.md](CharacterVehicleArchitecture.md), section 6.

### Phase 8: ObjectStream and serialization (`Jolt/ObjectStream`) ✅
RTTI, Factory, StreamUtils, SerializableObject, ObjectStreamIn/Out (text and binary), TypeDeclarations and
the serializable declarations of every class outside SoftBody and Hair. Each class declares its stream schema
next to its fields, with Jolt's names, order and aliases (SerializationArchitecture S5). Reflection over all
fields was rejected (its section 9). The file formats are Jolt's, so `Assets/*.tof` / `*.bof` load.
Design, groups and harness plan: [SerializationArchitecture.md](SerializationArchitecture.md).
**Milestone M9:** **Ragdoll** hash matches → all 5 determinism hashes match. The port is exact. ✅ Reached:
- The 14 Zig files of `Zolt/ObjectStream` (one per Jolt header), RTTI, Factory and StreamUtils are complete, and so
  is the port of ObjectStreamTest. All 81 serializable classes outside SoftBody and Hair are declared, in 64 Zig
  files, and RegisterTypes has Jolt's Factory (`RegisterTypes.factory`). Every restore by RTTI hash goes through it.
- ZoltPerformanceTest runs PerformanceTest's Ragdoll scene, which loads `Assets/Human.tof`,
  `Assets/Human/dead_pose1.tof` and `Assets/terrain2.bof` through ObjectStreamIn. With `-q=LinearCast` it gives
  Jolt's hashes `0x3be6ea76c07a2ac8` (single precision) and `0x8dd6bc501859a228` (double precision), with
  `-t=max`, `-t=1` and `-t=2`. Zolt's CI checks them. First it runs the C++ PerformanceTest of the parity reference
  (`zig build jolt-performance-test`), which must give the same hashes.
- All 5 determinism hashes of `determinism_check.yml` now match, in both precisions and with 1, 2 and all
  threads.
- The parity layers P1 to P10 compare Zolt with the C++ library built with `JPH_OBJECT_STREAM`, in both
  precisions: the schema of every class and the IsKindOf matrix, the defaults, random streams, old schemas,
  truncated streams, more than 10^5 number words, the three assets, the object of ObjectStreamTest, the
  existing binary state parity, and `perf_ragdoll` (the loaded Ragdoll scene and its first updates in a thread
  matrix).
- The Zolt-only sweeps Z1 to Z4 write and read every creatable class, fail allocations, read truncated streams
  and mutate them: no leak, no crash. Zolt-only tests pin Zolt's defined behavior where Jolt is undefined (D1
  to D17).
- During the groups, the parity found one result difference in library code: the number parser accepted words
  just below the smallest normal number, which glibc rejects (P6). The fix came with the F3 merge. The reviews
  found a stack overflow on a class that contains itself, stream values that reach undefined behavior (the
  constraint step overrides), a C++ harness that ran without its allocation hooks, and doc errors. Each was fixed
  before its group merged. G2's allocation failure tests found a double free when a writer fails. It was fixed
  with a test after G2 merged.
- A last audit of the merged phase against the Jolt sources confirmed 37 findings. Among them were Jolt
  behaviors on input that no generator produces (class names with a NUL, a second write on one stream, string
  lengths of 4 GB or more), a class that uses its parent's RTTI written from the wrong address, abstract classes
  that could not be destroyed, a main object of a derived class freed with the wrong size (D17), missing compile
  checks, and a harness and a CI check that let a pending class pass. Each was fixed or documented.
- Phase 9 boundary: the SoftBody and Hair schemas (SoftBodyCreationSettings, SoftBodySharedSettings with its 11
  nested classes, the 10 Hair classes) and `PhysicsScene.mSoftBodies` came with Phase 9. Until then a scene stream
  with soft bodies failed to read.
- Settled points, the Jolt bugs that are reproduced on purpose and the harness rules:
  [SerializationArchitecture.md](SerializationArchitecture.md), sections 11 and 12.

### Phase 9: Remaining features ✅
SoftBody (with its ObjectStream schemas and `PhysicsScene.mSoftBodies`), the compute interfaces and the CPU compute
backend with the shaders as Zig (`Jolt/Compute`, `Jolt/Compute/CPU`, `Jolt/Shaders`), Hair (CPU path, with its
schemas), the debug renderer (`Jolt/Renderer` and the `JPH_DEBUG_RENDERER` code, behind `-Ddebug_renderer`),
recoverable asserts with `ExpectAssert`, and the remaining unit tests (all of `UnitTests/` ported).
Design, decisions (R1 to R22), groups and harness plan: [RemainingFeaturesArchitecture.md](RemainingFeaturesArchitecture.md).
**Milestone M10:** 100% of `UnitTests/` ported and passing (`port_status.py --check-m10`), in Debug, ReleaseSafe,
ReleaseFast, double precision, `-Duse_llvm=false` and `-Ddebug_renderer=true`. ✅ Reached:
- Every file of the phase is complete:
  - SoftBody: the 12 files of `Jolt/Physics/SoftBody` (8 Zig files), the soft body parts of Body, BodyManager,
    BodyInterface, PhysicsSystem (the four soft body jobs, the CCD response against a soft body face) and
    PhysicsScene, the 13 soft body schemas and `PhysicsScene.mSoftBodies`;
  - the compute interfaces and the CPU backend (`Zolt/Compute`, `Zolt/Compute/CPU`) with the HLSL emulation;
  - the 17 shaders of `Jolt/Shaders` as Zig, with their shared headers and wrappers (`Zolt/Shaders`);
  - Hair on the CPU backend with its 10 schemas, `LibM.expf` and `powf`, and libc++'s `std::shuffle`;
  - the debug renderer (`Zolt/Renderer`: the interface with every helper, the recorder, DebugRendererSimple and the
    playback) and every draw site of the 103 Jolt files with `JPH_DEBUG_RENDERER`. The draw code exists only with
    `-Ddebug_renderer=true`. Without it every hook is `void`, so drawing cannot change a result;
  - recoverable asserts with `ExpectAssert` (R8): the asserts that tests expect let the code continue on Jolt's release
    path, so these tests run in every build;
  - the remaining unit tests: the four ray cases of GJKTests, ComputeTests, SoftBodyTests with
    LoggingSoftBodyContactListener, and the `ExpectAssert` part of TestOutOfContactConstraints.
- Every one of the 590 `TEST_CASE`s of `UnitTests/` has a Zig test of the same name, except the three GPU cases of
  ComputeTests. `port_status.py --check` fails on an M10 gap and on any `TODO(debug_renderer)`. CI runs the tests in
  every M10 configuration.
- The parity layers compare Zolt with the C++ library built with `JPH_USE_CPU_COMPUTE`, in both precisions and in both
  renderer configurations (the second reference has `JPH_DEBUG_RENDERER`):
  - the soft body settings, the SoftBodyShape queries in the pairwise sweep, and the soft body update without a
    PhysicsSystem;
  - 23 soft body scenes in the simulation parity (310 scenes in all), bit exact in the thread matrix with the D12
    sweeps;
  - every shader, dispatch by dispatch on random buffers, against Jolt's CPU backend;
  - `expf` and `powf`, the shuffle, the hair settings, and the hair scenes, which compare every compute and read back
    buffer after every update;
  - the call log of every draw: the helpers, shapes, constraints, bodies, characters, vehicles, skeletons, soft bodies
    and hair; the recorder's `.jor` bytes; drawn scenes, whose state must equal the state without drawing;
  - the release only tests and scenes, which follow Jolt's release build on inputs that Jolt asserts on. Only an
    asserting reference (`-Dreference_asserts=true`) counts Jolt's asserts, and no CI row builds one: it is a manual
    run. Then each case must hit as many asserts on both sides. Without it, a release only test checks (in Debug and
    ReleaseSafe) that its cases hit Zolt's asserts, and a release only scene checks that each run hits at least one.
- The debug renderer changes no result. With `-Ddebug_renderer=true` ZoltPerformanceTest gives the same 5 hashes, also
  while it records every frame (`-r`). `zig build debug-renderer-check` finds its `.jor` bytes equal to those of the C++
  PerformanceTest for the 5 scenes. Zolt's CI checks both, in both precisions.
- The parity and the reviews found Jolt bugs and undefined behavior:
  - the pulley solver reads uninitialized memory: IndependentAxisConstraintPart with a static body (UB22). Zolt starts
    those members at zero, which is Jolt's result on zero-filled memory;
  - `uint3(float3)` of NaN or of a value outside the `uint32` range depends on clang's vectorization at the call site
    (UB11). Zolt uses the scalar conversion for every component;
  - where Jolt is undefined, Zolt has one defined behavior, pinned by Zolt-only tests: UB1 to UB34 of R20. For
    example, a soft body without vertices makes Jolt's soft body job spin forever (UB1);
  - Jolt's quirks where it is defined are reproduced (R20): CreateConstraints adds the last shared edge of a closed mesh
    twice, FromPhysicsSystem stores a soft body's index of the wrong array, and the density loops of `Hair::Draw` swap
    their bounds.
- The reference's `expf` was the older algorithm of Zig's `compiler_rt`, not glibc's. The reference now pins `expf`
  and `powf` (R1, R13), and Zolt's hair results do not depend on the C library.
- Each group was reviewed before its merge. Three major findings were fixed: the `uint3(float3)` conversion (C0), the
  D5 rows with several failed job creations (S5) and the allocation failure sweeps of the hair update (H2). A last
  audit of the merged phase against the Jolt sources confirmed 34 minor findings. Each was fixed or documented.
- Deferred: only the GPU compute backends and the Profiler (see below).
- Settled points, the Jolt quirks that are reproduced on purpose and the harness rules:
  [RemainingFeaturesArchitecture.md](RemainingFeaturesArchitecture.md), R20 and section 6.

### Phase 10: performance and divergence ✅
After Phase 9 Zolt was bit exact, but 1.4 to 14 times slower than C++ Jolt. A benchmark, callgrind profiles and a
read-only analysis found the cause: hidden zero-fills of large stack buffers. This was a bug of the port, not of Jolt.
Phase 10 removed the fills, closed the rest of the codegen gap, fixed memory-safety bugs, and added measurement tools
and a regression guard. Zolt may now diverge from Jolt, but every change of this phase is class A:
- **Class A:** results stay bit exact. The 840 parity tests and Jolt's 5 hashes verify the change.
- **Class B:** results stay deterministic but change. The change needs new golden hashes (see the policy below).
- **Class C:** not about speed: bugs, safety, API.

What was done:
- **W1, hidden zero-fills.** In Zig 0.16 a value with comptime-known fields (`.empty`, `.{}`, a field default) is one
  constant. Storing it fills its `undefined` bytes too. ProcessBodyPair filled 68,624 bytes per body pair, EPA filled
  its 24 KB triangle factory per run, and the contact manifolds, collide results and clip buffers were filled or
  copied whole. They are now built in place, like Jolt's constructors: `StaticArray.init()` (sets only `len`),
  `addOne`, `assign` (copies only the used elements) and `fn init(self: *T, ...)`. memset fell from 80-96% of
  Zolt's instructions to below 0.3%.
- **W2, codegen.** `Core.swap` replaces `std.mem.swap`, which swaps byte by byte. Half floats decode with F16C. The
  QuadTree walks load the node bounds and child IDs with one vector load (inline asm on x86-64,
  [SimulationArchitecture.md](SimulationArchitecture.md) D9). `loadFloat3Unsafe` is one 16 byte load like Jolt's, and
  `Vec3.canLoadFloat3Unsafe` checks each struct it reads. `UVec4.shiftComponents4Minus` uses Jolt's pshufb table, and
  `Vec3.cross`, `Mat44.rotationQuat` and `UVec4.getTrues` use Jolt's SIMD forms. Each change has a test that compares
  its bits with the old code. The asm and intrinsic paths need the LLVM backend and keep a portable fallback.
- **W3, memory safety.** Jolt undefined behavior that valid input reaches now has a defined guard: UB35 (a body woken
  during the CCD resolve has no CCD body), UB36 (empty height field blocks outside the grid) and UB37
  (GetTrianglesNext no longer repeats a block forever). Settings that make Jolt index out of bounds fail at creation
  with `error.InvalidSettings`: UB38 (vehicle wheels, tracks, differentials and anti-roll bars) and UB39 (paths with
  too few points). The rule is in [PortingGuide.md](PortingGuide.md) section 7, the rows in
  [RemainingFeaturesArchitecture.md](RemainingFeaturesArchitecture.md) R20.
  **API change:** `TwoBodyConstraintSettings.createConstraint` returns `TwoBodyConstraintSettings.CreateError`
  (`OutOfMemory` or `InvalidSettings`). The error sets of `BodyInterface.createConstraint`,
  `RagdollSettings.createRagdoll` and `PhysicsScene.createBodies` grow with it. `VehicleConstraint.create` returns
  `VehicleConstraint.CreateError` (the same two errors), and `PathConstraint.setPath` returns
  `error{InvalidSettings}!void`.
- **W5, measurement.** `-Djob_profile=true` records a timeline of the jobs and the idle time of every job thread, and
  `ZoltPerformanceTest -p` writes it as a Chrome trace. `-phase_times` times the scene updates and the physics updates
  apart. The vtable thunks have readable names: `Core.Virtual.Thunk(<class>,.<method>).callN`.
- **W6, CI cost.** The upstream C++ workflows run only when upstream files change. One parity row runs per push, the
  other four every night.
- **W4, regression guard.** All parity tests and hashes passed while 80-96% of the instructions were spurious fills.
  Bit exactness cannot see speed, so three layers guard it. CI runs both steps.
  - The rule "Large values" in [PortingGuide.md](PortingGuide.md) section 5: in code that runs per step, body,
    contact or query, no `.empty`, `.{}` or field default for a value over 256 bytes. Build such values in place, and
    use `Core.swap`.
  - `zig build codegen-check` (`tools/check_codegen.py`) reads `objdump -d -l --inlines` of ZoltPerformanceTest
    (ReleaseFast, x86-64-v3). It fails when library code calls memset or memcpy with a constant size over 512 bytes,
    copies more than 256 bytes from read-only data, or runs `std.mem.swap`. Library code that LLVM inlined into the
    test program counts too (the per-step code of CharacterVirtual is inlined into the scene update). A few sites
    that do not run per body pair are allowed by function name, kind and size: system, constraint and body creation,
    teardown, debug drawing (only with `-Ddebug_renderer`), and one 7 KB copy per update (the steps of
    `PhysicsUpdateContext`). It sees only the code that ZoltPerformanceTest links. It passes with the default options,
    with `-Ddouble_precision=true` and with `-Ddebug_renderer=true`. CI checks the default options. It also fails when the scan proves nothing: a binary that is not x86-64, too few
    library functions, no `PhysicsSystem.update`, or no allowed site.
  - `zig build perf-budget` (`tools/perf_budget.py`) counts the instructions of the physics updates of short single
    threaded runs with callgrind, in ZoltPerformanceTest and in the C++ PerformanceTest. It fails when Zolt/C++ of a
    scene is over its budget (the measurement plus about 10%). Ragdoll and CharacterVirtual have absolute Zolt-only
    budgets: valgrind 3.22 stops the C++ binary at an AVX instruction it does not know. A count below half of its
    measurement fails too: then callgrind did not find the function to count (ZoltPerformanceTest calls
    `PhysicsSystem.update` with `@call(.never_inline, ...)` so that the symbol exists).
  - Self-tests: with `.{}` put back for the EPA edges in `addPoint` and for the reduction manifolds, and with one
    `std.mem.swap` in BinaryHeap, codegen-check names `addPoint` (2,056 bytes), `processBodyPair` (68,624 bytes) and
    the swap. perf-budget then fails every scene: ConvexVsMesh runs 17.4 times the C++ instructions, Pyramid 4.0
    times, HighSpeed 2.7 times, and Ragdoll 66.6e9 instructions instead of 1.68e9. The hashes stay equal. A
    1,024 byte `.empty` put into `CharacterVirtual.extendedUpdate`, which LLVM inlines into the scene update, makes
    codegen-check name `extendedUpdate`. perf-budget fails with "COUNT TOO LOW" on a binary without the
    `PhysicsSystem.update` symbol. Both scripts have a `--self-test`, which CI runs.

Instructions of the physics updates (callgrind, `-t=1`, ReleaseFast, x86-64-v3, `zig build perf-budget`). The
"before" counts come from the analysis at the start of the phase.

| Scene | Steps | Zolt before | Zolt after | C++ | Zolt/C++ before | Zolt/C++ after |
|---|---|---|---|---|---|---|
| ConvexVsMesh | 200 | 36.5e9 | 1.98e9 | 2.04e9 | 17 | 0.97 |
| Pyramid | 60 | 23.8e9 | 4.28e9 | 4.35e9 | 5.4 | 0.98 |
| HighSpeed | 60 | not measured | 2.00e9 | 2.04e9 | | 0.98 |
| CharacterVirtual | 60 | not measured | 0.58e9 | valgrind stops | | |
| Ragdoll | 15 | 67.7e9 (with the setup) | 1.68e9 | valgrind stops | | |

Steps per second (ReleaseFast, x86-64-v3, 4 cores, the same hashes on every run). The three binaries ran one after the
other on a quiet machine: Zolt before Phase 10, Zolt after Phase 10 and the C++ PerformanceTest. Runs vary by a few
percent, so a small difference either way is noise.

| Scene | Zolt 1 thread before | Zolt 1 thread after | C++ 1 thread | Zolt 4 threads before | Zolt 4 threads after | C++ 4 threads |
|---|---|---|---|---|---|---|
| Ragdoll | 3.46 | 48.2 | 50.2 | 13.0 | 93.4 | 95.4 |
| ConvexVsMesh | 28.4 | 244.6 | 229.5 | 98.1 | 359.4 | 389.5 |
| HighSpeed | 64.6 | 138.8 | 143.9 | 144.7 | 218.9 | 207.0 |
| CharacterVirtual | 240.0 | 397.8 | 398.4 | 307.5 | 437.1 | 437.0 |
| Pyramid | 38.6 | 54.5 | 57.7 | 81.7 | 87.7 | 92.3 |

**Policy for work that changes results (class B).**
- Class A work comes first and keeps the full oracle. Only bit exact parity can prove a class A change correct.
- `-Djolt_compat` (default false) comes with the first class B change. A local class B change is written as
  `if (Core.jolt_compat) <Jolt's code> else <new code>`. A change that touches all math goes through one helper
  switch, never through copies of each kernel. (FMA mode needs no `-Djolt_compat`: it follows Jolt's own
  `JPH_USE_FMADD` option, so the C++ library is its oracle. See Phase 11.)
- CI runs `zig build parity -Djolt_compat=true` and Jolt's 5 hashes with the option on. They keep guarding later
  class A work and the syncs with upstream Jolt.
- Zolt owns golden tests for the new behavior, without C++: a state hash per update for each SimScenes scene, a
  multi-threaded run against a single threaded run, and Zolt's own PerformanceTest hashes with `jolt_compat=false`.
  A class B change updates them in the same commit and says why.
- Cross-platform hash rows come before the first class B change: macOS arm64, Windows, aarch64 Linux and x86-64
  `-Dcpu=baseline` must print the same hashes (Jolt's hashes with the option on). Today only Ubuntu x86-64 checks
  them. These rows also hash the portable fallbacks of the W2 paths. A speedup that depends on the ISA and changes
  results must be an explicit build option, never automatic feature detection.
- The C++ emulation layers stay: LibM, `shuffleLibcxx`, `cppFloat` and HLSLToCPP.
- The ratio budgets of `perf-budget` compare the `jolt_compat=true` build with C++. Builds with the option off get
  absolute budgets.

**Later (not in Phase 10).**
- Tier 1b (class A, beyond Jolt; measure with the job profiler first): SIMD contact solving inside the splits of
  large islands (done in Phase 11), a cached AABB prefilter for characters (done in Phase 12 as exact bounds caches),
  island scheduling (Phase 12: the large island sorts; Phase 13 measured the parallel final batch: not worth it),
  spinning in the thread pool (measured in Phases 12 and 13: not worth it; done in Phase 15 on a host where it was). Phase 13 added SIMD plans per step, hot
  atomics on their own cache lines and a body pool.
- Tier 2 (class B, behind `-Djolt_compat`): box-box SAT instead of EPA, graph-colored batches of small islands,
  8-wide trees. (The FMA math mode came in Phase 11 as `-Dfma`, with Jolt's own sites and a C++ oracle.)
- Class C: four Jolt bugs that Zolt reproduces (the gear Jacobian, CCD double motion, a duplicate soft body edge, the
  ray against a 3-point hull), a complete SaveState, settings round trips, errors instead of panics for data-driven
  input (done for convex hulls and characters, see "Degenerate input" below), an optional API facade.
- Not planned: rsqrt / rcp approximations.

### Phase 11: SIMD contact solver and FMA mode ✅
Phase 11 did the next two items of the Phase 10 analysis.

**SIMD contact solver (class A, on by default).** `Zolt/Physics/Constraints/ContactConstraintSimd.zig` solves the
contacts of a batch of a parallel split 8 at a time, one contact per lane of `@Vector(8, f32)`. In a parallel split
no dynamic body appears twice, so the contacts of a batch do not share a velocity, and each lane runs the operations of
the scalar solver in the same order. Results do not change: the parity suite and Jolt's hashes prove it, and a
Zolt-only test compares the SIMD and the scalar solver bit for bit on random batches. The non-parallel split, the
islands that are not split, and contacts with a static or kinematic body stay scalar. `-Dsimd_contact_solver=false`
turns it off for A/B tests (same bits). The design and the exactness rules are in
[SimulationArchitecture.md](SimulationArchitecture.md) section 10. Pyramid's physics updates run 2.3% fewer
instructions (4.28e9 to 4.18e9, 0.96 of C++), and the contact solve goes from 26.7% to 24.6% of them. Wall clock gains
more, because 8 lanes fill the wait on the dependency chain from one contact point to the next. Scenes without large
islands do not change.

**FMA mode `-Dfma=true` (off by default).** Jolt has 8 fused multiply-add sites behind `JPH_USE_FMADD`: Vec4, Vec3 and
DVec3 `sFusedMultiplyAdd`, the scalar, Vec4 and Vec3 `DifferenceOfProducts` (and so `Vec3::CrossPrecise`),
`Quat::operator*` and `Quat::sMultiplyImaginary`. With `-Dfma=true` Zolt uses `@mulAdd` at exactly these sites
(`if (Core.use_fmadd) ...`), and the C++ reference of the parity tests is built with `-DJPH_USE_FMADD`. Jolt's
`CROSS_PLATFORM_DETERMINISTIC` only stops the automatic define, so the reference fuses exactly these sites. So FMA
mode has a C++ oracle too: the parity suite proves it bit for bit, and its 5 hashes come from the C++ PerformanceTest
built the same way (CLAUDE.md lists them). It needs no `-Djolt_compat`. Rules:
- FMA mode needs hardware FMA (x86-64 with FMA3, such as `-Dcpu=x86_64_v3`, or aarch64): Zig's software fma is not
  correctly rounded, so `Core.zig` stops the build on a CPU without it.
- Only x86-64 can be the oracle: NEON's `vmlaq_f32` does not fuse under `-ffp-contract=off`. On another target the
  steps that build the C++ reference fail with `-Dfma=true`. On aarch64 Zolt's `@mulAdd` fuses like x86-64's FMA3, so a
  macOS arm64 CI row checks the C++ FMA hashes of the short runs.
- `zig build codegen-check` fails on an FMA instruction in the library without `-Dfma`, and with `-Dfma` on one that
  does not come from the 8 sites (the innermost function of its inline chain must be a site; `FMA_CALLERS` in
  `tools/check_codegen.py` names the callers where LLVM drops the debug location of a site's FMA).
- The 8 sites are mostly about precision. Ragdoll (many quaternion products) runs about 8% faster with them, in C++
  and in Zolt alike. The other scenes do not change beyond the noise.

Wall clock (steps/s, ReleaseFast, x86-64-v3, 4 cores). The six binaries ran interleaved in 5 rounds on a quiet
machine; the table shows the median. Runs vary by 5-10%, so only differences beyond that are real. Phase 10 is Zolt
before Phase 11, "SIMD off" is `-Dsimd_contact_solver=false`, and the FMA columns are `-Dfma=true` and the C++
PerformanceTest built with `-DJPH_USE_FMADD`. Every run printed its expected hash.

| Scene | Threads | C++ | C++ FMA | Zolt Phase 10 | Zolt Phase 11 | SIMD off | Zolt FMA |
|---|---|---|---|---|---|---|---|
| Ragdoll | 1 | 49.7 | 53.6 | 48.4 | 45.1 | 48.1 | 52.6 |
| Ragdoll | 4 | 98.5 | 106.2 | 94.3 | 95.4 | 96.2 | 105.4 |
| ConvexVsMesh | 1 | 240.3 | 234.1 | 238.6 | 237.1 | 240.9 | 234.7 |
| ConvexVsMesh | 4 | 419.0 | 422.4 | 408.0 | 400.6 | 378.0 | 390.6 |
| HighSpeed | 1 | 164.4 | 163.5 | 152.3 | 159.7 | 149.4 | 154.1 |
| HighSpeed | 4 | 217.2 | 211.1 | 215.9 | 211.7 | 214.6 | 214.8 |
| CharacterVirtual | 1 | 451.3 | 451.2 | 429.2 | 410.1 | 408.7 | 416.6 |
| CharacterVirtual | 4 | 459.8 | 468.2 | 438.9 | 427.0 | 415.8 | 412.4 |
| Pyramid | 1 | 57.4 | 56.8 | 56.9 | 76.5 | 56.9 | 74.2 |
| Pyramid | 4 | 94.5 | 92.7 | 94.2 | 106.4 | 92.4 | 106.5 |

The SIMD contact solver makes Pyramid 34% faster on 1 thread and 13% faster on 4 threads, 33% and 13% faster than
C++. Ragdoll and ConvexVsMesh use it too, later in the run: Ragdoll from about step 24 (the ragdolls of a pile touch
and form a large island), ConvexVsMesh from about step 324. Then about half of their parallel batches go through the
SIMD kernel. Their groups are small (Ragdoll has about 9 dynamic-vs-dynamic contacts per batch), so the SIMD path
breaks even there: callgrind counts 0.25% more instructions with it for 80 Ragdoll steps (12.95e9 vs 12.92e9) and
0.15% more for 500 ConvexVsMesh steps (10.06e9 vs 10.04e9). Their wall-clock differences to "SIMD off" (Ragdoll -6% on
1 thread, ConvexVsMesh +6% on 4 threads) are within the run-to-run variation. HighSpeed and
CharacterVirtual have no large islands: Phase 10 and "SIMD off" run the same code for them, so their differences are
noise.

### Phase 12: class A speed, measured first (character bounds caches, large island sorts) ✅
Phase 12 did the rest of Tier 1b where measurements showed a gain. Every change is class A: the parity suite and Jolt's
hashes are unchanged.

**Measure first.** The job profiler got spans inside the jobs (`-Djob_profile=true` only, no code without it): `wait`
for the yields of the solve jobs while other jobs hold the batches of a split island ("Wait: split island batches") and
of the soft body simulation, `part` for the preparation of an island ("Prepare island", "Prepare island (split)") and
the bounds and sleep update of a split island's final batch ("Final batch: bounds and sleep").
`tools/job_trace_stats.py` reads a trace and prints busy / wait / idle per thread, the idle spans by length, the
wakeups per worker and step, and the parts. With those, callgrind and 7 interleaved wall-clock rounds against C++, each
candidate had a rule decided before the measurement:

| Item | Rule | Measured | Decision |
|---|---|---|---|
| Character prefilter | its work >= 10% of CharacterVirtual's instructions | the character vs character loops: 65.5% | done |
| Spin before the futex sleep, padded queue heads | idle spans < 50 us >= 3% of the thread time at 4 threads, or >= 20 wakeups per worker and step | 0.6-2.0% in four scenes, 3.9% in ConvexVsMesh; 8.7-10.6 wakeups at 4 threads, 17.9-20.0 at 2 | not done, see below |
| Island preparation | its span >= 3% of a step at 4 threads | Pyramid 11.1%, ConvexVsMesh 3.9%, Ragdoll 4.0% | done |
| Sort comparator codegen | Zolt >= 1.2x C++ instructions | 1.09x (sortContacts, Pyramid) | not done |
| Ragdoll: SIMD solver threshold | SIMD off >= 3% faster on 1 thread | 0.995x; Ragdoll at 0.99 of C++ already | not done |

**Character bounds caches (CharacterVirtual).** CharacterVsCharacterCollisionSimple rebuilds, for every query, the
center of mass transform and the world space bounds of every other character, and the bounds test then rejects almost
every pair (Jolt's own header calls it a brute force algorithm). With the 100 characters of PerformanceTest's scene
these loops were 65.5% of the measured instructions (the physics updates and the scene's UpdateTest).
`Zolt/Physics/Character/CharacterBoundsCache.zig` keeps with every CharacterVirtual its GetCenterOfMassTransform() and
the parts of its world space bounds that do not depend on the base offset of a query, for RotatedTranslatedShape,
ScaledShape and OffsetCenterOfMassShape around a sphere, box, capsule, tapered capsule, cylinder, tapered cylinder or
convex hull. The key (position, rotation, shape, shape offset, up, character padding) is compared bit for bit on every
read, and the cache holds a reference to its shape so that the address cannot be reused: a stale or unsupported cache
runs Jolt's code, and the refresh points (construction, UpdateInnerBodyTransform, SetShape, RestoreState) only decide
how often it hits. The replayed box equals Jolt's as real numbers (only the sign of a zero can differ) and feeds only
ExpandBy, Overlaps and RayAABoxHits, so every accept and reject is Jolt's (PortingGuide section 8, rule 16).
CharacterVirtual's instructions went from 578.8e6 to 373.9e6 (-35.4%; -6.0% from the cached transform alone). The new
SimulationParity scenes `character_virtual_vs_character_changes` and `_far` change the key, the shape and the group
between updates and check that the cache rejected, accepted, found stale and found unsupported pairs (the fallback
for a translation that is not finite is covered by CharacterBoundsCacheTests). One visible difference: every
character's cache holds a reference to its shape, so a shape's reference count is higher than in Jolt by the number
of characters that use it. A cached rotation matrix in RotatedTranslatedShape was measured and not
kept (+0.6% CharacterVirtual, +1.1% Ragdoll instructions).

**Large island sorts.** JobSolveVelocityConstraints converts the contact indices of an island to offsets and sorts
its constraints and contacts with QuickSort before SplitIsland; it does that on one thread while the other solve jobs
wait for the first batch. For an island of at least `cLargeIslandTreshold` items Zolt now sorts 16 byte records with
`Core/KeySort.zig` (one radix pass into about n / 2 buckets, then insertion sorts) by a key on which Jolt's comparator
compares whenever the keys differ. The result is Jolt's order bit for bit: KeySort reports success only after it
checked that the sorted keys are strictly increasing, and on equal keys Jolt's functions run on the untouched input
(PortingGuide section 8, rule 17). The records live in memory that exists anyway and is free while the solve jobs run
(the body pair buffer of the update, then the unused end of the contact constraint buffer), claimed per island without
a lock: no allocation, no temp memory, the D5 and D12 protocols are unchanged. SplitIsland collects its step overrides
in four integers. In Pyramid the preparation went from 83.9e6 to 52.6e6 instructions (callgrind's estimated cycles
-29.7%), the whole update -0.77%; at 4 threads the preparation of the split islands went from 721 to 377 us per step
(11.1% to 5.8% of the wall time).

Instructions of the measured parts (callgrind, `-t=1`, `zig build perf-budget`):

| Scene | Steps | Phase 11 | Phase 12 | C++ | Zolt/C++ |
|---|---|---|---|---|---|
| ConvexVsMesh | 200 | 1.981e9 | 1.981e9 | 2.039e9 | 0.972 |
| Pyramid | 60 | 4.180e9 | 4.148e9 | 4.354e9 | 0.953 |
| HighSpeed | 60 | 1.999e9 | 1.999e9 | 2.042e9 | 0.979 |
| CharacterVirtual | 60 | 0.579e9 | 0.374e9 | valgrind stops | |
| Ragdoll | 15 | 1.682e9 | 1.682e9 | valgrind stops | |

Steps per second (ReleaseFast, x86-64-v3, 4 cores; median of 7 interleaved rounds of C++, Zolt Phase 11 and Zolt
Phase 12; the same hashes on every run; runs vary by 5-10%):

| Scene | Threads | C++ | Zolt Phase 11 | Zolt Phase 12 | Phase 12 / C++ |
|---|---|---|---|---|---|
| Ragdoll | 1 | 48.3 | 48.9 | 48.9 | 1.01 |
| Ragdoll | 4 | 97.2 | 94.6 | 94.6 | 0.97 |
| ConvexVsMesh | 1 | 247.2 | 241.7 | 247.8 | 1.00 |
| ConvexVsMesh | 4 | 430.1 | 403.5 | 400.7 | 0.93 |
| HighSpeed | 1 | 161.3 | 150.1 | 148.9 | 0.92 |
| HighSpeed | 4 | 212.7 | 203.5 | 208.5 | 0.98 |
| CharacterVirtual | 1 | 479.6 | 412.8 | 536.5 | 1.12 |
| CharacterVirtual | 4 | 454.8 | 443.4 | 563.6 | 1.24 |
| Pyramid | 1 | 58.2 | 74.3 | 80.2 | 1.38 |
| Pyramid | 4 | 94.4 | 108.8 | 112.4 | 1.19 |

CharacterVirtual runs 30% faster on 1 thread and 27% on 4 threads (it barely scales: the characters update on one
thread), now 12-24% ahead of C++. Pyramid gains 8% on 1 thread and 3% on 4 threads. The other scenes do not change
beyond the noise.

Job profiles (`-t=4`, 500 steps, the median of 3 interleaved runs of Phase 11 and Phase 12; idle, wait and the short
idle spans in percent of the thread time, the parts in percent of the wall time; Phase 12 unless two values are given):

| Scene | Idle | Wait (Phase 11 / 12) | Idle spans < 50 us | Wakeups per worker and step | Island preparation (Phase 11 / 12) | Final batch |
|---|---|---|---|---|---|---|
| Pyramid | 3.3% | 12.0% / 8.6% | 0.63% | 8.7 | 11.1% / 5.8% | 1.7% |
| ConvexVsMesh | 5.9% | 0% | 3.74% | 8.9 | 3.9% / 2.8% | 5.5% |
| Ragdoll | 2.3% | 0.7% / 0.9% | 0.73% | 10.6 | 4.0% / 3.2% | 8.7% |
| HighSpeed | 12.8% | 0% | 1.30% | 10.0 | - | - |
| CharacterVirtual | 64.1% | 0% | 2.40% | 8.9 | - | - |

The first measurement used traces that had lost their oldest events (32K events per thread, each thread from a
different time on: Pyramid and ConvexVsMesh kept only the last 169 and 247 of 500 steps), which put the short idle
spans of ConvexVsMesh at 2.4%. The final review found it; `-p` now keeps 256K events per thread, the trace records the
events a thread lost and `tools/job_trace_stats.py` counts only the time in which every thread has all its events.
With complete traces ConvexVsMesh crosses the spin rule (3.9% in Phase 11) and HighSpeed at 2 threads reaches 20.0
wakeups. The spin stays not done: its keep rule asks for >= 3% more steps per second in two scenes at 4 threads, and a
spin can save at most the time of the short idle spans, at most 2.4% of the thread time in every other scene. It is a
candidate for ConvexVsMesh alone (below).

**Open, Phase 13 candidates.**
- The final batch of a split island updates the bounds and the sleep state of all its bodies on one thread (5.5%
  of the wall time in ConvexVsMesh and 8.7% in Ragdoll at 4 threads). The per body part is order independent and
  could run in chunks in the jobs that wait, with putToSleep and notifyBodiesAABBChanged kept serial. The batch
  protocol of the LargeIslandSplitter needs a bounds phase for that. A design that keeps Jolt's results (from the
  Phase 12 review): leave every Split entry as it is until the island is done, because a job that polls can still read
  the split ranges that an older status word names (fetchNextBatch reads `splits[split]` before its fetchAdd); encode
  the bounds phase in the status word itself (the iteration of the last batch, so that the pollers keep polling, a
  split value outside 0-31, and the item field as the counter of claimed chunks) and test for it in fetchNextBatch
  before any read of `splits`, so that every fetchAdd, also a stray one of a poller that passed the pre-check, claims
  a chunk or gets "wait"; chunks of a fixed number of bodies, a function of the body count only; the done counter in
  `items_processed` and the AND of CanSleep in padding bytes of Splits (its layout stays); the job that completes the
  last chunk runs putToSleep in the island's order, then notifyBodiesAABBChanged, then stores the final status.
- ConvexVsMesh runs at C++ speed on 1 thread but at 0.93-0.95 of it on 2 and 4 threads, and HighSpeed at 0.92 on 1
  thread (its instructions are at 0.98): not explained yet. ConvexVsMesh is the one scene whose idle spans under 50 us
  reach 3.7% of the thread time at 4 threads: a bounded spin before the futex sleep could win back part of that gap.
- CharacterVirtual: the loops still take about 155e6 of the 374e6 instructions (the key compares and the replays);
  a generation stamp per character or a SIMD test of several characters at once could cut that, keeping Jolt's visit
  order.
- MotionProperties field order: Zig's layout puts the fields that SplitIsland reads in different cache lines, Jolt's in
  one (about 490k extra L1 misses per 60 Pyramid steps).
- Building the SIMD groups of the contact solver once per step instead of once per iteration (Pyramid: about 300e6
  instructions of grouping and transposes).

Phase 13 measured each of these; its decision table says what became of them.

### Phase 13: class A speed, measured first (cache lines, body pool, SIMD plans) ✅
Phase 13 measured the candidates that Phase 12 left open and the two gaps to C++ that Phase 12 could not explain
(HighSpeed on 1 thread, ConvexVsMesh on 2 and 4 threads). Each item had a rule fixed before its measurement. Three
changes are kept, all class A: the parity suite and Jolt's hashes are unchanged, at every thread count.

**Measure first.** New tools:
- `tools/perf_budget.py --cache-sim` runs callgrind with its cache and branch simulation on both sides and estimates
  cycles: CEst = Ir + 10 per L1 miss and branch misprediction + 100 per LL miss. The simulated caches have a fixed
  geometry, so that the numbers of two hosts compare. `--jobs` splits Ir and CEst by PhysicsSystem job (Zolt's jobX
  next to Jolt's JobX, attributed through the inline chains of addr2line).
- `tools/job_trace_stats.py --under NAME` adds up the idle and wait time of the other threads while one thread runs a
  span: the most that running the span in parallel could save. `--by-job` prints busy time per job. The final batch
  span has three parts ("Final batch: bodies", "Final batch: put to sleep", "Final batch: broad phase").
- `tools/wall_rounds.py` runs several PerformanceTest binaries in interleaved rounds and fails when two runs of a
  scene print different hashes. A variant is judged by its paired per-round ratio to the base: the median, the
  quartiles, the rounds it wins, and a two-sided sign test. `--json` writes every run, `--report FILE [--ref NAME]`
  prints the tables of such a file again (all the wall clock numbers of this section come from it).

| Item | Rule | Measured | Decision |
|---|---|---|---|
| F: final batch of a split island in parallel | the other threads' idle + wait under the final batch >= 2% of the thread time at 4 threads in ConvexVsMesh or Ragdoll | 0.02% / 0.29% | not done |
| S: SIMD groups once per step | the grouping >= 2.5% of Pyramid's instructions, and a prototype saves >= 1.5% | 3.9% (162e6); the prototype saves 2.63% | done |
| L: MotionProperties in Jolt's field order | CEst -0.3% in one scene, no scene +0.1% | best -0.2992% (ConvexVsMesh; 5 of 6 stack paddings miss -0.3%) | not done |
| C: character key compares | >= 10% of CharacterVirtual's instructions, and a SIMD compare saves >= 5% | 13.4% (26.1% of CEst); the prototypes save 3.5% and 4.3% | not done |
| X: HighSpeed, 1 thread, 0.93 of C++ | a cause worth >= 3% of the scene's time gets a fix | heap layout of the benchmark's allocator: an estimated 3.6% to over 10% | X1 done |
| X: ConvexVsMesh, 2 and 4 threads, 0.95 of C++ | one job >= 3% of the gap over C++ in CEst, or >= 10% busy growth with a Zolt-only false sharing site | largest job excess 5.9e6 CEst (SolveVelocityConstraints, +0.28%), 1% of the gap; FindCollisions busy +105% from 1 to 4 threads, two Zolt-only sharing sites | X2 done |
| P: spin before the futex sleep | ConvexVsMesh at 4 threads >= 3% more steps/s than the same build without the spin, no scene -3% | +0.9% to +2.1% (spins of 10, 30 and 100 us) | not done |

F: Jolt's markBatchProcessed publishes "all done" before the final batch's bounds update, so the other solve jobs go
on with other islands and the final batch is rarely the tail of a step. L missed its rule by 0.0008 points; the cause
it targets is real (Zig's layout puts motion quality, allow sleeping, the allowed DOFs and the step overrides on a
third cache line, about 490k extra L1 misses per 60 Pyramid steps). C: the key compare costs L1 misses (69% of the
scene's L1 data misses, 7 cache lines per pair), not instructions, so a SIMD compare cannot remove its cost.

After the implementation each kept change had a keep rule, measured on the final code in 15 interleaved rounds against
the Phase 12 base (paired per-round ratio; a row below 0.97 failed): X2 >= +3% at 4 threads in ConvexVsMesh, Pyramid
or Ragdoll: ConvexVsMesh 1.099 (12 of 15 rounds), Pyramid 1.075, Ragdoll 1.042; X1 >= +3% in HighSpeed on 1 thread:
1.071 (15 of 15); S >= 1.5% fewer Pyramid instructions and Pyramid not slower: -2.45%, 1 thread 1.020 (12 of 15). Three
rows were below 0.97 in those 15 rounds, none with a significant sign test: X1 Pyramid at 4 threads 0.925 (4 of 15), S
ConvexVsMesh 0.965 (5 of 15) and S HighSpeed 0.969 (7 of 15) at 4 threads. They were measured again in 30 rounds of two
variants each, together with X1 Pyramid at 2 threads (0.764 in an earlier 7 round run), and came out between 0.993 and
1.035, so no change failed. The other rows under 1 were between 0.978 and 0.999; the only one with a significant sign
test is X2 Ragdoll on 1 thread, 0.989 (3 of 15 rounds, p = 0.035).

**Hot atomics on their own cache lines (X2).** On one thread ConvexVsMesh ran at C++ speed: Zolt's single threaded
work is 0.988 of Jolt's in CEst for the whole update, the largest excess of one job is 5.9e6 CEst in 500 steps
(SolveVelocityConstraints, +0.28%; in relative terms the small jobs ApplyGravity +1.5%, IntegrateVelocity +1.2% and
FindCCDContacts +2.8%), every atomic site runs as often as Jolt's (58.9K atomics per step in Zolt, 62.4K in Jolt), and
there are no extra syscalls or futex calls. At 4 threads it used 5.7% more CPU time. Zig reorders the fields of plain
structs, so Jolt's declaration order no longer kept two atomics that every FindCollisions job writes away from data
that the same jobs read: the contact constraint counter (a lock xadd per new contact constraint, 2,552 per step)
shared a cache line with the object store of the contact cache, which every find reads, and
`Step.active_body_read_idx` sat next to `max_body_pairs_per_queue`. Now the counter is a
`ContactConstraintManager.ConstraintCounter` that fills whole cache lines, and the six padded atomics of Step are one
extern struct in Jolt's order, padded on both sides, in front of the body pair queues. A test walks all 70 atomics of
Step and checks that no other data shares their cache lines. Step is 64 bytes larger than Jolt's, so an update needs
64 bytes of temp memory more per collision step (SimulationArchitecture D4). PortingGuide section 9 has the rule: a hot
atomic that several threads write does not rely on field order for its cache line.

**Rigid bodies in 64 KB pages (X1).** HighSpeed on 1 thread runs fewer instructions than C++ (0.979) and a lower CEst,
and every expensive instruction class (divisions, square roots, conversions, shuffles, atomics) is equal or cheaper in
Zolt; the code layout differed in nothing that matters. The gap was memory. ZoltPerformanceTest allocates with Zig's
SmpAllocator, which puts the 320 byte BodyWithMotionProperties in a 512 byte slot: the 5,000 bodies took 2.56 MB
instead of glibc's 1.68 MB, beyond a 2 MB L2 (simulated L2 read misses +48%, DTLB misses 2.1 times). It also maps
every block over 32 KB directly, so QuadTree's update arrays cost an mmap, a munmap and about 20 page faults per step.
Now BodyManager allocates these bodies in 64 KB pages, 64 KB aligned, with 204 slots of 320 bytes (170 of 384 in double
precision) behind a 64 byte header. The header makes a page self describing: any BodyManager can free any rigid body,
also after the BodyManager that created it is gone, as in Jolt (BodyManager::sDeleteBody is static, and a body that
UnassignBodyID handed out can go to another PhysicsSystem). The quad tree keeps its update arrays between updates. A
harness-only variant that links glibc (X1c, the C++ benchmark's own allocator) gained as much in HighSpeed (+8.9% on 1
thread). X1 is kept in the library because it helps every program that uses a general purpose allocator, and
ZoltPerformanceTest keeps Zig's default allocator.

**SIMD contact groups planned once per step (S).** The SIMD contact solver of Phase 11 sorted the contacts of a batch
of a parallel split into groups of 8 in every velocity iteration (162e6 instructions, 3.9% of 60 Pyramid steps), but
the groups depend only on the batch's contacts. Now the warm start of a batch plans them once per step: it permutes the
batch's own slice of the splitter's contact indices (the dynamic contacts with 1 to 4 points in group order, then the
others in their original order) and stores the number of planned contacts in an entry of
`contact_and_constraints_split_idx` that splitIsland no longer reads. The velocity iterations solve from the plan.
Every phase that visits the new order writes only the contact's own data and the state of its dynamic bodies, which no
other contact of a parallel batch touches (SimulationArchitecture section 10). Pyramid: 4.148e9 to 4.047e9
instructions (-2.45%).

Instructions of the measured parts (callgrind, `-t=1`, `zig build perf-budget`):

| Scene | Steps | Phase 12 | Phase 13 | C++ | Zolt/C++ |
|---|---|---|---|---|---|
| ConvexVsMesh | 200 | 1.981e9 | 1.981e9 | 2.039e9 | 0.972 |
| Pyramid | 60 | 4.148e9 | 4.047e9 | 4.354e9 | 0.929 |
| HighSpeed | 60 | 1.999e9 | 1.999e9 | 2.042e9 | 0.979 |
| CharacterVirtual | 60 | 0.374e9 | 0.374e9 | valgrind stops | |
| Ragdoll | 15 | 1.682e9 | 1.681e9 | valgrind stops | |

X1 and X2 change where data lives, not the instructions (HighSpeed and ConvexVsMesh +0.02%); they show in the wall
clock only. Pyramid's ratio budget went from 1.05 to 1.02, the measurement plus about 10% again.

Steps per second (ReleaseFast, x86-64-v3, 4 cores; the median of 15 interleaved rounds of C++, Zolt Phase 12 and Zolt
Phase 13; the same hashes on every run; the ratios are the medians of the paired per-round ratios, with the rounds
that Phase 13 won):

| Scene | Threads | C++ | Zolt Phase 12 | Zolt Phase 13 | Phase 13 / Phase 12 | Phase 13 / C++ |
|---|---|---|---|---|---|---|
| Ragdoll | 1 | 39.1 | 38.8 | 40.4 | 1.039 (12/15) | 1.02 |
| Ragdoll | 2 | 53.3 | 53.9 | 59.0 | 1.091 (14/15) | 1.07 |
| Ragdoll | 4 | 94.7 | 87.3 | 91.5 | 1.008 (8/15) | 0.98 |
| ConvexVsMesh | 1 | 216.8 | 218.4 | 219.7 | 1.008 (9/15) | 1.02 |
| ConvexVsMesh | 2 | 272.0 | 272.1 | 276.0 | 1.003 (8/15) | 1.10 |
| ConvexVsMesh | 4 | 409.2 | 365.5 | 405.0 | 1.073 (12/15) | 0.99 |
| HighSpeed | 1 | 151.7 | 143.5 | 157.8 | 1.092 (15/15) | 1.02 |
| HighSpeed | 2 | 173.0 | 169.9 | 176.2 | 0.988 (7/15) | 0.96 |
| HighSpeed | 4 | 226.8 | 232.6 | 244.4 | 1.058 (11/15) | 1.08 |
| CharacterVirtual | 1 | 347.5 | 448.9 | 459.2 | 1.018 (9/15) | 1.32 |
| CharacterVirtual | 2 | 371.6 | 471.0 | 484.3 | 1.034 (10/15) | 1.30 |
| CharacterVirtual | 4 | 369.8 | 497.1 | 510.9 | 1.045 (11/15) | 1.38 |
| Pyramid | 1 | 57.7 | 71.3 | 75.4 | 1.052 (11/15) | 1.29 |
| Pyramid | 2 | 68.4 | 85.9 | 83.5 | 1.061 (8/15) | 1.20 |
| Pyramid | 4 | 90.1 | 107.3 | 110.0 | 1.008 (8/15) | 1.19 |

On 1 thread HighSpeed gains 9.2% (all 15 rounds) and runs at 1.02 of C++ instead of 0.94; Ragdoll gains 3.9% and Pyramid
5.2%. At 2 and 4 threads single runs vary by 13-58% on this machine ((max - min) / median, the spread column of
`tools/wall_rounds.py`), and 15 rounds do not separate a few percent there. A second run of 30 rounds with only Phase 12
and Phase 13 at 4 threads gives: Pyramid 1.092 (25 of 30 rounds), Ragdoll 1.065 (26), HighSpeed 1.052 (23), ConvexVsMesh
1.046 (20; 1.073 in the 15 rounds above), CharacterVirtual 0.998 (15). ConvexVsMesh at 4 threads went from 0.90 to 0.99
of C++ in the rounds above. CharacterVirtual and Pyramid stay 19-38% ahead of C++.

The machine changed during Phase 13: the cloud VM moved to another host CPU (now a 2.8 GHz Xeon with a 32 KB L1d, 1 MB
L2 per core and a 33 MB L3; before 2.3 GHz, 48 KB, 2 MB and 260 MB), and its wall clock got noisier (single runs at 2
and 4 threads vary by up to about 60%). Only numbers measured in the same rounds compare: this table does not compare
with Phase 12's.

Job profiles (`-t=4`, 500 steps, the median of 3 interleaved runs of Phase 12 and Phase 13; idle, wait and the short
idle spans in percent of the thread time, the island preparation and the final batch in percent of the wall time):

| Scene | Wall time (500 steps, profiled) | Idle | Wait | Idle spans < 50 us | Wakeups per worker and step | Island preparation (split) | Final batch |
|---|---|---|---|---|---|---|---|
| Pyramid | 5.51 s / 4.94 s | 4.6% / 4.1% | 13.1% / 13.4% | 0.27% / 0.29% | 8.7 / 8.7 | 6.7% / 6.8% | 1.9% / 1.8% |
| ConvexVsMesh | 1.60 s / 1.37 s | 7.9% / 8.9% | 0.1% / 0.4% | 1.41% / 1.84% | 8.9 / 8.9 | 3.2% / 3.2% | 5.2% / 5.6% |
| Ragdoll | 6.30 s / 6.01 s | 4.0% / 3.6% | 1.3% / 1.3% | 0.32% / 0.33% | 10.6 / 10.6 | 4.2% / 3.9% | 8.5% / 8.5% |
| HighSpeed | 2.42 s / 2.28 s | 19.6% / 18.1% | 0% / 0% | 0.67% / 0.73% | 10.0 / 10.0 | - | - |
| CharacterVirtual | 1.17 s / 1.16 s | 66.0% / 66.7% | 0% / 0% | 1.15% / 1.00% | 8.9 / 9.0 | - | - |

The jobs do less work in the same schedule: the shares of idle, wait, wakeups and the island preparation stay about
the same, the wall time drops (ConvexVsMesh -14%, Pyramid -10%, HighSpeed -5.5%, Ragdoll -4.5%). In ConvexVsMesh
FindCollisions takes 55.0% of the thread time instead of 57.2%, in Pyramid 25.8% instead of 28.5%.

**Open, Phase 14 candidates.**
- The gathers and scatters of the SIMD contact solver (between the contact constraints and the 8 lanes) are 8.1% of
  Pyramid's instructions (11.5% of CEst). Keeping a planned batch in lane order for the whole step would remove most
  of them.
- CharacterVirtual: the key compare misses the L1 cache (7 lines per pair). Packing what the compare reads into one
  cache line per character, and transforming only the pairs that pass the bounds test, attack the misses.
- MotionProperties in Jolt's field order (L) is worth about 0.3% of CEst; it could go together with other layout work.
- Store forwarding failures (struct copies of ShapeCast and of the body bounds) cost an estimated 1.0-1.4% of
  HighSpeed on 1 thread.
- The spin before the futex sleep was measured before X2. After it the idle spans under 50 us are 1.8% of the thread
  time in ConvexVsMesh at 4 threads and at most 1.0% in the other scenes: still below what a spin would need.

Phase 14 measured these except the spin; its decision table says what became of them.

### Phase 14: class A speed, measured first (SIMD LaneGroups, character pair data) ✅
Phase 14 measured the candidates that Phase 13 left open. As before, each item had a go rule fixed before its
measurement and a keep rule measured on the final code. Two changes are kept, both class A: the parity suite and Jolt's
hashes are unchanged, at every thread count. A third passed its go rule but missed its wall clock keep rule and was
reverted.

**Measure first.** The go rules use callgrind's data side estimate of cycles, DCEst = Ir + 10 (D1mr + D1mw + Bcm + Bim) +
100 (DLmr + DLmw): CEst without the instruction cache misses, which move with the code layout alone. A noise floor run
measured how much: master against three builds that only add a never called function (80, 336 and 1,040 bytes of code in
PhysicsSystem.zig) gives identical Ir in every scene and a whole scene CEst up to 0.62% apart (I1 misses -9.5% to
+10.3%), but DCEst at most 0.030% apart per scene and 0.047% per job. Every item had to stay inside guards set from it:
scene and job DCEst at most +0.1% (jobs with at least 1% of the scene), and the jobs an item does not touch keep their
Ir within 0.01%; an excess was to be settled by a 30 round wall clock A/B on that scene (decided before the keep
measurement). Base and item ran in the same callgrind session, paired over three environment paddings: the same binary
measured in two sessions (another working directory and environment) differs by up to 0.1% DCEst. `perf_budget.py
--cache-sim --jobs` on master found no job over Jolt's by 3% of its scene's CEst, so no item was added.

| Item | Go rule | Measured | Keep rule | Measured | Decision |
|---|---|---|---|---|---|
| T: SIMD LaneGroups (the gathers of the SIMD solver once per step) | the removable gathers and scatters >= 4% of Pyramid's Ir, and a prototype saves >= 2.0% of Pyramid's DCEst with Ir not up | 7.12% (288.0e6 Ir); the prototype -5.96% DCEst, -7.04% Ir | Pyramid 1 thread >= +2%, 4 threads not below 0.97 | 1.125 (14 of 15 rounds), 1.073 (15 of 15) | done |
| K: character pair data | >= 3.0% of CharacterVirtual's DCEst, and 2 fewer L1 misses per character pair with a 48 KB and a 32 KB L1 | -13.06% (with Phase 13's compare C); 9.11 -> 6.09 misses per pair (9.13 -> 6.11 at 32 KB) | CharacterVirtual 1 thread >= +2% | 1.037 (12 of 15, p = 0.035) | done |
| LS: MotionProperties in Jolt's field order (L) and the store forwarding sites built in place (SF) | the store forwarding failures of the HighSpeed model -15K, and DCEst -0.3% in one scene | 51,756 -> 7,338 per 2 updates (C++ 31,883); DCEst HighSpeed -0.57%, ConvexVsMesh -0.32%, Ragdoll -0.30% | HighSpeed 1 thread >= +1% in 30 rounds on one core | 1.008 (18 of 30, p = 0.36); L alone 0.992, SF alone 0.993 | reverted |
| P: spin before the futex sleep | Phase 13's rule | not measured: after X2 the short idle spans were at most 1.8% of the thread time on Phase 13's last host; this host's job profiles (below) show 3.65% (Phase 13) and 4.01% (Phase 14) in ConvexVsMesh at 4 threads, above the spin rule's 3% | | | not done, a Phase 15 candidate |

The go rules also asked for the other scenes and jobs inside the guards. The T prototype exceeded them (CharacterVirtual
scene DCEst +0.20%, Ragdoll's FindCollisions and FindCCDContacts +0.11% to +0.18%, with equal Ir) through the layout of
its new PhysicsSystem field alone: a build with only that field reproduced the rises. Its go was conditional on a final
version that leaves PhysicsSystem's layout alone, and the final T and K stay inside every guard. LS exceeded three job
guards, all simulated branch mispredictions with equal Ir (Pyramid FindCollisions +0.13%, SolveVelocityConstraints
+0.29% in HighSpeed and +0.23% in ConvexVsMesh, from L); its go was conditional on the wall clock settling them, and its
keep rule decided it first. LS rests on two causes Phase 13 found: Zig orders the fields of MotionProperties by
alignment, so motion quality, allow sleeping, the allowed DOFs and the step overrides sit on a third cache line; and six
hot call sites build a ShapeCast or a body's bounds as a value and copy it at once, a 32 byte load of narrower stores
that the store buffer cannot forward. An extern MotionProperties in Jolt's order and in place variants of those results
removed 44K of the model's store forwarding failures, but on this host the wall clock did not follow, and the change was
reverted in its own commit. The model counts the failures, not their cost on a given CPU.

**SIMD LaneGroups (T).** The SIMD contact solver of Phase 11 gathered every operand of a group of 8 contacts from the
contact constraints and transposed it into lanes in every velocity iteration, though between the iterations only the
accumulated lambdas (3 + n floats of a contact with n points) and the body velocities change: 288.0e6 instructions of
gathers, scatters and reloads in 60 Pyramid steps (7.1%). Now the warm start of a planned parallel batch (Phase 13)
builds LaneGroups: the step constant operands of its dynamic contacts in lane order, 3,840 bytes per group of 8 (480 per
lane), in one 64 byte aligned heap block that is kept between updates. The velocity iterations run the same kernel with
another source of operands (solveGroupFrom over a LaneSource instead of a GatherSource, so the float operations are the
same), and the job that marks the batch's last iteration writes the lambdas back before storeAppliedImpulses; padded
lanes and the slots of points a contact does not have are never written back. A lane word after the plan word (a marker
and the first group) names the batch's LaneGroups; the claims come from one counter on its own cache line in the block's
header, reset in FinalizeIslands. Before the jobs of an update the block grows to what the previous update claimed, at
least twice its size: Pyramid grows twice (to 1,596 groups, 6.1 MB), Ragdoll in 80 steps six times (to 1.8 MB). A batch
without room gathers as before with the same bits, and a failed growth keeps the old block (or none) and is not an
error. The block is heap memory that Jolt does not have, kept between updates: under a bounded allocator it can make a
later allocation fail where Jolt succeeds (SimulationArchitecture D5 and D12, section 10; releaseSimdLanes returns it).
Pyramid: 4.047e9 to 3.769e9 instructions (-6.9%; the solve job -24.9%), DCEst -5.9%; Ragdoll in 80 steps -0.46%
instructions, the other scenes have no large islands in their measured steps.

**Character pair data (K).** Phase 13 found that the key compare of the character bounds caches costs L1 misses, not
instructions: 7 cache lines per pair of characters, 9 with the cached transform and the replay, 69% of
CharacterVirtual's L1 read misses. CharacterBoundsCache is now an extern struct whose members are ordered per precision,
so that a rejected pair reads the stored key and the replay head from 2 lines of its own and the state, pin and
translation from the line it shares with CharacterBase.up (3 lines of its own in double precision), and
CharacterVirtual holds it `align(64)` at its start, which also puts the character's live key members on fewer lines
(comptime asserts pin every offset a rejected pair reads; PortingGuide section 5, "Line pinned layouts"). The live
members stay the source of the compare: a direct write still makes the cache stale. The loops build only the translation
of transform2 for the bounds test (the same additions on the same bits, one rounding in double precision), and Jolt's
full transform2 only for an accepted pair or a stale, unsupported or non finite cache; Phase 13's compare (one 128 bit
test, the state first) rides along. A rejected pair with a sphere or capsule now reads 6 lines instead of 9 (8 in double
precision); per pair the instructions went from 117.0 to 96.6 and the L1 read misses from 9.11 to 6.09.
CharacterVirtual: 373.9e6 to 344.0e6 instructions (-8.0%), DCEst -14.7% (double precision -7.6% and -11.0%). A
CharacterVirtual is 768 bytes now instead of 688 (832 in double precision) and 64 byte aligned.

Instructions of the measured parts (callgrind, `-t=1`, `zig build perf-budget`):

| Scene | Steps | Phase 13 | Phase 14 | C++ | Zolt/C++ |
|---|---|---|---|---|---|
| ConvexVsMesh | 200 | 1.981e9 | 1.981e9 | 2.039e9 | 0.972 |
| Pyramid | 60 | 4.047e9 | 3.769e9 | 4.354e9 | 0.866 |
| HighSpeed | 60 | 1.999e9 | 1.999e9 | 2.042e9 | 0.979 |
| CharacterVirtual | 60 | 0.374e9 | 0.344e9 | valgrind stops | |
| Ragdoll | 15 | 1.681e9 | 1.681e9 | valgrind stops | |

Pyramid's ratio budget went from 1.02 to 0.95 and CharacterVirtual's absolute budget from 0.41e9 to 0.38e9, the
measurements plus about 10%.

Steps per second (ReleaseFast, x86-64-v3, 4 cores of a 2.1 GHz Xeon with a 48 KB L1d, 2 MB L2 per core and a 260 MB L3;
the median of 15 interleaved rounds of C++, Zolt Phase 13 and Zolt Phase 14, the 2 thread rows in a separate run; the
same hashes on every run; the ratios are the medians of the paired per-round ratios, with the rounds that Phase 14 won
in the first ratio column):

| Scene | Threads | C++ | Zolt Phase 13 | Zolt Phase 14 | Phase 14 / Phase 13 | Phase 14 / C++ |
|---|---|---|---|---|---|---|
| Ragdoll | 1 | 54.8 | 55.4 | 55.0 | 1.008 (8/15) | 1.00 |
| Ragdoll | 2 | 81.8 | 82.4 | 84.6 | 1.026 (12/15) | 1.03 |
| Ragdoll | 4 | 132.8 | 136.0 | 136.5 | 0.996 (7/15) | 1.04 |
| ConvexVsMesh | 1 | 249.5 | 249.2 | 256.3 | 1.018 (11/15) | 1.02 |
| ConvexVsMesh | 2 | 369.2 | 378.4 | 370.2 | 0.998 (7/15) | 1.00 |
| ConvexVsMesh | 4 | 555.6 | 587.4 | 577.8 | 0.977 (7/15) | 1.04 |
| HighSpeed | 1 | 168.8 | 171.7 | 171.9 | 0.997 (5/15) | 1.02 |
| HighSpeed | 2 | 206.4 | 211.4 | 204.6 | 0.992 (5/15) | 1.01 |
| HighSpeed | 4 | 298.1 | 308.9 | 312.7 | 1.012 (9/15) | 1.04 |
| CharacterVirtual | 1 | 431.9 | 529.7 | 550.1 | 1.014 (11/15) | 1.26 |
| CharacterVirtual | 2 | 457.4 | 565.7 | 588.3 | 1.025 (10/15) | 1.28 |
| CharacterVirtual | 4 | 471.1 | 614.1 | 623.9 | 1.041 (12/15) | 1.35 |
| Pyramid | 1 | 70.9 | 99.1 | 109.8 | 1.103 (15/15) | 1.54 |
| Pyramid | 2 | 90.9 | 125.8 | 130.2 | 1.028 (13/15) | 1.44 |
| Pyramid | 4 | 134.3 | 173.2 | 196.6 | 1.138 (15/15) | 1.46 |

Pyramid gains 10.3% on 1 thread and 13.8% on 4 threads (all 15 rounds) and 2.8% on 2 threads (13 of 15),
CharacterVirtual 1.4% to 4.1%. The other rows lie between 0.977 and 1.026, none below 1 with a significant sign test; a
30 round A/B on one core gave Ragdoll on 1 thread 0.999 (14 of 30). The keep measurement before (15 rounds, 1 and 4
threads, with each change on its own) gave T 1.125 and 1.073 in Pyramid and K 1.037 and 1.026 in CharacterVirtual. Zolt
is now at least as fast as C++ in every scene and thread count within the noise, and 26% to 54% faster in
CharacterVirtual and Pyramid. Single runs vary by 5-29% on this machine ((max - min) / median); the VM ran on this host
type (2.1 GHz, 48 KB / 2 MB / 260 MB) for all of Phase 14.

Job profiles (`-t=4`, 500 steps, the median of 3 interleaved runs of Phase 13 and Phase 14; idle, wait and the short
idle spans in percent of the thread time, the island preparation and the final batch in percent of the wall time):

| Scene | Wall time (500 steps, profiled) | Idle | Wait | Idle spans < 50 us | Wakeups per worker and step | Island preparation (split) | Final batch |
|---|---|---|---|---|---|---|---|
| Pyramid | 2.84 s / 2.58 s | 3.6% / 4.3% | 10.7% / 11.5% | 0.59% / 0.65% | 8.7 / 8.7 | 7.1% / 8.3% | 1.8% / 2.0% |
| ConvexVsMesh | 0.88 s / 0.83 s | 7.6% / 6.8% | 0.0% / 0.0% | 3.65% / 4.01% | 8.8 / 8.8 | 3.4% / 3.4% | 4.7% / 4.8% |
| Ragdoll | 3.68 s / 3.63 s | 2.5% / 2.4% | 0.8% / 0.7% | 0.75% / 0.76% | 10.5 / 10.5 | 3.5% / 3.5% | 8.4% / 8.6% |
| HighSpeed | 1.65 s / 1.65 s | 14.4% / 14.7% | 0% / 0% | 1.38% / 1.43% | 10.0 / 10.0 | - | - |
| CharacterVirtual | 0.84 s / 0.81 s | 65.6% / 64.8% | 0% / 0% | 1.89% / 1.86% | 9.0 / 9.0 | - | - |

In Pyramid SolveVelocityConstraints takes 52.9% of the thread time instead of 58.4%, and the step 9.2% less wall time;
the island preparation takes about the same time (201 ms, then 213 ms), so its share grows. ConvexVsMesh's short idle
spans (3.65% / 4.01%) are again above the spin rule's 3% at 4 threads on this host (1.8% on Phase 13's last host): the
spin stays a candidate.

**Open, Phase 15 candidates.**
- LaneGroups memory: the block grows to the previous update's claims, at least to twice its size, and stays (6.1 MB in
  Pyramid: 1,596 groups, twice the first block of 798, for a peak of 1,011 claimed groups, 3.9 MB). A tighter growth, or
  giving memory back after quiet updates, would keep the gain at less memory.
- After T, FindCollisions is 71% of Pyramid's instructions (2.66e9 of 3.77e9, 0.977 of C++'s) and the contact solve
  0.84e9.
- The store forwarding failures (LS) are real in the model (44K per 2 HighSpeed updates) but did not show in the wall
  clock of this host; hardware counters (`ld_blocks.store_forward`) on a machine that exposes them would tell why.
- CharacterVirtual's gain is shape specific: a box, cylinder, convex hull or tapered shape, or an offset center of mass,
  reads one or two replay lines more.
- The spin before the futex sleep: ConvexVsMesh's short idle spans are 4.0% at 4 threads on this host.

Phase 15 took up the spin and the LaneGroups memory and profiled FindCollisions; its decision table says what became
of them.

### Phase 15: class A, measured first (spin before the sleep, LaneGroups memory) ✅

The candidates that Phase 14 left open, with the same method: a change keeps Jolt's results bit for bit (the parity
suite and the PerformanceTest hashes at every thread count), a go rule is fixed before the measurement and a keep rule
is measured on the final code. The host is Phase 14's type (2.1 GHz Xeon, 48 KB / 2 MB / 260 MB, 4 cores). It exposes
no hardware counters (no `perf`), so the store forwarding question (LS) stays open.

| Item | Go rule | Measured | Keep rule | Measured | Decision |
|---|---|---|---|---|---|
| P: spin before the futex sleep | idle spans < 50 us >= 3% of the thread time at 4 threads in a scene, and a prototype gives ConvexVsMesh at 4 threads >= 3% more steps/s than the same binary without the spin, no scene -3% | 3.15% / 3.34% / 3.19% in ConvexVsMesh (3 runs); 1,000 pause iterations (12-16 us): 1.036 (12 of 15 rounds, p = 0.035), lowest row 0.994 | ConvexVsMesh at 4 threads >= 1.03 against the same binary with `-spin_ns=0` in 30 rounds, no row below 0.97 with a significant sign test | 1.0300 (21 of 30, p = 0.043); lowest row 0.995 | done |
| M: LaneGroups memory | (no go measurement: one line) | | Ir of Pyramid, Ragdoll and ConvexVsMesh unchanged, no row below 0.99 with a significant sign test in 15 rounds | Ir within 0.003%; Pyramid 0.996 / 0.984 (p = 1.0 / 0.30), Ragdoll 1.021 / 1.003 at 1 / 4 threads | done |
| F: FindCollisions of Pyramid | a function whose instructions exceed Jolt's by >= 1% of the scene's | none: the job is 0.977 of Jolt's; EPAConvexHullBuilder 1.11e9 Ir (29% of the scene) against Jolt's 1.13e9 | | | no item |
| K2: character pair data for other shapes | a scene that shows the cost | PerformanceTest has none (its characters are capsules) | | | not done |

**P: the workers spin before they sleep.** A worker thread of JobSystemThreadPool that finds no job slept on the
semaphore at once, like Jolt's. The jobs of a step come in bursts a few microseconds apart, and a futex sleep and wake
up cost more than such a pause. Now the worker first spins for `spin_before_sleep_ns` (an option of `init`, 15 us by
default, 0 for Jolt's behavior) with the new `Semaphore.tryAcquire`. The spin counts iterations of the CPU's pause
instruction, calibrated when the threads start (the instruction takes 10 to 140 cycles depending on the CPU; 12-16 ns
here), and it is off when the pool has more threads (workers + 1) than the machine has CPUs: two prototype runs with 8
threads on these 4 cores were 2% and 9% slower with the spin. Only the moment a worker takes a job changes, never what
a job computes. `ZoltPerformanceTest -spin_ns=<ns>` sets the time. The go measurement used a prototype with 100, 300,
1,000 and 3,000 pause iterations: ConvexVsMesh at 4 threads 1.006, 1.051 (p = 0.12), 1.036 and 1.038 (both 12 of 15
rounds).

Steps per second, 30 interleaved rounds of the final binary without the spin (`-spin_ns=0`), with it (the default) and
of Phase 14's master (medians; the ratio is the median of the paired per-round ratios spin / no spin, with the rounds
the spin won and the p value of the sign test):

| Scene | Threads | No spin | Spin | Phase 14 | Spin / no spin |
|---|---|---|---|---|---|
| ConvexVsMesh | 2 | 346.9 | 346.9 | 343.4 | 0.999 (15/30, p = 1.00) |
| ConvexVsMesh | 4 | 542.5 | 559.8 | 537.2 | 1.030 (21/30, p = 0.043) |
| HighSpeed | 2 | 203.2 | 201.1 | 201.9 | 1.000 (15/30, p = 1.00) |
| HighSpeed | 4 | 289.3 | 288.3 | 287.4 | 1.004 (16/30, p = 0.86) |
| Ragdoll | 2 | 77.4 | 78.4 | 77.1 | 1.015 (19/30, p = 0.20) |
| Ragdoll | 4 | 129.7 | 129.7 | 129.4 | 1.008 (17/30, p = 0.59) |
| Pyramid | 2 | 125.7 | 125.3 | 127.5 | 0.995 (14/30, p = 0.86) |
| Pyramid | 4 | 189.2 | 189.7 | 188.8 | 0.999 (15/30, p = 1.00) |
| CharacterVirtual | 2 | 520.0 | 543.2 | 520.3 | 1.043 (22/30, p = 0.016) |
| CharacterVirtual | 4 | 549.3 | 566.7 | 556.1 | 1.028 (17/30, p = 0.59) |

The gain is small and only two rows are significant: ConvexVsMesh at 4 threads, which meets its rule at the limit, and
CharacterVirtual at 2 threads. The CPU time of a run (user + system) does not rise: the ratio spin / no spin of its
medians lies between 0.977 and 1.008. Job profiles of the final build at 4 threads (3 runs each, without / with the
spin): the idle spans under 50 us fall from 3.70% to 2.07% of the thread time in ConvexVsMesh, 1.34% to 0.57% in
HighSpeed, 1.68% to 0.81% in CharacterVirtual, 0.72% to 0.48% in Ragdoll and 0.62% to 0.32% in Pyramid (medians); the
wakeups per worker and step stay (8.7 to 10.6).

**M: the LaneGroups block grows to the demand plus a quarter.** Phase 14's block grew to the claims of the previous
update and at least to twice its size. Now an existing block grows to the claims plus a quarter (the first block is
still `laneGroupBound`). In 500 steps at 4 threads Pyramid keeps 1,308 LaneGroups (5.0 MB) instead of 1,596 (6.1 MB)
for at most 1,047 claimed in a step, in 3 growths instead of 2; Ragdoll 466 instead of 480, in 11 growths instead of 6;
ConvexVsMesh 41 instead of 64. A batch that finds no room in the update of a growth gathers with the same bits.
(The wall clock rows above were measured on a variant whose first block had the quarter too.)

**Open, Phase 16 candidates.**
- EPAConvexHullBuilder is 29% of Pyramid's instructions on both sides (Zolt: addPoint with its inlined findEdge 0.61e9,
  createTriangle 0.50e9): the box against box contacts of the pyramid go through EPA. Jolt has the same cost, so a gain
  needs a faster formulation with the same bits (Tier 2 lists box-box SAT, which is class B).
- The store forwarding failures (LS) still need a machine with hardware counters.
- The character pair data of other shapes needs a benchmark scene first.
- The spin's 15 us were chosen on one host type; a machine with more cores than this one (4) may want another value.

### Degenerate input (class C, after Phase 15) ✅

A scene file can hold odd numbers. Some of them reached places where Jolt writes past an array, dereferences null,
divides by 0 or asserts. No result changes where Jolt is defined: the parity suite and the PerformanceTest hashes are
the same, and so are the comparisons named below.

- **Convex hulls.** A point that sees a strip of more than 128 triangles no longer writes past a stack array (UB40 of
  [RemainingFeaturesArchitecture.md](RemainingFeaturesArchitecture.md) R20). Points that nearly lie in one plane no
  longer end a program that has asserts: every build mode gives the hull or the error of Jolt's release build, and an
  error where the faces stop being one closed surface (UB41, Jolt then uses freed memory or never returns). 38 million
  random clouds, most of them nearly flat or nearly on a line, give the bits of the C++ builder; 292 of them end with
  the new error.
- **Characters.** A steep contact normal without a horizontal length, a gravity without a length (UB42) and contacts
  with numbers that are not finite (UB43) no longer give NaN or a null pointer. A cylinder has a surface normal on its
  axis (UB44). In 300,000 random scenes of a character among one to four bodies of odd sizes, the 97 in 100 that meet
  none of these faults come out bit for bit as before. 54 of the others gave a velocity or a position of NaN, none
  does now.
- **Inertia of thin bodies.** `eigenValueSymmetric` checked its result against a fraction of each eigenvalue. The
  rounding of the large moments of a needle is more than such a fraction of its small one, so 999 in 1000 needles of
  10 to 100 m by 1 to 20 mm ended a program that has asserts. The check now measures against the largest eigenvalue.
  `MassProperties` compared the decomposition with a tensor that is not quite symmetric (its elements are sums over
  the faces of the hull). It now mirrors the tensor first. Only the asserts change, no result does.

Looked at and left as they are, because Jolt is defined there and a change is class B (it needs `-Djolt_compat` and
new golden hashes, see Phase 10):
- **The nodes of an emptied broad phase layer.** `BroadPhaseQuadTree.updatePrepare` skips trees without bodies, so a
  layer that lost all its bodies keeps its nodes. In a system for 4,096 bodies, 2,000 bodies that are added one by one
  and all removed again before every step end the program in the ninth round ("QuadTree: Out of nodes!"), 100 bodies
  in round 171. One body that stays in the layer prevents it, and so does `PhysicsSystem.optimizeBroadPhase` now and
  then (pinned by a BroadPhaseQuadTree test). An update that rebuilt such a tree would change the order of the hits in
  a layer that is filled again.
- **Flat hulls and needles.** The volume, center of mass and inertia of a hull are f32 sums over its faces. A flat
  hull has two faces back to back: when its plane is askew the sums are what the rounding leaves, a volume above or
  below 0 and a center of mass that can lie beside the hull (for 1 in 100 random outlines farther from the middle than
  every corner). Of needles that lie askew, 1 in 10 is off by more than a hundredth at 1 : 3200, and by a tenth at 1 :
  6400. There, 1 in 5 has a smallest principal moment of 0 or less, whose inverse is infinite or negative. A repair
  would sum in f64 from the mean of the corners, count each tetrahedron by its size and call a hull of two faces one
  without volume.
- **The inertia of light bodies.** `MotionProperties.setMassProperties` takes the inertia of a sphere with a radius of
  1 m for a body whose principal moments are below about 1e-6 kg m^2, for example a wire of a few grams. It hardly
  turns.

### Deferred / out of scope for now
- `Jolt/Compute/DX12`, `Jolt/Compute/VK`, `Jolt/Compute/MTL`: the GPU compute backends (and `ComputeSystem::mShaderLoader`).
  Zolt runs hair on the CPU backend (RemainingFeaturesArchitecture.md R21).
- `Jolt/Core/Profiler`: developer tooling, compiled out in the Distribution configuration.
- Samples, JoltViewer, TestFramework: application code; a Zig sample app may come later.
- A C API (`zolt.h`) for use from other languages.

### After the port
Idiomatic API layer, more performance work (Phase 10 lists what comes next), SIMD tuning
with `@Vector` widths, allocation strategy, and documentation.

## Syncing with upstream Jolt

The port tracks Jolt **v5.6.1 at commit `5830c34`**. To pick up upstream changes:
1. Merge upstream into this repository (the C++ stays authoritative).
2. `git diff 5830c34..<new> --stat -- Jolt UnitTests` lists the C++ files that changed;
   re-port the corresponding Zig files (`Progress.md` shows the mapping).
3. Update the tracked commit here and in `CLAUDE.md`, and the expected hashes in the table above
   from the new `determinism_check.yml`.
4. Run `python3 tools/gen_jolt_sources.py` (the C++ file list of the parity build) and
   `zig build parity`: the parity tests show which Zig code no longer matches the new C++.

## Session checklist (for Claude)

1. Read `CLAUDE.md`, `Docs/Zolt/PortingGuide.md` and this roadmap.
2. `python3 tools/port_status.py --next` to find ready files in the current phase.
3. Port file + tests, run `zig build test` in both precisions, `zig fmt`, regenerate `Progress.md`.
4. Add new conventions to the guide's rename table; commit per coherent unit.
