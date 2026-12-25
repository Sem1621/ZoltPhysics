# Zolt Porting Guide (C++ Jolt → Zig 0.17)

This is the rulebook for porting Jolt Physics to Zig. Follow it for every file so that the port
stays consistent, reviewable and **bit exact** with the C++ library. When a situation is not
covered here, pick the option closest to the C++ code, then add the rule to this file.

Contents:
1. [Goals](#1-goals)
2. [Workflow for porting a file](#2-workflow-for-porting-a-file)
3. [Layout and naming](#3-layout-and-naming)
4. [Functions, operators and overloads](#4-functions-operators-and-overloads)
5. [Types, memory and ownership](#5-types-memory-and-ownership)
6. [Polymorphism (virtual functions)](#6-polymorphism-virtual-functions)
7. [Templates and macros](#7-templates-and-macros)
8. [Floating point determinism](#8-floating-point-determinism)
9. [Threading](#9-threading)
10. [Tests](#10-tests)
11. [Zig 0.17 notes and pitfalls](#11-zig-017-notes-and-pitfalls)
12. [Rename table](#12-rename-table)

---

## 1. Goals

1. **Faithful port.** Same algorithms, same data structures, same order of floating point
   operations as Jolt. A Zolt simulation must produce the *same bits* as Jolt built with
   `CROSS_PLATFORM_DETERMINISTIC=ON`. The end-to-end acceptance test is reproducing the hashes
   in `.github/workflows/determinism_check.yml` (see [Roadmap](Roadmap.md)).
2. **Idiomatic where it is free.** Zig naming, explicit allocators, error unions instead of
   `Result<T>`, comptime instead of templates/macros. Never change behavior for idiom's sake.
3. **Traceable.** Every Zig file says which C++ files it ports. Doc comments are kept, so the
   Jolt documentation stays valid for Zolt.

## 2. Workflow for porting a file

1. Pick the next file from [Progress.md](Progress.md) / [Roadmap.md](Roadmap.md); its
   dependencies should already be ported (stub what is missing, see "Status" below).
2. Read the C++ with ISA branches stripped:
   ```sh
   python3 tools/strip_isa.py -D JPH_CROSS_PLATFORM_DETERMINISTIC Jolt/Math/Vec3.inl
   ```
   The portable fallback (`#else` of `JPH_USE_SSE` / `JPH_USE_NEON` / ...) defines the semantics
   (except in the rare places where it differs from the SSE path, see section 8 rule 11).
   Express it with `@Vector` operations rather than lane-by-lane loops.
3. Merge `X.h` + `X.inl` + `X.cpp` into `Zolt/<same dir>/X.zig`, starting with the header:
   ```zig
   //! Port of: Jolt/Math/Vec3.h, Jolt/Math/Vec3.inl, Jolt/Math/Vec3.cpp
   //! Status: complete
   ```
   `Status` is `complete` (everything ported), `partial` (some declarations missing; list them
   in a `//! Missing:` line) or `stub` (declarations only, so dependents can compile).
   `tools/port_status.py` reads these headers to generate `Progress.md`.
4. Register the file in `source_files` in `Zolt/zolt.zig` and re-export its public types there.
5. Port the matching tests from `UnitTests/` into `ZoltTests/` (see [Tests](#10-tests)).
6. Add parity tests (see [Tests](#10-tests)): every ported function that computes numbers gets
   compared bit for bit with the C++ library on many inputs.
7. Run `zig build test`, `zig build test -Ddouble_precision=true`, `zig build test -Doptimize=ReleaseFast`
   (see section 10), `zig build parity` (also with
   `-Ddouble_precision=true` when the file touches `Real` / `RVec3`), `zig build parity-check` (a filtered parity run
   compiles only the tests it runs),
   `zig fmt Zolt ZoltTests ZoltParity ZoltHelloWorld ZoltPerformanceTest build.zig build.zig.zon`,
   then `python3 tools/port_status.py --write` and `--check`.
   A file with `JPH_DEBUG_RENDERER` code (section 7) also needs `zig build check -Ddebug_renderer=true`,
   `zig build parity-check -Ddebug_renderer=true` and the filtered parity with `-Ddebug_renderer=true`.

## 3. Layout and naming

### Files

| C++                                    | Zig                                                |
|----------------------------------------|----------------------------------------------------|
| `Jolt/<Dir>/<Name>.h/.inl/.cpp`        | `Zolt/<Dir>/<Name>.zig` (one file)                 |
| `Jolt/Shaders/<Name>.hlsl` + `<Name>Bindings.h` (+ the helper header `<Name>.h`) | `Zolt/Shaders/<Name>.zig` (one file, its `//! Port of:` lists all of them). Shared shader headers (`ShaderCore.h`, `ShaderMath.h`, `HairStructs.h`, ...) are files of their own. See [RemainingFeaturesArchitecture.md](RemainingFeaturesArchitecture.md) R12 |
| `UnitTests/<Dir>/<Name>Test(s).cpp`    | `ZoltTests/<Dir>/<Name>Test(s).zig`                |
| `#include <Jolt/Math/Vec3.h>`          | `const Vec3 = @import("../Math/Vec3.zig").Vec3;`   |
| `namespace JPH`                        | the `zolt` module; public API re-exported flat in `Zolt/zolt.zig` |

Each Zig file is a *namespace* that holds the same declarations as the C++ header (a header
often has several classes), e.g. `Vec3.zig` declares `pub const Vec3 = extern struct {...}`.
Inside the library always import by relative path, never through `zolt.zig`.

### Identifiers

| C++                                   | Zig                                   | Example                                       |
|---------------------------------------|---------------------------------------|-----------------------------------------------|
| class / struct                        | same name                             | `BodyInterface` → `BodyInterface`             |
| `enum class EFoo { Bar }`             | `enum { bar }`, drop the `E`          | `EMotionType::Dynamic` → `MotionType.dynamic` |
| member function `GetFoo()`            | camelCase                             | `GetLinearVelocity` → `getLinearVelocity`     |
| static function `sFoo()`              | drop `s`, camelCase                   | `Vec3::sZero()` → `Vec3.zero()`               |
| member variable `mFoo`                | snake_case, drop `m`                  | `mLinearVelocity` → `linear_velocity`         |
| static member variable `sFoo`         | snake_case `pub var` (debug draw flags: RemainingFeaturesArchitecture.md R4) | `CharacterID::sNextID` → `CharacterID.next_id`; `MeshShape::sDrawTriangleGroups` → `renderer.flags.mesh_shape.draw_triangle_groups` |
| constant `cFoo` / `constexpr`         | snake_case `const`                    | `cLargeFloat` → `large_float`                 |
| parameter `inFoo`, `outFoo`, `ioFoo`  | snake_case, drop prefix (output containers that stay parameters keep `out_`: `out_vertices`; `io_` may stay when the plain name clashes with a local) | `inVelocity` → `velocity`                     |
| macro constant `JPH_FOO`              | snake_case `const`                    | `JPH_PI` → `math.pi`                          |
| type alias `using Foo = Bar`          | `pub const Foo = Bar;`                |                                               |

- A parameter may not shadow a declaration in Zig (e.g. a `set` parameter in a struct that has a
  `set()` method). Append `_value`: `sSelect(inNotSet, inSet, ...)` → `select(not_set_value, set_value, ...)`.
- Identifiers that are Zig keywords get a descriptive name, see the [rename table](#12-rename-table).
  Use `@"name"` only as a last resort.

## 4. Functions, operators and overloads

- **Operators** become methods:

  | C++              | Zig                         |
  |------------------|-----------------------------|
  | `a + b`          | `a.add(b)`                  |
  | `a - b`          | `a.sub(b)`                  |
  | `a * b`          | `a.mul(b)` (component wise) |
  | `a * s`, `s * a` | `a.mulScalar(s)`            |
  | `a / b`          | `a.div(b)`                  |
  | `a / s`          | `a.divScalar(s)`            |
  | `-a`             | `a.negate()`                |
  | `a += b`         | `a = a.add(b)`              |
  | `a == b`         | `a.eql(b)`, `!=` is `!a.eql(b)` |
  | `a[i]` (read)    | `a.getComponent(i)`         |
  | `a[i] = x`       | `a.setComponent(i, x)`      |
  | `M * v`          | `m.mulVec3(v)` / `m.mulVec4(v)`, `m.mul(m2)` for matrices |
  | `ostream <<`     | `pub fn format(self, writer: *std.Io.Writer) std.Io.Writer.Error!void` (print with `{f}`) |

  Keep the operand order of the C++ expression; it matters for floating point (see section 8).
- **Overloads** get distinct names with a suffix describing what differs: `mulScalar`,
  `fromVec3`, `fromVec3W`. Constructors: the primary one is `init`, others are `fromX`.
- **Default arguments**: trailing parameters with defaults become a final anonymous options struct
  with the same defaults. Callers pass `.{}` or override by name:
  ```zig
  pub fn isClose(self: Vec3, other: Vec3, opts: struct { max_dist_sq: f32 = 1.0e-12 }) bool
  // a.isClose(b, .{})   a.isClose(b, .{ .max_dist_sq = 1.0e-6 })
  ```
- **Out parameters**: one out parameter → return value. Several → return a named struct
  (`Vec4.sinCos() SinCos{ .sin, .cos }`). In/out (`io`) parameters and large outputs that are
  filled incrementally → pointer parameter.
- **const methods** take `self: T` for small value types (vectors, IDs) and `self: *const T`
  for everything else. Mutating methods take `self: *T`.
- **`inline`**: do not mark functions `inline` by default, even when Jolt uses `JPH_INLINE`.
  LLVM inlines small functions in release builds anyway, and Zig only type-checks an inline
  function where it is called, which hides compile errors in code without tests. Use `inline`
  only when needed for comptime (e.g. `inline for` over comptime data) or when a measurement
  shows it helps.
- `[[nodiscard]]`: nothing to do, Zig already refuses to ignore return values.

## 5. Types, memory and ownership

### Primitive types

| C++                                  | Zig                                         |
|--------------------------------------|---------------------------------------------|
| `uint8/16/32/64`, `int8/16/32/64`    | `u8/u16/u32/u64`, `i8/i16/i32/i64`          |
| `uint` / `int`                       | `u32` / `i32` (use `u32`/`usize` for values that are only ever non-negative indices) |
| `size_t`                             | `usize`                                     |
| `float` / `double`                   | `f32` / `f64`                               |
| `Real`, `RVec3`, `RMat44`            | `Real`, `RVec3`, `RMat44` from `Math/Real.zig` (switch on `-Ddouble_precision`) |

Code that uses `RVec3` / `RMat44` must compile in both precisions, but the mixed-type overloads
have different names (`DMat44 * DVec3` is `mulDVec3`, `Mat44 * Vec3` is `mulVec3`). Use the
precision independent spellings, which exist on both types: `RMat44.mulRVec3`,
`multiply3x3RVec3`, `preTranslatedRVec3`, `postTranslatedRVec3`, and `RVec3.addVec3` /
`subVec3` for `RVec3 +/- Vec3`. Add new ones the same way (a `pub const xRVec3 = ...;` alias on
both types) when porting code needs them.
| `nullptr`                            | `null` (with `?*T`)                         |

### Value types and layout

- Plain data that Jolt copies by value (Vec3, AABox, BodyID, ...) is a `struct`. Use
  `extern struct` when layout matters: SIMD types, data that is hashed/streamed as bytes,
  data shared with GPU code. Uninitialized C++ values (`Vec3 v;`) become `var v: Vec3 = undefined;`.
- **Large values.** A value with comptime-known fields (`.empty`, `.{}`, a field default) is one constant in Zig
  0.16. Its `undefined` bytes are part of that constant, so storing it writes the whole object: a `memset` or a copy
  from read-only data. Only a plain `var x: T = undefined;` costs nothing. Jolt's constructors set only the headers
  (`StaticArray()` sets only `mSize`). Before Phase 10 such fills were 80-96% of Zolt's instructions in some scenes.
  So for a value over 256 bytes (a large `StaticArray` too) in code that runs per step, per body, per contact or
  per query:
  - give the field no default, and do not use `.empty` or `.{}`;
  - build it in place: `var x: T = undefined;` and then `x.clear()` or `x.init(...)`, a literal that names the
    buffer (`StaticArray.init()`, which only sets `len`), or `fn init(self: *T, ...)`. A default constructed
    `StaticArray<Vec3, N> a;` becomes `var a: StaticArray(Vec3, N) = .init();`. An in-place init must set every
    field that had a default (headers, flags, counters, base fields). Only the large buffers stay undefined;
  - do not return it by value from a function that fills it, and do not copy it whole: copy the used elements
    (`assign`), and add an element in place (`addOne`).

  Swap with `Core.swap`, not `std.mem.swap`, which swaps byte by byte. This holds for all library code. A small
  value (`StaticArray(Vec3, 4)`) may use `.empty`: its fill is cheap. Setup code may use `.empty` too: the creation
  and teardown of a system, a shape or a constraint, such as `var pool: JobSystemThreadPool = .empty;` (see
  Allocation). For a `StaticArray`, `.init()` is the better default everywhere.

  `zig build codegen-check` fails on a large fill, a large copy from read-only data or a `std.mem.swap` in the
  library code of ZoltPerformanceTest, also where LLVM inlined it into the test program. The setup sites that may
  stay are listed in `ALLOW` in `tools/check_codegen.py`. `zig build perf-budget` compares the instruction counts
  with C++ ([Roadmap.md](Roadmap.md), Phase 10).
- `static_assert(sizeof(X) == N)` → `comptime { std.debug.assert(@sizeOf(X) == N); }`.
- **Line pinned layouts (class A speed work, Roadmap Phase 14, layout only).** Where a hot loop reads a few members of
  many objects that do not stay in the L1 cache between two visits, each cache line that one visit touches is a miss,
  so the cost is the number of distinct lines per object, not the instructions. CharacterVsCharacterCollisionSimple
  reads 9 lines of every other character per query in Phase 13's layout, 6 in single precision after Phase 14
  (CharacterBoundsCache.zig, Layout). Zig's auto layout of a plain struct does not keep declared neighbours together,
  so such a layout is built and pinned explicitly:
  - The members that the loop reads go into an extern struct with a fixed field order, one per precision when RVec3
    changes their sizes (`SingleLayout`, `DoubleLayout`), with comptime asserts on their offsets.
  - The owner holds that block `align(64)`. Zig's auto layout puts the most aligned field first, so an `align(64)`
    field moves to offset 0 and the owner becomes 64 byte aligned. `allocator.create`, a struct field and a stack
    variable honour that; temp memory (16 / 32 byte aligned blocks, section 9) cannot hold such an owner.
  - The owner's other members follow the block in Zig's order, so the size of the block decides where they land.
    Padding in the block (`reserved`) picks the size so that the members read together share lines (CharacterVirtual's
    rotation, position and shape offset in one line, the block's tail on the line of CharacterBase.up).
  - The owner pins the offsets of every member that the loop reads in a comptime block next to the list of what the
    loop reads and in which lines, guarded by `@sizeOf(usize) == 8` and per precision. A test counts the lines per
    case (CharacterBoundsCacheTests, "the cache lines that a rejected pair reads"), and another one checks the
    alignment of created, embedded and stack objects at run time.
  - The gain depends on what the loop reads: in CharacterBoundsCache the replay head of a sphere or a capsule fits in
    the line after the key, a tapered capsule or a transformed tail (box, cylinder, convex hull) reads one line more,
    and OffsetCenterOfMassShape addends one or two more.
  - Re-tuning: a pinned assert fails when a member is added or moved, or when a compiler orders the fields
    differently. Print the offsets (`@offsetOf` in a test), list the lines that the loop reads, move the padding or
    the field order of the block until the line count is back, update the asserts and the line count test, and
    measure the L1 misses per iteration with callgrind at the fixed geometry of `perf_budget.py --cache-sim` and at a
    32 KB L1 (`--D1=32768,8,64`).
- **`loadFloat3Unsafe` reads 16 bytes**, like Jolt's `sLoadFloat3Unsafe`. The 4 bytes after the `Float3`
  must belong to the same object. A `Vec3` / `Quat.loadFloat3Unsafe` call may read a struct member that a
  comptime `std.debug.assert(Vec3.canLoadFloat3Unsafe(T, "member"))` at the struct covers (see
  `Sphere.zig`), or an array with one spare element at the end. Anywhere else (a local variable, the
  last element of an array or a buffer) use `loadFloat3Safe`. Both give the same bits.
- **Bit flags.** Public bit flag enums (`EAllowedDOFs`, `EStateRecorderState`, `EPhysicsUpdateError`) become
  `packed struct(uN)` with one `bool` per bit in Jolt's bit order. Jolt's named combinations become decls
  (`AllowedDOFs.all`, `AllowedDOFs.plane_2d`, `StateRecorderState.all`), and a comptime block checks the bits against
  Jolt's values. Private flag enums that Jolt changes with atomic or / and (`Body::EFlags`,
  `CachedManifold::EFlags`) become integer constants in a `Flags` namespace on an atomic field of Jolt's width
  (`flags: std.atomic.Value(u8)` for `Body`, `std.atomic.Value(u16)` for `CachedManifold`), changed with `fetchOr` /
  `fetchAnd`.
- **Enums read from a stream.** An `enum class` (its underlying type is fixed, `int` unless given) whose value the
  binary state restores (`EConstraintSpace`, `ESpringMode`, `EMotorState`, `ESwingType`,
  `EPathRotationConstraintType`) becomes a non-exhaustive Zig enum of that width (`enum(i32) { ..., _ }`): the stream
  can hold any value. Code that switches on it handles the unknown values as Jolt's comparisons do
  (`mSwingType == ESwingType::Cone` makes every other value Pyramid), never with `unreachable`.

### Allocation

- There is no global allocator. Anything that allocates takes a `std.mem.Allocator`
  (named `allocator`), either per call or once in `init` (stored in the struct when `deinit`
  needs it). Jolt's `Allocate` / `Free` / `AlignedAllocate` hooks and `JPH_OVERRIDE_NEW_DELETE`
  disappear.
- Construction/destruction: `T.init(...) T` / `T.init(allocator, ...) !T` with `deinit(self: *T)`
  for values; `T.create(allocator, ...) !*T` with `destroy()` for heap objects.
- Types that hand out pointers to themselves during construction (worker threads, jobs that store
  the job system) cannot be returned by value. They have a default constructed `pub const empty`
  and initialize in place: `var pool: JobSystemThreadPool = .empty; try pool.init(allocator, io, ...)`
  (Jolt's default constructor + `Init`). Document that they must not be moved after `init`. The `.empty` fills
  the whole object (8,640 bytes for the pool), which is fine at setup ("Large values").
- `TempAllocator` is ported as its own type (it is a stack allocator with LIFO semantics), and
  additionally exposes a `std.mem.Allocator` interface for use with std containers.
- Jolt's typed temp blocks (`T *p = (T *)inTempAllocator->Allocate(n * sizeof(T))` ... `inTempAllocator->Free(p,
  n * sizeof(T))`, also `Array<T, STLTempAllocator<T>>` that is resized once) become `TempArray(T)`
  (`Core/TempAllocator.zig`): `x = try .alloc(temp_allocator, n)` and `x.free(temp_allocator)`. An empty `TempArray`
  means "nothing allocated" (the allocation failed, was skipped, or had size 0) and its `free` does nothing. Members
  start as `.empty`, so every free stays at Jolt's position and is never skipped, and the blocks that were allocated
  are always freed in LIFO order, also after an allocation failed. Temp blocks are only `rvector_alignment` (16 / 32
  bytes) aligned: nothing that lives in temp memory may use `align` above 16 (see section 9 for padded atomics).
- `JPH_STACK_ALLOC(n)` (alloca): use a fixed size array when `n` is comptime known, otherwise a
  fixed stack buffer with an asserted upper bound (see `Math/GaussianElimination.zig`), or the
  `TempAllocator` when the size is unbounded. Zig has no alloca. An unbounded `JPH_STACK_ALLOC` in a function
  without a `TempAllocator` (`SkeletonMapper::LockAllTranslations`, `RagdollSettings::CreateRagdoll`,
  `Ragdoll::AddToPhysicsSystem` / `RemoveFromPhysicsSystem`) allocates with the allocator of the object that owns the
  function (a RefTarget keeps its allocator), frees it before returning, makes the function return `Allocator.Error`
  and is listed in the file header.
- Allocation failure is an error (`error.OutOfMemory`), never ignored. Where Jolt returns a
  `Result<T>` or an error string, return `!T` with a specific error set; keep Jolt's message text
  in a doc comment or log it with `std.log`. **Exception:** Jolt's cached and copied results
  (`ShapeResult`, `PhysicsMaterialResult`, `GroupFilterResult`, ...) stay values of
  `Core/Result.zig`'s `Result(T)` with Jolt's exact error texts (tests compare them); only
  allocation failure is a Zig error, and it is never cached.
- Jolt's soft errors stay values (`EPhysicsUpdateError` flags, `bool` returns, null pointers, invalid IDs). Where Jolt
  crashes instead of reporting an error (`std::abort`, "QuadTree: Out of nodes!", no free barrier), Zolt calls
  `@panic` with Jolt's text.
- **Out of memory inside jobs** (the physics update, [SimulationArchitecture.md](SimulationArchitecture.md) D4, D5):
  - A job cannot return an error. An allocation failure inside a job is latched in the update context
    (`context.setOutOfMemory()`), and `update` returns `error.OutOfMemory` after the barrier.
  - A job body that allocates is a literal port that returns `Allocator.Error!void` and uses `try`. Its closure
    wraps it and then does the lambda's bookkeeping unconditionally:
    `if (!c.isOutOfMemory()) c.physics_system.jobFoo(c, s) catch c.setOutOfMemory();` followed by the
    `removeDependency` calls. A poisoned job skips its work and its allocations, but always does its frees, its
    commits and its dependency bookkeeping, so the barrier always drains. Jobs that carry protocol in their body
    (BroadPhasePrepare, FindCollisions, ...) check the latch themselves (table in D5).
  - Check the latch only at job entry or before a claim (an atomic batch counter, a queue read, an island claim),
    never between a claim and its completion: other jobs may wait for the claimed work.
  - A job that cannot be created from inside a job (`createJob` returns `error.OutOfMemory` in
    `TrySpawnJobFindCollisions`, `FindCCDContacts`) is not an error: undo the claim and the dependencies, the
    running jobs do the work. Results do not change. PostIntegrateVelocity removes the ResolveCCDContacts and
    ContactRemovedCallbacks dependencies of every FindCCDContacts job it could not create. When it could create none,
    no running job processes the CCD bodies, so PostIntegrateVelocity does the FindCCDContacts work itself (the jobs
    that were created take bodies until `next_ccd_body` runs out).
  - A failure while the job graph is built has no side effects, because the root jobs of the first step wait behind
    a start gate (one extra dependency, removed after the graph is complete) and no job has run yet.
  - Contract after `error.OutOfMemory` from a job: the state is mid-step but memory safe (no lock held, nothing
    leaked, the temp allocator is empty). The caller restores a saved state or deinits the system, and the doc
    comment of the function says so. Only a failure before any job ran leaves the state unchanged.
- Placement new into a caller-owned buffer (`SupportBuffer`, `GetTrianglesContext`) uses
  `Core/PlacementBuffer.zig`: `emplace(T)` checks size and alignment at compile time and the object is
  initialized in place (no copy of large objects, self-referencing objects work).
- Tables that Jolt builds in static initializers (the unit sphere triangles, the box triangles, the
  collision dispatch tables) are comptime constants with the same bits.

### Rule M: no writes through `*const`

Zig marks every `*const T` parameter `readonly` for LLVM, also at calls through vtable function
pointers, and optimized builds really drop writes made through a pointer obtained from it with
`@constCast`. A C++ `mutable` member or `const_cast` write therefore becomes a mutable receiver
(`ShapeSettings.createShape(self: *ShapeSettings, ...)` writes its cache), a mutable pointer passed
separately (`opts.shape_filter: ?*ShapeFilter` at the query entry points that set `body_id2`), or
state behind a pointer field. The only exceptions are the `RefCount` atomics (`addRef` / `release`
through `*const`) and `release()` destroying the object after its last reference. Every Phase 4+ test
suite also runs with `-Doptimize=ReleaseFast`, where such bugs show.

Phase 5 adds no exception, only these patterns ([SimulationArchitecture.md](SimulationArchitecture.md) section 0):
- A C++ `mutable` mutex or lock that const functions lock goes in a heap block `mutable_fields: *MutableFields`,
  allocated in `init`. The const functions then keep their `*const` receivers (`BodyManager.getNumBodies`,
  `lockAllBodies`, `saveState`, the broad phase queries). Never make a query receiver mutable to lock a mutex.
- A `const_cast` of a `LockFreeHashMap` find result (`const_cast<MKeyValue *>(mCachedManifolds.Find(...))`) becomes
  `findMut(key, key_hash)`, which takes a mutable map.
- Jolt's `Body &` references to `Body::sFixedToWorld` become `Body.fixedToWorld()`: a `*Body` to a constant in
  read-only memory, the one audited `@constCast` of Phase 5. Nothing writes through it (every write path of the
  solver first checks the motion type), and a stray write, such as a user's `setUserData` on it, faults instead of
  silently changing state that all physics systems share.

### Containers

| C++ (Jolt)                       | Zig                                                                   |
|----------------------------------|-----------------------------------------------------------------------|
| `Array<T>`                       | `std.ArrayList(T)` (unmanaged in 0.16: pass the allocator to every mutating call) |
| `StaticArray<T, N>`              | port of `Core/StaticArray.h` (std has no BoundedArray anymore). The default constructor is `.init()`, not `.empty` (see "Large values") |
| `UnorderedMap`, `UnorderedSet`, `HashTable` | port of Jolt's `Core/HashTable.h` when iteration order can affect results, otherwise `std.HashMapUnmanaged`: `UnorderedMap(Key, Value, .{})`, `UnorderedSet(Key, .{})`, the `Hash` / `KeyEqual` template arguments become `HashTableOptions(Key){ .hash, .key_equal }` |
| `QuickSort`, `InsertionSort`     | ports of `Core/QuickSort.h` / `Core/InsertionSort.h` (std::sort / std.sort orders differ, which breaks determinism for equal keys) |
| `String`, `string_view`          | `[]const u8` (owned strings: `[]u8` + allocator)                      |
| `std::pair<A, B>`                | named struct                                                          |
| `std::function`                  | function pointer + `*anyopaque` context, or a comptime `anytype` callback when the call site is static. When the function is stored (a job's function, a thread init/exit callback): an inline closure like `JobSystem.JobFunction` / `JobSystemThreadPool.InitExitFunction`. `JobFunction.init(comptime function, args_tuple)` stores a copy of the arguments (at most 4 words and at most `usize` aligned, checked at compile time; capture larger or more aligned data by pointer) and never allocates. A lambda capture becomes the tuple: by reference → a pointer, by value → a copy (`[&values, i] { ... }` → `.init(f, .{ &values, i })`) |
| iterator pairs `(inBegin, inEnd)` | a slice; comparators follow std.sort: `context` + `lessThan(context, a, b)` (see `Core/QuickSort.zig`) |

Container methods use the std.ArrayList names, for `std.ArrayList` and Zolt's own array-like
containers alike (the hash containers are below): `push_back` → `append`, `pop_back` → `pop`,
`size()` → `.len` / `.items.len`, `empty()` → `len == 0` / `isEmpty()`, `erase(it)` →
`orderedRemove(i)`, `reserve` → `ensureTotalCapacity`, `clear` → `clearRetainingCapacity`
(ArrayList) / `clear` (StaticArray), `back()` → `getLast()` (ArrayList) / `back()` (StaticArray), `begin()`/`end()`/`data()` → `.items` / `slice()`.

The hash containers (`HashTable`, `UnorderedMap`, `UnorderedSet`, see `Core/HashTable.zig`) follow the std hash
map names instead: `size()` → `count()`, `empty()` → `isEmpty()`, `reserve` → `ensureTotalCapacity`,
**`clear()` → `clearAndFree(allocator)`** (Jolt's `clear` frees the buckets; do not use `clearRetainingCapacity`
for it: the bucket count decides where elements land and therefore the iteration order),
`ClearAndKeepMemory()` → `clearRetainingCapacity()`, `operator[]` → `getOrPutValue(allocator, key, default)`,
`try_emplace` → `tryEmplace`, const `find` → `find` (`?*const KeyValue`, null is `end()`), non-const `find` →
`findPtr`, `erase(it)` → `eraseByPtr(ptr)`, `it.mIndex` → `indexOf(ptr)`, `begin()`/`end()` loops →
`iterator()` / `constIterator()` with `next()`, `std::pair` `first` / `second` → `KeyValue{ .key, .value }`.
Copies (`clone` / `assign`) are bitwise: values that own memory must be duplicated by the caller.

### Reference counting

`RefTarget<T>` / `Ref<T>` / `RefConst<T>` keep Jolt's intrusive reference count, but without RAII
(implemented in `Core/Reference.zig`):
- the target embeds `ref_count: RefCount` and declares `addRef()` / `release()`; `release()`
  destroys the object when `self.ref_count.release()` returns true (see the example at the top of
  `Core/Reference.zig`). Memory orders are Jolt's (`.monotonic` add, `.acq_rel` release);
- a `Ref<T>` / `RefConst<T>` member becomes `Ref(T)` / `RefConst(T)`: `init(ptr)` / `set(ptr)` add a
  reference like the C++ constructor / assignment, and the owner calls `deinit()` where the C++
  destructor would run. Raw pointers stay raw (`*T`) where Jolt uses raw pointers;
- `new Foo(...)` assigned to a `Ref` becomes `Foo.create(allocator, ...)` (refcount 0) followed by
  `Ref(Foo).init(ptr)`; the object keeps its allocator to destroy itself. Pattern A roots
  (`Shape`, `ShapeSettings`, `PhysicsMaterial`, `GroupFilter`) store `ref_count` and the
  `allocator` in the root; `release()` calls the generated `destroy` (the `destruct` chain, derived
  first, then the free with the root's allocator);
- an object on the stack or embedded in another object is `init(...)` + `setEmbedded()` (before
  references are taken) + `deinit()` (asserts that no references are left);
- read-only constants that Jolt keeps in a global (`PhysicsMaterial::sDefault`, the dummy `EmptyShape` of
  `Body::sFixedToWorld`) are comptime constants with `is_static = true` (`PhysicsMaterial.is_static`,
  `Shape.is_static`, built with `PhysicsMaterialSimple.initStatic` / `EmptyShape.initStatic`): they are never
  reference counted, so nothing mutable is global, and `RefConst(...).init` on them is legal;
- a concrete class has no `addRef` / `release` of its own: Jolt's `RefConst<SphereShape>` is
  `RefConst(Shape)` plus the checked `shape.cast(SphereShape)`.

### Geometry conventions

- **Vertex arrays.** Jolt's `VERTEX_ARRAY` template parameter (a `StaticArray<Vec3, N>` or an
  `Array<Vec3>` that a function appends to) becomes `out_vertices: anytype`, accessed through
  `Geometry/VertexArray.zig`: pass a `*StaticArray(Vec3, N)` (no allocator, the error set is empty) or a
  `VertexArrayList{ .allocator, .list }` for an `std.ArrayList(Vec3)`. Such functions return
  `VertexArray.Error(@TypeOf(out_vertices))!void`; read-only arrays are plain `[]const Vec3` slices.
- **Convex objects** (GJK / EPA): any type with `getSupport(self, direction: Vec3) Vec3` and optionally
  `getSupportingFace(self, direction, out_vertices)`, passed by pointer as `anytype`. The wrappers of
  `Geometry/ConvexSupport.zig` (`TransformedConvexObject(T)`, `AddConvexRadius(T)`,
  `MinkowskiDifference(A, B)`, ...) store `*const` pointers like Jolt's const references, so the
  wrapped objects must outlive them.
- Types that are written into buffers or passed to C++ as raw memory (`IndexedTriangle`, the AABB tree
  codec headers, EPA's triangle blocks) are `extern struct`s in C++ field order with a comptime size
  check.

### Strings, I/O and logging

- `Trace(fmt, ...)` → `std.log.scoped(.zolt).info/warn(...)`; applications control output via
  `std_options.logFn`.
- `StreamIn` / `StreamOut` are interfaces (pattern B, `Core/StreamIn.zig` / `Core/StreamOut.zig`);
  `StreamInWrapper` / `StreamOutWrapper` adapt a `*std.Io.Reader` / `*std.Io.Writer` (flush the
  writer yourself). The `Read`/`Write` overloads become one `read(&value)` / `write(value)` that
  dispatches at comptime (Vec3 = 12 bytes, DVec3 = 24, DMat44 = 72, everything else raw bytes,
  which must be trivially copyable: extern/packed structs, no pointers, checked at compile time).
  Reads keep the in/out parameter, because a validating `StateRecorder` compares with the current
  value. Arrays and strings: `readArray` / `readString` / `readArrayWith` and `writeArray` /
  `writeString` / `writeArrayWith`.
- Jolt's `String` results (`ConvertToString`, `StringFormat`, ...) become owned `[]u8` returned
  from a function that takes the allocator. `StringFormat` takes a Zig format string, not printf.
- Text that Jolt streams through `std::ostream` (`<< float`, the `operator<<` of the Math types,
  error texts built with `%g`) must use `StringTools.cppFloat` (`{f}`), never Zig's `{d}`:
  `std::ostream` prints floats with precision 6 and `%g` rules, which `{d}` (shortest round trip)
  does not. `writeFloatPrecision` is the `%.*g` variant. NaN prints as `nan` / `-nan` like glibc.
- Text that Jolt formats with printf's fixed notation (`StringFormat("%.2f", value)`, the draw texts) uses
  `StringTools.cppFixed(value, 2)` (`{f}`) or `writeFloatFixed`: the exact decimal expansion rounded half to even, like
  glibc ([RemainingFeaturesArchitecture.md](RemainingFeaturesArchitecture.md) R7).

## 6. Polymorphism (virtual functions)

Use one of two patterns. Both keep Jolt's ability to add user-defined subclasses.

**A. Class hierarchies with data in the base class** (`Shape`, `ConvexShape`, `ShapeSettings`,
`CollisionCollector`, `ShapeFilter`, `PhysicsMaterial`, `GroupFilter`, `Constraint`, `BroadPhase`,
...): the root holds `vtable: *const VTable` plus its data; each derived struct embeds its parent as
the field `base` (one level per C++ class). The machinery is `Core/Virtual.zig` (imported as
`virtual`); the complete rules and examples are in
[CollisionArchitecture.md](CollisionArchitecture.md) (D1, D2), in short:
- a class that adds virtual functions has a `VTable` whose first field is its parent's vtable
  (`ConvexShape.VTable { base: Shape.VTable, getSupportFunction }`); the constructor of the
  introducing class builds the table of the most derived type with `virtual.make` /
  `virtual.vtablePtr(VTable, T)`;
- a concrete class lists its C++ `override`s in `pub const overrides = .{ .castRay, ... }` (top-level
  `pub fn`s); an abstract class keeps the bodies of its virtual functions in `pub const impl = struct
  { ... }`. A missing pure virtual, an unlisted, private or misspelled override and a wrong signature
  are compile errors; overrides of a concrete parent are inherited like in C++;
- a virtual call is the dispatcher of the introducing class (`shape.castRay(...)`); C++ `Base::Foo()`
  is `Base.impl.foo(&self.base, ...)` (abstract base) or `self.base.foo(...)` (concrete base); a
  static `self.foo()` only in `final` classes;
- `deinit` (destructor chain over each level's `destruct`) and `destroy` (`delete this`) are
  generated entries; per-class constants (`rtti`) are data entries;
- casts: `virtual.upcast` / `virtual.downcast`, and checked casts such as `shape.cast(SphereShape)`;
- a root without `ref_count` (`BroadPhaseQuery` → `BroadPhase` → `BroadPhaseQuadTree`, which Jolt deletes through a
  plain pointer) is owned through a plain pointer and freed with the generated `destroy`: `delete mBroadPhase` is
  `self.broad_phase.base.destroy()` (`destroy` checks the reference count only when the root has one).

**Closed sets of `final` classes.** When Jolt has a fixed set of `final` implementations and nothing else derives from
the base (`BodyLockInterface` with `BodyLockInterfaceNoLock` and `BodyLockInterfaceLocking`), the base may be a tagged
struct instead: a `kind` field, one constructor per C++ class (`initNoLock` / `initLocking`) and functions that switch
exhaustively over the kind, with the C++ class bodies side by side in the switch prongs. Users cannot add
implementations, so no vtable is needed.

**B. Pure interfaces / listeners** (`ContactListener`, `BodyActivationListener`,
`BroadPhaseLayerInterface`, `ObjectLayerPairFilter`, `JobSystem`, ...): a type-erased fat pointer
like `std.mem.Allocator`, with a vtable generated at comptime from any implementation type.
Optional virtuals (with an empty/default C++ body) are nullable entries, so implementations only
declare the callbacks they need:
```zig
pub const ContactListener = struct {
    ptr: *anyopaque,
    vtable: *const VTable,

    pub const VTable = struct {
        onContactAdded: ?*const fn (ptr: *anyopaque, body1: *const Body, body2: *const Body) void = null, // null = Jolt's default (empty) implementation
    };

    /// Wrap any `*T` that declares some of the callbacks
    pub fn init(impl: anytype) ContactListener {
        const T = @typeInfo(@TypeOf(impl)).pointer.child;
        const gen = struct {
            // Thunks need their own names: Zig forbids shadowing `onContactAdded` of the outer struct
            fn onContactAddedThunk(ptr: *anyopaque, body1: *const Body, body2: *const Body) void {
                const self: *T = @ptrCast(@alignCast(ptr));
                self.onContactAdded(body1, body2);
            }
            const vtable: VTable = .{
                .onContactAdded = if (@hasDecl(T, "onContactAdded")) onContactAddedThunk else null,
            };
        };
        return .{ .ptr = impl, .vtable = &gen.vtable };
    }

    pub fn onContactAdded(self: ContactListener, body1: *const Body, body2: *const Body) void {
        if (self.vtable.onContactAdded) |f| f(self.ptr, body1, body2);
    }
};
```

Exception: a pure interface whose identity is its address uses pattern A (the implementation embeds
`base: Iface`, which holds the vtable, and hands out `*Iface`), because a fat pointer does not fit in
the atomic integer Jolt stores it in. Example: `JobSystem.Barrier` (a `Job` keeps its barrier in a
`std.atomic.Value(usize)`), implemented by `JobSystemWithBarrier.BarrierImpl`.

**Visitors / templated callbacks** (`template <class Visitor> void Walk(Visitor &)`) become
`anytype` parameters, which keeps static dispatch like the C++.

## 7. Templates and macros

| C++                                         | Zig                                                         |
|---------------------------------------------|-------------------------------------------------------------|
| `template <class T> class Foo`              | `pub fn Foo(comptime T: type) type { return struct {...}; }` |
| `template <int N> void f()`                 | `fn f(comptime n: i32) void` (or `comptime_int`)            |
| `Swizzle<SWIZZLE_Y, SWIZZLE_X, ...>()`      | `.swizzle(.y, .x, ...)` (comptime enum parameters)          |
| `JPH_ASSERT(x)` / `JPH_ASSERT(x, "msg")`    | `std.debug.assert(x)` (keep the message as a comment)       |
| `JPH_ASSERT(false)` on a path that release builds can reach and handle (e.g. "too many iterations", then `return false`) | `if (Core.enable_asserts) @panic("msg");` followed by the release behavior: `assert(false)` is undefined behavior in ReleaseFast |
| `JPH_ASSERT(cond)` that valid or degenerate input can violate, after which Jolt's release build just continues (e.g. near-zero vectors in EPA, an empty mesh) | `if (Core.enable_asserts) std.debug.assert(cond);` so that ReleaseFast keeps Jolt's release behavior instead of undefined behavior; comment why. When the input is data that a program loads (the points of a convex hull), leave the assert out and keep the comment: every build mode then gives Jolt's release result or an error (`ConvexHullBuilder.initialize`) |
| one of the two rows above, when a test expects the assert to fail (Jolt's `ExpectAssert`, or a test of Jolt's release behavior) | a recoverable assert, one line at its site: `if (Core.enable_asserts) Core.assertRecoverable(cond, "msg", @src());` or `if (Core.enable_asserts) Core.assertFailed("msg", @src());` (the message is Jolt's, else the C++ expression). It asks the installed assert handler: without one it panics as before, with one that returns false the code continues like Jolt's release build. Convert only an assert that a test expects, and only when the code after it has no Zig safety check that Jolt's release build passes; otherwise it stays a panic and the test stays skipped with the reason. See [RemainingFeaturesArchitecture.md](RemainingFeaturesArchitecture.md) R8 |
| `JPH_IF_ENABLE_ASSERTS(x)`                  | `if (Core.enable_asserts) { x }`                            |
| members (and `thread_local` state) that only exist with `JPH_ENABLE_ASSERTS` | typed `void` without asserts: `cached_motion_type: if (Core.enable_asserts) MotionType else void = if (Core.enable_asserts) .static else {}`, so the compiler proves they cannot influence release results |
| `JPH_IF_DEBUG(x)` / `#ifdef JPH_DEBUG`      | `if (builtin.mode == .Debug)`                               |
| `#ifdef JPH_DOUBLE_PRECISION`               | `if (Core.double_precision)` (comptime known)               |
| `#ifdef JPH_USE_FMADD`                      | `if (Core.use_fmadd) <Jolt's branch> else <the other branch>` (`-Dfma`). Only Jolt's 8 sites have it, see section 8, rule 2 |
| `#ifdef JPH_DEBUG_RENDERER`                 | `Core.debug_renderer` (`-Ddebug_renderer`): members `if (Core.debug_renderer) T else void`, virtuals `virtual.OptionalVirtual(Core.debug_renderer, *const fn ...)`, functions and overrides `pub const draw = if (Core.debug_renderer) drawImpl else {};`, `JPH_IF_DEBUG_RENDERER(x)` at a call site `if (Core.debug_renderer) x else {}`. Rules and recipe: [RemainingFeaturesArchitecture.md](RemainingFeaturesArchitecture.md) R2. Every `JPH_DEBUG_RENDERER` block is ported under these gates. `port_status.py --check` rejects `TODO(debug_renderer)` |
| a function, override or accessor under `#ifdef JPH_DEBUG_RENDERER` | a gated declaration: `pub const draw = if (Core.debug_renderer) drawImpl else {};` with a private `fn drawImpl`. Without the option the body is never analyzed, so it may read members that are `void` then. List `.draw` in `overrides` in both configurations (`Virtual.zig` accepts a `void` entry). A dispatcher of a gated virtual is gated the same way |
| a member or parameter under `#ifdef JPH_DEBUG_RENDERER` | a `void` member: `draw_constraint_size: if (Core.debug_renderer) f32 else void = if (Core.debug_renderer) 1.0 else {}`. A parameter of an internal function is a trailing `if (Core.debug_renderer) T else void` (callers pass `if (Core.debug_renderer) value else {}`); a parameter of a public function is a field of its options struct with a default, so `.{}` compiles in both configurations. Statements: `if (Core.debug_renderer) { ... }` |
| `JPH_SHADER_NAME(X)`, `JPH_SHADER_BIND_BEGIN(X)` ... `JPH_SHADER_BIND_END`, `JPH_SHADER_FUNCTION_BEGIN(void, main, ...)` (the `WrapShader*.h` macros) | `pub const name = "X"`, `pub const Bindings = struct { ... }` (fields with the HLSL binding names: `hlsl.Constants(T)`, `hlsl.Buffer(T)`, `hlsl.RWBuffer(T)`), `pub fn main(b: *Bindings, tid: hlsl.uint3) void`; `JPH_REGISTER_SHADER(sys, X)` is `sys.registerShader(X)`. Recipe: [RemainingFeaturesArchitecture.md](RemainingFeaturesArchitecture.md) section 3 |
| developer debug switches that are commented out in Jolt (`JPH_GJK_DEBUG`, `JPH_EPA_PENETRATION_DEPTH_DEBUG`, `JPH_EPA_CONVEX_BUILDER_DRAW`, `JPH_EPA_CONVEX_BUILDER_VALIDATE`, `JPH_CONVEX_BUILDER_DEBUG`, `JPH_CONVEX_BUILDER_DUMP_SHAPE`, `JPH_CONVEX_BUILDER_2D_DEBUG`, ...) | not ported: list them in a `//! Not ported: ...` header line. They do not affect the Status (a file without them is `complete`) |
| `#ifdef JPH_CPU_BIG_ENDIAN`                 | `if (builtin.cpu.arch.endian() == .big)` (comptime); port both branches |
| `JPH_PROFILE(...)`, `JPH_PROFILE_FUNCTION()`| dropped. Zolt has its own job timeline instead: `-Djob_profile=true` records every job and the idle time of every job thread (Core/JobProfiler.zig, the hooks are `void` without the option), `ZoltPerformanceTest -p` writes it as a Chrome trace |
| `JPH_DET_LOG(a << b)`                       | `if (DeterminismLog.enabled) DeterminismLog.log(.{ a, b });` (Jolt's text: floats as hex bits, BodyIDs as 8 hex digits; `DeterminismLog.enabled` is the build option `-Ddeterminism_log`, off by default) |
| `JPH_NAMESPACE_BEGIN/END`, `JPH_EXPORT`, `JPH_SUPPRESS_WARNINGS*` | dropped                               |
| `JPH_DECLARE_SERIALIZABLE_*` + `JPH_IMPLEMENT_SERIALIZABLE_*` (the `sCreateRTTI` body) | `pub const rtti = RTTI.declare(@This(), .{ .name, .kind, .bases, .attributes })`, the first declaration of the struct. The kind comes from the IMPLEMENT macro. Recipe and rules: [SerializationArchitecture.md](SerializationArchitecture.md) sections 2 and 3 |
| `JPH_ADD_BASE_CLASS`, `JPH_ADD_ATTRIBUTE`, `JPH_ADD_ENUM_ATTRIBUTE` (and `_WITH_ALIAS`) | `.bases = &.{B}`, `.attr("mFoo", .foo)`, `.enumAttr("mFoo", .foo)`, `.alias("mX", .{ .a, .b })`, `.enumAlias(...)`: Jolt's names, order and aliases, copied verbatim |
| `JPH_RTTI(C)`, `GetRTTIOfType(static_cast<C *>(nullptr))` (the static RTTI) | `RTTI.of(C)` (`C.rtti`)                   |
| `JPH_CACHE_LINE_SIZE` alignment             | `align(Core.cache_line_size)`                               |
| `static_assert`                             | `comptime { std.debug.assert(...); }` or `@compileError`    |
| `JPH_MAKE_HASHABLE(T, a, b)`                | `pub fn getHash(self: T) u64 { return HashCombine.hashCombineArgs(.{ a, b }); }` |
| a lambda passed to `JobSystem::CreateJob`   | an inline closure at the lambda's position, see below       |

**Undefined behavior in Jolt.** Jolt undefined behavior that valid input can reach gets a defined guard in every build
mode; invalid input gets an error at creation.
- A guard keeps Jolt's result wherever Jolt is defined. So no parity test and no hash changes.
- `std.debug.assert` and the bounds check of a slice are not guards: ReleaseFast removes both.
- The error is `error.InvalidSettings` from the function that creates the object, for example `VehicleConstraint.create`
  or `TwoBodyConstraintSettings.createConstraint`. A failed creation leaves nothing allocated.
- Add a row to the UB table of [RemainingFeaturesArchitecture.md](RemainingFeaturesArchitecture.md) R20 and pin the
  case with a Zolt-only test. The parity generators never produce such input, because Jolt has no result to compare.

**Lambdas passed to the job system** (`PhysicsSystem::Update`, [SimulationArchitecture.md](SimulationArchitecture.md)
D4) become inline closures at the lambda's position: `.init(struct { fn call(...) void { ... } }.call, .{ captures })`.
The captures map 1:1 to the argument tuple (`[&context, &step]` → `.{ context, step }`, `[&step, i]` → `.{ step, i }`,
`[this, next_step]` → `.{ self, next_step }`, at most 4 words, see `JobFunction.max_capture_size`). Keep every
dependency count with its `// depends on:` comment, the order in which the jobs are created and the order in which
they are kicked:

```zig
for (step.apply_gravity.slice()) |*h|
    h.* = try job_system.createJob("ApplyGravity", color_apply_gravity, .init(struct {
        fn call(c: *PhysicsUpdateContext, s: *Step) void {
            if (!c.isOutOfMemory())
                c.physics_system.jobApplyGravity(c, s);

            JobHandle.removeDependenciesStaticArray(&s.find_collisions, .{});
        }
    }.call, .{ context, step }), .{ .num_dependencies = previous_step_dependency_count }); // depends on: ...
```

## 8. Floating point determinism

Zolt follows Jolt built with `JPH_CROSS_PLATFORM_DETERMINISTIC` and **without**
`JPH_FLOATING_POINT_EXCEPTIONS_ENABLED`, i.e. the configuration that produces the reference
hashes in `determinism_check.yml`. Zig does no fast-math and no FP contraction by default, so
results are reproducible as long as the code follows these rules:

1. **Keep the operation order.** Never reassociate, factor or "simplify" floating point
   expressions. Translate the C++ expression tree literally: `(a * b + c) * d` must stay
   `a.mul(b).add(c).mul(d)`. Watch C++ precedence and left-to-right evaluation in long chains.
2. **No FMA, except Jolt's 8 `JPH_USE_FMADD` sites, which use `@mulAdd` behind `Core.use_fmadd`
   (`-Dfma=true`).** Never use `@mulAdd` anywhere else. The 8 sites are Vec4, Vec3 and DVec3
   `fusedMultiplyAdd`, the scalar, Vec4 and Vec3 `differenceOfProducts` (and so `Vec3.crossPrecise`),
   `Quat.mul` and `Quat.multiplyImaginary`. Each is `if (Core.use_fmadd) <Jolt's FMADD branch> else
   <the plain code>`: `@mulAdd` exactly where Jolt calls an FMA intrinsic or `std::fma`, with Jolt's
   negations (vector `0 - x`, scalar `-x`). Without the option they are plain `a * b + c` /
   `a * b - c * d`. With it, results change: the C++ reference gets `-DJPH_USE_FMADD`, so the parity
   proves this mode too (only on x86-64: NEON's `vmlaq_f32` does not fuse under `-ffp-contract=off`).
   FMA mode needs hardware FMA (Zig's software fma is not correctly rounded), so `Core.zig` stops the
   build on a CPU without it.
3. **Vector negation is `0 - x`**, which maps -0 to +0 (`Vec3`/`Vec4`/`DVec3` `negate()`, Jolt's
   `operator-()` in deterministic mode). Scalar negation in the C++ (`-a * b`, `-s`) is a real sign
   flip: keep it as `-x` in Zig.
4. **Horizontal sums** use the deterministic order: Vec4 `(x + y) + (z + w)`, Vec3 `(x + y) + (z + 0)`.
5. **Trigonometry**: always `Math/Trigonometry.zig` / `Vec4.sinCos` etc., never `std.math.sin`.
   `@sqrt` is fine (IEEE correctly rounded everywhere).
6. **Scalar min/max/clamp**: C++ `min(a, b)` / `max(a, b)` on floats → `math.min` / `math.max` /
   `math.clamp` from `Math/Math.zig` (they reproduce `std::min/max`, unlike `@min/@max`, which
   differ for NaN and -0). Integer `@min` / `@max` are fine. Vector `min`/`max` follow `_mm_min_ps`.
7. **Approximations are exact**: `MulRSqrtApproximate` is `a / sqrt(b)` in deterministic mode.
8. **Constants**: copy float literals verbatim from the C++ source.
9. Code under `JPH_FLOATING_POINT_EXCEPTIONS_ENABLED` (e.g. adding `FLT_MIN` to avoid a division
   by zero) is **not** ported. Vec3 keeps W == Z regardless, so its padding lane is always defined.
10. Wherever Jolt uses `std::mt19937`, use `Core/Mt19937.zig` (bit identical sequence). Never use
    `std.Random` for anything that affects simulation results.
11. **SIMD path vs scalar fallback.** In a few places Jolt's SSE path does not produce the same bits as
    its scalar fallback. There Zolt follows the SSE path, which is what `zig build parity` compares
    against (and what Jolt computes on x86, usually also on ARM). Known cases: `Mat44::Inversed` (SSE,
    NEON and RVV share an algorithm that differs from the fallback), `Mat44::sCrossProduct` (SSE4.1
    negates with `0 - v`, the fallback with `-x`), `Vec3/Vec4/DVec3::Abs` (SSE/AVX compute
    `max(0 - v, v)`, which keeps -0, while the fallback, NEON and AVX512 return +0), `DVec3::Dot`
    (SSE/AVX/NEON sum `(x + y) + z`, the fallback `((0 + x) + y) + z`, which loses -0),
    `UVec4::ToFloat` (SSE converts as signed int, NEON and the fallback as unsigned) and
    `Vec3/Vec4::ToInt` (`_mm_cvttps_epi32` gives `0x80000000` for NaN and out of range values, where
    Zig's `@intFromFloat` would be safety-checked / undefined: `Vec4.toInt` emulates it). Jolt's ISA paths
    sometimes disagree with each other on -0 / NaN only; the determinism hashes are identical across
    platforms, so these cases don't affect simulation results. The parity reference is pinned to
    x86-64-v3 (SSE4.2/AVX2, Jolt's default CMake ISA set, no AVX512) so that it is the same on every
    machine. Differences that only show with AVX512 on NaN input (`Vec3/DVec3::GetSign` return NaN)
    are not followed; the parity tests skip NaN there.
12. **Float to int conversions of out-of-range or NaN values** are undefined in C++, but reachable in
    Jolt (height field quantization, shape scales from user data). Where they are reachable, emulate
    what Jolt's x86-64 build computes: `(int)f` is `cvttss2si` to i32 (`0x80000000` for NaN / out of
    range), `(uint)f` is a 64-bit `cvttss2si` truncated to 32 bits (see `HeightFieldShape.zig`,
    `Vec4.toInt`). Plain `@intFromFloat` is only for values that are in range by construction.
13. **Shaders** (`Jolt/Shaders`, run by the CPU compute backend) use the types of `Compute/CPU/HLSLToCPP.zig`:
    `hlsl.float2`, `float3`, `float4`, `uint3`, `uint4`, `int3`, `int4` (`Quat` and `Plane` are `float4`, `Mat44` is 4
    `float4` columns). They are extern structs of scalars with HLSL's layout (`float3` is 12 bytes), never Zolt's
    `Vec3` / `Quat` / `Mat44` or `@Vector`: the operation order differs. `dot` is left to right, `normalize` divides
    by `length`, `min` / `max` are `std::min` / `std::max` per component, unary minus flips the sign bit, integer
    arithmetic wraps (`+%`, `*%`). Shader helpers are the HLSL reimplementations (`JPH_QuatMulVec3`, ...). Review a
    shader port line by line against the HLSL text. See [RemainingFeaturesArchitecture.md](RemainingFeaturesArchitecture.md)
    R11.
14. **The C library.** Where Jolt calls `std::exp` / `std::pow` on floats (only Hair), use `LibM.expf` / `LibM.powf`
    (`Math/LibM.zig`, the generic algorithm of musl, glibc and ARM's optimized-routines), never `std.math.exp`,
    `std.math.pow` or `@exp`. Jolt's result depends on the C library; the parity reference pins both functions
    (R13).
15. **`std::shuffle` and `uniform_int_distribution`** (HairSettings) are `Mt19937.shuffleLibcxx(T, items)` and
    `Mt19937.uniformIntLibcxx`: libc++'s algorithms, the standard library of the parity reference (R13). Never
    `std.Random.shuffle`.
16. **Hoisting out of a loop (class A speed work, Roadmap Phase 12).** A value may be computed once instead of per
    iteration only when it is the same function of the same bits (an unchanged input, compared bit for bit: the
    center of mass transform of CharacterBoundsCache.zig). A computation that mixes a per iteration value t with
    values that do not depend on it may be split ("replayed") only when all of these hold:
    (a) every operation that combines t (or a value computed from t) with a hoisted value runs in Jolt's order and
    association. The one exception is a product of t with a constant exact zero, such as the `T * 0` terms of a
    RotatedTranslatedShape product (`r + T * 0` in the rotation columns, `((c0 * 0 + c1 * 0) + c2 * 0) + T * 1` in
    the translation): it may be dropped (`r + 0`, `T`) when t and the values it is multiplied with are finite, because
    such a term is then +-0;
    (b) the result feeds only operations whose answers depend on real values (add, sub, mul, the select based Vec3
    min / max, comparisons, abs; never a division, a reciprocal or a sign bit test);
    (c) every hoisted value is checked finite, and so is every value of t that a dropped term multiplies. In
    CharacterBoundsCache.zig that is the last translation of the OffsetCenterOfMassShape chain: its addends are
    finite, so a finite last translation implies finite earlier ones. Otherwise the code falls back to Jolt's;
    (d) values computed from t after the last check may overflow to +-inf, but only where no NaN can arise: they get
    only finite hoisted values added, and two of them are combined only by the select based min / max, so there is no
    `inf - inf` and no `inf * 0`.
    Then the result equals Jolt's as real numbers: the only bits that can differ are the signs of zeros, because a
    dropped `t * 0` term can be +0 where Jolt's is -0. Such a value is a decision input, never a stored or returned
    result. The proof goes into the header of the file (see CharacterBoundsCache.zig). Tests compare the replay with
    Jolt's function as real numbers with the same NaN pattern, show that the decisions read no sign of a zero (inputs
    that differ only there), compare the decisions at their flips, and run the fallback paths end to end.
    Phase 14 adds partial evaluation: a decision that reads only part of a Jolt value may compute just that part (the
    translation of CharacterVsCharacterCollisionSimple's `transform2`, `CharacterBoundsCache.translation2`) when it
    does the same operations on the same operands in the same order, so that its bits are Jolt's: `t + (0 - b)`
    stays `add(negate)`, never `sub` (the sign of a zero sum differs), and a double precision sum is rounded to float
    once, after the addition, as Jolt's ToMat44 does. A lane that can differ from Jolt's (the W of a Vec3 when an input's
    W is not its Z) may only feed a guard whose fallback is Jolt's exact code. The full value is built with Jolt's code
    wherever Jolt's value is used. A test compares the bits of every lane with Jolt's expression (signed zeros, values
    far from the origin, overflows, infinities, NaNs).
17. **Another sort algorithm (class A speed work, Roadmap Phase 12).** Jolt's QuickSort is not stable, so on equal
    elements its result depends on its exact steps: a different sort may replace it only where the sorted order is
    unique, and the code must prove that at run time. Core/KeySort.zig sorts records by a 64-bit key that the caller
    builds so that Jolt's comparator compares the keys whenever they differ (ConstraintManager: `priority << 32 |
    constraint_index`, exactly Jolt's comparator; ContactConstraintManager: the sort key). `sortByDistinctKeys` returns
    true only after it has checked that the sorted keys are strictly increasing; then the input keys were pairwise
    distinct, Jolt's comparator is a strict total order on them, and every correct sort gives that one order. On equal
    keys it returns false and the caller runs Jolt's functions on the untouched input. Scratch memory for such a sort
    must exist already (no new allocation point in a job: D5, D12). Tests compare the permutation with Jolt's sort on
    random inputs with distinct keys, clustered keys, equal keys of different elements and full ties.

## 9. Threading

Zig 0.16 moved blocking synchronization into the `std.Io` interface (`std.Thread.Mutex`,
`Condition`, `Semaphore`, `ResetEvent`, `Pool` and `WaitGroup` no longer exist):
- **Where `io` comes from.** A type that blocks (locks, waits) gets an `io: std.Io` in `init`, next to
  the allocator, and stores it, e.g. `pool.init(allocator, io, ...)` for `JobSystemThreadPool`. Applications get
  it from `std.process.Init` (`init.io`) or `std.Io.Threaded`; tests use `std.testing.io`.
  In the simulation only the owners that block store it (BodyManager, the broad phase, ConstraintManager,
  PhysicsSystem); everything else reads `body_manager.io`. User-facing functions keep Jolt's signatures and never
  take `io`.
- **Small sync primitives take `io` per call** instead of storing it, because they are embedded in many
  other structs (Jolt's `Mutex` is a member of BodyManager, MutexArray, ...): `mutex.lock(io)`,
  `mutex.unlock(io)`, `mutex.tryLock()`.
- **Physics code is not cancelable.** Use the `*Uncancelable` variants of `std.Io` primitives
  (`lockUncancelable`, `waitUncancelable`) so that lock/wait functions keep Jolt's signatures
  (no error union). Expose `Cancelable` errors only where Jolt itself has a failure path.
- Mapping: `std::mutex` / Jolt `Mutex` → Zolt `Core/Mutex.zig` `Mutex` over `std.Io.Mutex`;
  `std::shared_mutex` / Jolt `SharedMutex` → `Core/Mutex.zig` `SharedMutex` over `SharedMutexBase`
  (a copy of `std.Io.RwLock` with a fixed `tryLock`). Do not use `std.Io.RwLock` directly: its
  `tryLock` in Zig 0.16 can succeed while a reader holds the lock; `std::condition_variable` →
  `std.Io.Condition`; Jolt `Semaphore` (counting, `Acquire(n)` / `Release(n)`) → port of
  `Core/Semaphore.zig` on top of `std.Io.Mutex` + `std.Io.Condition` or atomics + `std.Io` futex
  (`io.futexWait` / `io.futexWake`), keeping Jolt's fast path (atomic counter, only block when needed).
- `std::atomic<T>` → `std.atomic.Value(T)`; memory orders: `relaxed` → `.monotonic`,
  `acquire`/`release`/`acq_rel`/`seq_cst` map 1:1 (a `seq_cst` stays `.seq_cst`). Zig has no standalone fence (`@fence` is gone):
  where Jolt uses `atomic_thread_fence`, strengthen the adjacent atomic operation instead and comment why.
- **Jolt's TSAN-suppressed races** (plain variables that Jolt reads while another thread writes them, and suppresses
  for ThreadSanitizer) become `.monotonic` atomics: the atomic load or store compiles to the same instruction on x86
  and ARM and removes the undefined behavior. Examples: `BodyManager.bodies_size` (`mBodies.size()`),
  `MotionProperties.index_in_active_bodies`, the body pair queue slots of the contact manager, the QuadTree node
  bounds where the walks do not use the inline asm vector load (SimulationArchitecture D9). Every other atomic keeps
  Jolt's memory order.
- **Jolt's barrier race is fixed, not ported.** Jolt's `BarrierImpl::AddJob` / `AddJobs` count a job after they
  set the barrier on it. A job that finishes in between lets `Wait()` return early, which the soft body step can
  hit. Zolt counts first and releases the count of a job that is already done (scheduling only, see
  `Core/JobSystemWithBarrier.zig`).
- `std::thread` → `std.Thread.spawn(.{}, func, .{args})` + `join()`; `std::this_thread::yield()` →
  `std.Thread.yield()`; cache line padding → `align(std.atomic.cache_line)` / `Core.cache_line_size`.
  Zig reorders the fields of a (non-extern) struct, so `alignas(JPH_CACHE_LINE_SIZE)` on one member
  does not keep the members declared before it off its cache line. When Jolt uses it to separate
  groups of members (false sharing), put the group in a nested struct whose first field is
  `align(Core.cache_line_size)` (it then occupies whole cache lines) and check the offsets at comptime,
  see `FixedSizeFreeList.free_list`.
- **Padded atomics in temp memory** (`PhysicsUpdateContext::Step` lives in a `TempArray`) cannot use
  `align(Core.cache_line_size)`, because temp blocks are only 16 / 32 byte aligned. They are extern structs with
  explicit padding:
  ```zig
  const PaddedAtomicU32 = extern struct {
      value: std.atomic.Value(u32) = .init(0),
      padding: [Core.cache_line_size - @sizeOf(u32)]u8 = undefined,
  };
  ```
  Jolt declares its padded atomics one after the other, so each one after the first has the previous one's padding in
  front of it. Zig reorders the fields of `Step`, so the six padded atomics and the body pair queues behind them
  (`BodyPairQueue`, two padded atomics each) are the fields of one extern struct `PaddedAtomics`, in Jolt's order, behind
  `Core.cache_line_size - @sizeOf(u32)` bytes of padding (next rule). The number of queues in use is a separate field of
  `Step` (`num_body_pair_queues`, `step.bodyPairQueues()`). The padding in front makes `Step` 64 bytes larger than
  Jolt's: an update needs 64 * collision_steps bytes more temp memory than Jolt, and a `TempAllocatorImpl` sized at
  Jolt's exact peak can make `update` return `error.OutOfMemory` where Jolt succeeds
  ([SimulationArchitecture.md](SimulationArchitecture.md) D4, D12).
- **A hot atomic does not rely on field order for its cache line (Phase 13, class A, layout only).** Where Jolt keeps an
  atomic that several threads write during a step (an add or a compare-exchange per body pair, contact or batch) off the
  cache lines of data that other threads read in their hot loops, with padding or only by its declaration order, Zolt
  does that explicitly: Zig reorders the fields of a plain struct, so the neighbours of the atomic are not Jolt's. Two
  such sites were found: the contact constraint counter shared a cache line with the object store pointer of a contact
  cache, which every FindCollisions job reads per body pair, and the first padded atomic of `Step` in Zig's order came
  right behind `max_body_pairs_per_queue`. A partial fix moves the problem: with only the six padded atomics grouped,
  Zig put the body pair queues there, and the write index of queue 0 (an add per body pair that FindCollisions job 0
  queues) landed 8 bytes behind `max_body_pairs_per_queue`, so the queues belong to the group too. On the Phase 13
  prototype, which kept these atomics off the hot data with another layout, removing both sites made ConvexVsMesh,
  Pyramid and Ragdoll 7-15% faster at 4 threads (wall clock, 7 interleaved rounds). Use a wrapper struct whose atomic is
  `align(Core.cache_line_size)` and whose size is a multiple of the cache line (`ConstraintCounter` in
  ContactConstraintManager.zig), or, in memory that is not cache line aligned, an extern struct that gives every atomic
  at least `Core.cache_line_size - @sizeOf(u32)` bytes of padding on both sides (`PaddedAtomics`). A test walks
  `@typeInfo` of the struct, including arrays and nested structs of padded atomics (the queues), and checks that no other
  data can have a byte in the atomic's cache line (ContactConstraintManager.zig, PhysicsUpdateContext.zig).
- **A new hot atomic of Zolt goes where it changes no layout (Phase 14).** The bump counter of the SIMD LaneGroups (an
  add per planned batch from every SolveVelocityConstraints job, ContactConstraintSimd.zig "LaneGroups") is the first
  field of the heap block that it hands out: a `BlockHeader` whose atomic is `align(Core.cache_line_size)` and which
  fills one cache line, followed by the LaneGroups. The block is cache line aligned, so the counter shares its line with
  nothing, and it is reset in jobFinalizeIslands (one store per step). Two other places were rejected: a 64 byte
  aligned field of PhysicsSystem (the prototype: callgrind showed data side rises of up to 0.2% in scenes that never use
  the counter, and a layout-only build with just the unused field reproduced them; every new field of PhysicsSystem
  makes Zig order its 8 byte aligned fields differently, see the next rule) and a seventh padded atomic in
  `Step.padded_atomics` (64 bytes more per Step in temp memory: every later temp allocation of the update moves, an
  update would need 128 * collision_steps instead of 64 * collision_steps bytes more temp memory than Jolt, and the
  per-update copy of the default Step grows past its codegen-check allow-list size of 0x1cf0).
- **Zig orders the fields of a struct by alignment, and the order of equally aligned fields is not the declaration
  order in a large struct.** In PhysicsSystem (27 fields) one more 8 byte aligned field moved most of the 8 byte aligned
  fields to other offsets. Where a Zolt addition must not move the data of other code, put it into the free bytes at the
  end of a smaller struct whose fields keep their order (ContactConstraintManager.simd_lanes, 14 fields: the new field
  lands behind the last field of its alignment) and check the offsets in a test ("ContactConstraintManager: simd_lanes
  takes free bytes at the end"); dump the offsets before and after with a small program that prints `@offsetOf` of
  every field.
- Debug-only `thread_local` state (PhysicsLock's table of held locks) is a `threadlocal var` typed `void` without
  asserts: `threadlocal var locks: if (Core.enable_asserts) [4]LockData else void = ...`. It is the only kind of
  per-thread state allowed.
- `JobSystem` is interface pattern B; `JobSystemThreadPool` is built on `std.Thread` + `std.Io`
  primitives. Multithreaded results must be identical to single threaded ones (Jolt guarantees
  this, so the port must keep the same barriers and sorting of results).
- Debug-only lock checking in Jolt (`JPH_ENABLE_ASSERTS` lock tracking) maps to `Core.enable_asserts`.

## 10. Tests

- Ported Jolt tests live in `ZoltTests/` mirroring `UnitTests/`, one file per C++ file, and are
  registered in `ZoltTests/unit_tests.zig`. They use only the public API (`@import("zolt")`).
- Test names are the C++ `TEST_CASE` names: `TEST_CASE("TestVec3Cross")` → `test "TestVec3Cross"`.
  Run one with `zig build test -Dtest-filter=TestVec3Cross`.
- `CHECK(x)` → `try expect(x)`; `CHECK(a == b)` on numbers → `try expectEqual(b, a)` (Zig puts the
  expected value first); `CHECK_APPROX_EQUAL(a, b, tol)` → `try checkApproxEqual(a, b, .{ .tolerance = tol })`
  from `ZoltTests/UnitTestFramework.zig`.
- Keep the exact input values and expected values of the C++ test.
- `ExpectAssert` (tests that trigger asserts): the assert that the test expects must be a recoverable assert
  (`IssueReporting.assertRecoverable` / `assertFailed`); the test uses `ExpectAssert` of `Core/IssueReporting.zig`
  (re-exported by `ZoltTests/UnitTestFramework.zig`). Rules: [RemainingFeaturesArchitecture.md](RemainingFeaturesArchitecture.md) R8.
- **The assert handler** (R8) is the one global that Phase 9 adds to the library, Jolt's `AssertFailed`. Only tests
  install a handler: `ExpectAssert(n)` (n is the number of asserts Jolt hits; `init`, then `finish`, with
  `errdefer restore()`), or `CountAsserts` when only the C++ side knows the number. Install and remove a handler on the
  test thread while no physics update runs; asserts on job threads reach it. Library code never installs one. Only the
  asserts that a test expects become recoverable (R8's list, the `JPH_ASSERT` rows of section 7). A test that expects
  one of them runs in every build with such a handler. A parity test of Jolt's release behavior counts the asserts of
  both sides with `ParityHooks.ReleaseAsserts` (`ZoltParity/ParityHooks.zig`); with `-Dreference_asserts=true` the
  counts must be equal. Other tests of inputs that Jolt asserts on keep their `if (!Core.enable_asserts)` gate. A
  conversion that would continue into a Zig safety check stays a panic, and its test stays skipped with the reason in a
  comment.
- Small tests of Zolt-specific code (helpers that have no Jolt counterpart) go inline in the
  source file as `test` blocks.
- **Memory.** Tests allocate with `std.testing.allocator`, which reports leaks. Every path that allocates gets a
  failure loop: `std.testing.checkAllAllocationFailures(std.testing.allocator, f, .{})` or a
  `std.testing.FailingAllocator` loop. After each failure the error must arrive and nothing may leak. Heap
  allocations that happen inside jobs need a failing allocator with an atomic counter (`FailingAllocator` is not
  thread safe).
- **Temp memory** (`TempArray`, section 5): a `FailingTempAllocator` sweep (`Core/TempAllocator.zig`, a Zolt test
  helper that fails the n-th `allocate` of the temp allocator it wraps). Run the code once to count the allocations
  (`num_allocations`), then fail every index in turn and check that `error.OutOfMemory` arrives and that the wrapped
  `TempAllocatorImpl` `isEmpty()` afterwards, which proves that the frees stayed at Jolt's positions in LIFO order.
  For the physics update also check that a failure before any job ran left the state unchanged (`saveState` bytes),
  and that the system recovers: `restoreState` of a snapshot, then one update with enough memory gives the bytes of
  a reference run.
- **Jobs:** code that creates jobs gets a `FailingJobSystem` sweep (`Core/JobSystem.zig`, a Zolt test helper that
  fails the n-th `createJob` of the job system it wraps, from any thread). Count the jobs (`num_created`), then fail
  every index in turn: a failure while the job graph is built returns `error.OutOfMemory`, no job ran and the state is
  unchanged; a job that cannot be spawned from inside a job is not an error and the results equal the reference run
  (`has_induced_failure` tells that the failure happened).
- **Per simulation scene** ([SimulationArchitecture.md](SimulationArchitecture.md) D12): the `FailingTempAllocator`
  sweep, the `FailingJobSystem` sweep for files that create jobs, `checkAllAllocationFailures` on creation, and a
  ReleaseFast run.
- **Threads.** Where Jolt is used from several threads (job systems, lock-free containers, body locks, listeners),
  the tests do that too. Simulation tests compare the `saveState` bytes after every update between
  `JobSystemSingleThreaded` and thread pools with 0, 1, 3 and 7 workers: the results must not depend on the thread
  count or the schedule.
- Every Phase 4+ test suite also passes with `-Doptimize=ReleaseFast` (Rule M bugs and data races only show in
  optimized builds), `-Ddouble_precision=true` and `-Duse_llvm=false`.
- **Parity tests** (`ZoltParity/`, run with `zig build parity`) are the proof of exactness.
  `build.zig` compiles the C++ library from `Jolt/` with Zig's C++ compiler in the configuration
  Zolt follows (`JPH_CROSS_PLATFORM_DETERMINISTIC`, `-ffp-contract=off`, same precision and layer
  bits, CPU pinned to x86-64-v3) and links it into the parity test binary. Layout mirrors `Zolt/`:
  `ZoltParity/<Dir>/<Name>Parity.zig` holds the tests and `ZoltParity/<Dir>/<Name>Reference.cpp` the
  C ABI wrappers around Jolt (one pair per ported area, e.g. `Geometry/QueriesParity.zig`); shared helpers (input generator, bit comparison, `Checker`) are in
  `ZoltParity/ParityFramework.zig`. Register test files in `ZoltParity/parity.zig` and .cpp files in
  `ZoltParity/reference_sources.zig`. A new reference file includes `ZoltParity/ParityHooks.h` and calls
  `ParityInstallHooks()` at the start of every exported function that allocates through Jolt; it never calls
  `RegisterDefaultAllocator()`. The hooks zero-fill Jolt's allocations, print Jolt's `Trace` and count Jolt's asserts
  (with `-Dreference_asserts=true`). A filtered parity run links only the reference objects that its tests use, so a
  file cannot rely on the hooks of another file. For each ported function, call both implementations on ~100k
  generated inputs (random values mixed with special values) and require identical bits (NaN
  payloads excepted). For containers and algorithms with an observable order (hash table iteration,
  sorting with equal keys, heaps), compare the order. A parity mismatch is always a porting bug
  unless Jolt's own ISA paths disagree (see section 8, rule 11). Higher level code (collision
  queries, simulation steps) is compared the same way. Simulation parity (`ZoltParity/Physics/SimulationParity.zig`)
  compares the `saveState(.all)` bytes after every step and the listener callbacks as sorted records
  ([SimulationArchitecture.md](SimulationArchitecture.md) D12). An update of either side that hangs aborts the parity
  process after `-Dupdate_timeout` seconds (default 300) with the scene and the update (the update watchdog, "Hangs" in
  the SimulationParity header).
- Parity inputs must reach every branch (degenerate, touching, parallel, coplanar, empty, full,
  iteration limits) and compare every output, including values Jolt writes only on some paths
  (pre-fill both sides with the same sentinel). Prove that a new parity test bites: break one
  operation in the Zig code (swap operands, `<` → `<=`, reassociate a sum), check that the test
  fails, revert.
- **C ABI of the wrappers:** never pass a `bool` argument from Zig to C++. Zig 0.16 (LLVM) can pass a
  runtime bool with garbage in bits 1..7, which optimized C++ reads as `true`. Use `c_int` (or `u32`)
  on both sides and convert with `@intFromBool` / `!= 0`; `tools/port_status.py --check` rejects
  `bool` parameters in `extern fn` declarations under `ZoltParity/`. Bools returned by C++ or
  written through a `bool *` are fine (C++ always writes 0 or 1). The same applies to a future C API.
- A test that passes must not print to stderr: Zig 0.16 marks the build step as failed when a test
  writes to stderr. Print diagnostics only on failure.

- `Zolt/zolt.zig` references every public declaration of every registered file, so all
  non-generic functions are type checked even without a test. Generic functions need a test.

## 11. Zig 0.17 notes and pitfalls

- An `extern` struct or union cannot hold a vector, at any depth, and a plain struct cannot sit in one.
  `Vec3`, `Vec4`, `DVec3`, `UVec4`, `BVec16` and every type that holds one are plain structs. Zig
  orders the fields of a plain struct by alignment (stably), so where the C++ field order matters, give
  the fields alignments that never increase in declaration order and assert the offsets (`DMat44`,
  `SoftBodyVertex`, the layouts of `CharacterBoundsCache.zig`). The streams write a plain struct only
  if its layout is in declaration order without padding (`StreamOut.checkDeclarationOrder`).
- A plain union has a hidden tag in builds with runtime safety. For type punning use an explicit
  overlay (`SoftBodyMotionProperties.RodStorage`, the free list of `EPAConvexHullBuilder`).
- `@bitCast` of an `extern` struct is refused: use `std.mem.toBytes` / `asBytes` or a `@ptrCast`.
- `@hasDecl` sees only `pub` declarations, also from the same file. A private declaration that such a
  check looks for is skipped without an error: make it `pub`.
- The C calling convention of x86_64 Windows passes a vector by pointer. Give an LLVM intrinsic
  declaration the System V convention there (`UVec4` `pshufb`).
- `std.builtin.Type` lists field names, types and values in separate arrays; `Core/Reflection.zig`
  returns them as one array for the loops that need both.
- A function that takes or returns a `@Vector(N, bool)` must be `inline fn`. Otherwise Zig 0.17.1 passes the
  vector through memory as packed bits (`store <4 x i1>`, `load i8`), which LLVM cannot forward, and every later
  select, swizzle or splat of the mask goes through scalar registers. With `UVec4.toBools` / `fromBools` as
  plain functions, the scenes of `perf-budget` took up to 22% more instructions.
- The `**` operator is gone: use `@splat`.
- `std.ArrayList` has a safety lock in builds with runtime safety (8 bytes), so size pins differ between
  safe and release builds.
- Vectors can only be indexed with comptime-known indices. For runtime indices copy to an array:
  `const a: [4]f32 = v.value; return a[i];`.
- `@Type` is gone; use `@Int(.unsigned, bits)`, `@Struct(...)`, etc.
- `std.ArrayList(T)` is unmanaged (`.empty`, `append(allocator, x)`, `deinit(allocator)`);
  `std.array_list.Managed` exists but don't use it.
- `std.Thread.Mutex` / `Condition` / `Semaphore` no longer exist: see [Threading](#9-threading).
- `std.io` is now `std.Io` (`std.Io.Writer`, `std.Io.Reader`); format methods are printed with `{f}`.
- `main` receives `std.process.Init` (`init.gpa`, `init.io`, `init.arena`).
- `usingnamespace` and `async` are gone. `std.BoundedArray` is gone.
- Zig's self-hosted x86_64 backend (Zig's default for Debug builds) miscompiled some `@Vector`
  code with Zig 0.16, e.g. `@bitCast(@Vector(4, bool))` to `u4` returned garbage. A small
  reproduction passes with 0.17.1; the workaround stays. `build.zig` therefore defaults to
  LLVM (`-Duse_llvm=false` opts out for faster Debug compiles). Bitcast bool vectors to integers
  only when `builtin.zig_backend == .stage2_llvm` and the CPU is little endian, and build the mask
  with shifts otherwise. Copy the gate `UVec4.use_bool_bit_cast` (see `UVec4.getTrues`).
- LLVM intrinsics (`extern fn @"llvm.x86..."`) and inline asm with memory operands also need
  `builtin.zig_backend == .stage2_llvm`. Keep a portable fallback, and test that it gives the same
  bits (see `UVec4.shiftComponents4Minus` and `QuadTree.Node.vectorLoad`).
- Integer arithmetic that wraps on purpose (hashes, counters) must use `+%`, `-%`, `*%`;
  plain operators are overflow-checked in Debug/ReleaseSafe.
- `std.math.nan(f32)` is a quiet NaN like `numeric_limits<float>::quiet_NaN()`.
- Shifts need a right operand of the exact log2 type: `x << @intCast(n)` with `n` a `u5` for `u32`.
- Optimized builds (ReleaseFast) fold functions with identical machine code into one address. Never
  identify or classify functions by comparing their addresses at runtime; compare at comptime, where
  function pointer equality is identity (see the dispatch table parity test).

## 12. Rename table

Names that cannot be ported mechanically. Add to this table whenever you pick a new name.

| Jolt                               | Zolt                                   | Reason                                  |
|------------------------------------|----------------------------------------|-----------------------------------------|
| `sAnd`, `sOr`, `sXor`, `sNot`      | `bitAnd`, `bitOr`, `bitXor`, `bitNot`  | `and`/`or` are keywords                 |
| `sSelect(inNotSet, inSet, ctrl)`   | `select(not_set_value, set_value, ctrl)` | `set` parameter shadows `set()`       |
| `Vec4::SinCos(outSin, outCos)`     | `sinCos() SinCos{ .sin, .cos }`        | out parameters                          |
| `Vec3(Vec4Arg)`                    | `Vec3.fromVec4`                        | overload                                |
| `Vec3(const Float3 &)`             | `Vec3.fromFloat3`                      | overload                                |
| `Vec4(Vec3Arg)` / `Vec4(Vec3Arg, w)` | `Vec4.fromVec3` / `Vec4.fromVec3W`   | overload                                |
| `Hash<T>{}(v)`                     | `HashCombine.hash(v)`                  | functor template → comptime dispatch     |
| `HashBytes(data, size, seed)`      | `hashBytes(data)` / `hashBytesSeeded(data, seed)` | default argument            |
| `std::mt19937`                     | `Mt19937`                              | std type, see Core/Mt19937.zig          |
| `std::shuffle(begin, end, engine)` | `Mt19937.shuffleLibcxx(T, items)`      | libc++'s algorithm (section 8, rule 15) |
| `std::swap(a, b)`                  | `Core.swap(T, &a, &b)`                 | `std.mem.swap` swaps byte by byte (section 5, "Large values") |
| `std::exp(float)` / `std::pow(float, float)` | `LibM.expf` / `LibM.powf`    | C library (section 8, rule 14)          |
| `AssertFailed = MyHandler`         | `IssueReporting.setAssertHandler(&handler)` (returns the previous one) | global function pointer → pattern A interface (R8) |
| `JPH_PI`                           | `math.pi`                              |                                         |
| `Matrix<R, C>` / `Vector<R>` template params | `Matrix(r, c).row_count` / `.col_count`, `Vector(n).row_count` | comptime decls usable by generic code |
| `Matrix::operator()(row, col)` (also Mat44, DynMatrix) | `get(row, col)` / `set(row, col, v)` | operator overload            |
| `Matrix::GetColumn` (non-const reference) | `getColumnPtr(i)`                 | reference return                        |
| copy constructor of an allocating type (`DynMatrix(const DynMatrix &)`) | `clone() !T` | needs the allocator            |
| `FindRoot(a, b, c, outX1, outX2) -> int` | `findRoot(T, a, b, c) FindRootResult(T){ num_roots, x1, x2 }` | out parameters      |
| `JPH_EVS_ROTATE` (macro)           | private fn `evsRotate`                 | macro                                   |
| `DVec3::cTrue` / `cFalse`          | `DVec3.true_value` / `DVec3.false_value` | keywords                              |
| `DVec3(Vec3Arg)` / `DVec3(Vec4Arg)` / `DVec3(const Double3 &)` / `DVec3(TypeArg)` | `fromVec3` / `fromVec4` / `fromDouble3` / `fromType` (`fromType` sets W = Z) | overloads |
| `explicit operator Vec3()`         | `DVec3.toVec3()`                       | conversion operator                     |
| `DVec3 + Vec3`, `DVec3 - Vec3`     | `addVec3`, `subVec3`                   | overloads                               |
| `BVec16(uint64, uint64)`           | `BVec16.fromUint64(v0, v1)`            | overload                                |
| `Quat(const Float4 &)` / `Quat(Vec4Arg)` | `Quat.fromFloat4` / `Quat.fromVec4` | overloads                               |
| `Quat::GetAxisAngle(outAxis, outAngle)` | `getAxisAngle() AxisAngle{ .axis, .angle }` | out parameters                   |
| `Quat::GetSwingTwist(outSwing, outTwist)` | `getSwingTwist() SwingTwist{ .swing, .twist }` | out parameters             |
| `Quat::LERP` / `SLERP`             | `lerp` / `slerp`                       | naming                                  |
| `Quat * Vec3`                      | `mulVec3`                              | operator                                |
| `Mat44(Vec4, Vec4, Vec4, Vec3)` / `Mat44(Type x4)` | `Mat44.fromColumnsTranslation` / `Mat44.fromTypes` | overloads           |
| `Mat44::sRotation(axis, angle)` / `sRotation(QuatArg)` | `rotation` / `rotationQuat`  | overloads                               |
| `Mat44::sScale(float)` / `sScale(Vec3Arg)` | `scale` / `scaleVec3`          | overloads                               |
| `Mat44::Multiply3x3(Vec3Arg)` / `Multiply3x3(Mat44Arg)` | `multiply3x3` / `multiply3x3Mat44` | overloads               |
| `Mat44::Decompose(outScale)`       | `decompose() Decomposition{ .rotation_translation, .scale }` | out parameter     |
| `JPH_EL(r, c)` (macro)             | private `el(comptime r, comptime c)`   | macro                                   |
| duplicate `TEST_CASE` names in one file | second one gets a `2` suffix (`TestMat44Scale2`) | Zig rejects duplicate test names |
| `HalfFloatConversion::FromFloat<ROUND_TO_NEAREST>(v)` | `half_float.fromFloat(.round_to_nearest, v)` (file re-exported as `zolt.half_float`) | namespace + template |
| `HALF_FLT_MAX` etc.                | `half_float.half_flt_max` etc.         | constants                               |
| `FLT_MIN`, `FLT_MAX`, `FLT_EPSILON`| `math.flt_min`, `math.flt_max`, `math.flt_epsilon` |                             |
| `explicit DMat44(Mat44Arg)` / `DMat44(Mat44Arg inRot, DVec3Arg inT)` / `DMat44(Type x3, DTypeArg)` | `DMat44.fromMat44` / `fromMat44Translation` / `fromTypes` | overloads |
| `DMat44::sRotation(QuatArg)` / `sScale(Vec3Arg)` | `rotationQuat` / `scaleVec3` (same names as Mat44, so `RMat44` code works in both precisions) | overloads |
| `DMat44 * DMat44` / `DMat44 * Mat44` | `mul` / `mulMat44`                   | operator overloads                      |
| `DMat44 * Vec3` / `DMat44 * DVec3` | `mulVec3` / `mulDVec3` (both return DVec3) | operator overloads                 |
| `DMat44::Multiply3x3(DVec3Arg)`, `PreTranslated(DVec3Arg)`, `PostTranslated(DVec3Arg)` | `multiply3x3DVec3`, `preTranslatedDVec3`, `postTranslatedDVec3` (the `Vec3Arg` overloads keep Mat44's names) | overloads |
| `DMat44::Decompose(outScale)`      | `decompose() Decomposition{ .rotation_translation, .scale }` | out parameter     |
| `JPH_RVECTOR_ALIGNMENT`            | `rvector_alignment` (`Math/Real.zig`)  | macro constant                          |
| `operator ""_r` (`JPH::literals`)  | not ported: a float literal coerces to `Real` | Zig has no user-defined literals |
| `FixedSizeFreeList()` + `Init(inMaxObjects, inPageSize)` | `init(allocator, io, max_objects, page_size)` | constructor + Init; pages are allocated (and the page mutex locked) in `constructObject` |
| `FixedSizeFreeList::DestructObject(Object *)` | `destructObjectPtr(object)` (`destructObject(index)` keeps the name) | overload |
| `FixedSizeFreeList` `mPageMutex`, `mNumFreeObjects`, `mAllocationTag`, `mFirstFreeObjectAndTag`, `mFirstFreeObjectInNewPage` | `free_list.page_mutex`, ... | grouped in a cache line aligned struct (field reordering) |
| `LockFreeHashMap::KeyValue::GetValue() const` | `getValueConst()` (`getValue()` returns `*Value`) | const overload |
| `LockFreeHashMap::Iterator` `operator*` / `operator++` | `get()` / `advance()`, plus `next() ?*KeyValue` for `while (it.next()) \|kv\|` | operators |
| `LFHMAllocatorContext::Allocate(inSize, inAlignment, outWriteOffset) -> bool` | `allocate(size, alignment) ?u32` | out parameter |
| `mAllocator` (`LFHMAllocator &` in `LFHMAllocatorContext` / `LockFreeHashMap`) | `lfhm_allocator` | `allocator` is the `std.mem.Allocator` |
| `LockFreeHashMap(LFHMAllocator &)` + `Init(inMaxBuckets)` | `init(allocator, &lfhm_allocator, max_buckets)` | constructor + Init |
| `JobSystemThreadPool()` + `Init(inMaxJobs, inMaxBarriers, inNumThreads)` | `var pool: JobSystemThreadPool = .empty;` + `try pool.init(allocator, io, max_jobs, max_barriers, .{ .num_threads = n })` | constructor + Init, in place (the threads keep a pointer to the pool) |
| `JobSystemWithBarrier(inMaxBarriers)` / `JobSystemSingleThreaded(inMaxJobs)` (or constructor + `Init`) | `init(allocator, io, max_barriers)` / `init(allocator, io, max_jobs)` | constructor + Init |
| `JobHandle` copy constructor / copy assignment | `clone()` / `set(&other)` (a plain assignment moves, `deinit()` is the destructor) | no copy constructors |
| `JobHandle::sRemoveDependencies(const JobHandle *, uint)` / `sRemoveDependencies(StaticArray<JobHandle, N> &)` | `removeDependencies(slice, .{})` / `removeDependenciesStaticArray(&array, .{})` | overloads |
| `JobSystem::JobFunction` / `JobSystemThreadPool::InitExitFunction` (`std::function`) | `JobFunction.init(f, .{ args })` / `InitExitFunction.init(f, .{ args })` (calls `f(args..., thread_index)`), invoked with `call()` | closure (see the containers table) |
| `Job::mReferenceCount`             | `ref_count: RefCount`                  | same as RefTarget (reference counting)  |
| `JobSystemWithBarrier::BarrierImpl` `mJobReadIndex` / `mJobWriteIndex`, `mNumToAcquire` | `read_state.job_read_index` / `write_state.job_write_index`, `write_state.num_to_acquire` | grouped in cache line aligned structs (field reordering) |
| `JobSystemThreadPool::mTail`       | `tail_state.tail`                      | cache line aligned struct (field reordering) |
| `ContactConstraintManager::mNumConstraintsAndNextConstraintOffset` | `num_constraints_and_next_constraint_offset.value` (`ConstraintCounter`) | cache line aligned struct (field reordering) |
| `PhysicsUpdateContext::Step` `mDetermineActiveConstraintReadIdx`, `mNumActiveConstraints`, `mSetupVelocityConstraintsReadIdx`, `mStepListenerReadIdx`, `mApplyGravityReadIdx`, `mActiveBodyReadIdx` (+ `mPadding1` ... `mPadding6`) | `padded_atomics.determine_active_constraint_read_idx.value`, ..., `padded_atomics.active_body_read_idx.value` (`PaddedAtomics` of `PaddedAtomicU32`) | grouped in an extern struct with padding in front (field reordering; temp memory is not cache line aligned) |
| `PhysicsUpdateContext::Step::mBodyPairQueues` (`StaticArray<BodyPairQueue, cMaxConcurrency>`): `[i]`, `size()`, `resize(n)` | `bodyPairQueues()[i]` (the elements are `padded_atomics.body_pair_queues`), `num_body_pair_queues`, `num_body_pair_queues = n` + `q.* = .{}` per queue | elements behind the six padded atomics in the same extern struct, the size outside it (field reordering) |
| `HashTable<..., Hash, KeyEqual>`, `UnorderedMap<Key, Value, Hash, KeyEqual>`, `UnorderedSet<Key, Hash, KeyEqual>` | `HashTable(Key, KeyValue, Detail, options)`, `UnorderedMap(Key, Value, options)`, `UnorderedSet(Key, options)` with `options: HashTableOptions(Key)` (`.{}` = `Hash<Key>` / `std::equal_to`) | functor template parameters |
| `HashTable::clear()` / `ClearAndKeepMemory()` | `clearAndFree(allocator)` / `clearRetainingCapacity()` | std names; `clear` frees the buckets (iteration order depends on the bucket count) |
| `HashTable::size()` / `empty()` / `reserve(n)` | `count()` / `isEmpty()` / `ensureTotalCapacity(allocator, n)` | std hash map names |
| `UnorderedMap::operator[](key)`    | `getOrPutValue(allocator, key, default_value)` | operator, `Value()` has no generic Zig equivalent |
| `UnorderedMap::try_emplace(key, args...)` | `tryEmplace(allocator, key, value)` | variadic constructor arguments |
| `find(key)` (non-const / const)    | `findPtr(key) ?*KeyValue` / `find(key) ?*const KeyValue` (null is `end()`) | overload on const |
| `HashTable::erase(const_iterator)` / `erase(key)` | `eraseByPtr(ptr)` / `erase(key)` | overload            |
| `HashTable` iterator `mIndex`      | `indexOf(ptr)`                         | iterators are element pointers          |
| `HashTable::begin()` / `end()`     | `iterator()` / `constIterator()` + `next()` (null at the end) | iterators              |
| copy / move constructor, `operator=` (copy / move) of `HashTable` / `UnorderedMap` | `clone(allocator)` / `move()`, `assign(allocator, &other)` / `assignMove(allocator, &other)` (copies are bitwise) | needs the allocator |
| `std::pair<const Key, Value>` (`first` / `second`) in `UnorderedMap` | `KeyValue{ .key, .value }` | named struct                     |
| `StreamUtils::ObjectToIDMap<T>` / `IDToObjectMap<T>` | `zolt.ObjectToIDMap(T)` / `zolt.IDToObjectMap(T)` | namespace flattened                |
| `TempAllocator::Allocate(inSize) -> void *` | `allocate(size) Error!?Block` (null for size 0, `error.OutOfMemory` where Jolt aborts) | error union instead of abort |
| `STLTempAllocator<T>`              | `STLTempAllocator` (untyped), containers use `.allocator()` (a `std.mem.Allocator`) | std.mem.Allocator counts bytes |
| `STLLocalAllocator(const STLLocalAllocator<T2, N> &)` | `STLLocalAllocator(T, N).fromOther(other)` | converting constructor  |
| `STLLocalAllocator::is_local`      | `isLocal`                              | STL style snake_case name               |
| `ByteBuffer::Align`                | `alignTo`                              | `align` is a keyword                    |
| `ByteBuffer::Allocate<T>(inSize = 1)` | `allocate(allocator, T, .{ .size = n }) ![]T` | default argument, returns a slice |
| `ByteBuffer::Get<T>` (non-const)   | `getMut(T, position)`                  | const overload                          |
| `StridedPtr<const T>`              | `StridedPtrConst(T)`                   | Zig types have no const qualifier       |
| `StridedPtr` `++p` / `--p` / `p++` / `p--` | `increment` / `decrement` / `postIncrement` / `postDecrement` | operators |
| `StridedPtr` `p - q` / `*p`, `p->` / `p[i]` | `distance` / `deref` / `at` (pointers) | operators                         |
| `StreamIn::Read(T &)` / `StreamOut::Write(const T &)` overloads | `read(&value)` / `write(value)` (comptime dispatch) | overloads                   |
| `StreamIn::Read(Array<T> &)` / `Read(String &)` / `Read(Array<T> &, F)` | `readArray(T, allocator, &list)` / `readString(allocator, &string)` / `readArrayWith(T, allocator, &list, context, readElement)` | overloads, need the allocator |
| `StreamOut::Write(Array<T>)` / `Write(String)` / `Write(Array<T>, F)` | `writeArray(T, items)` / `writeString(string)` / `writeArrayWith(T, items, context, writeElement)` | overloads |
| `ReadBytes(void *, size_t)` / `WriteBytes(const void *, size_t)` | `readBytes([]u8)` / `writeBytes([]const u8)` | pointer + size become a slice |
| `StreamInWrapper(istream &)` / `StreamOutWrapper(ostream &)` | `StreamInWrapper.init(*std.Io.Reader).streamIn()` / `StreamOutWrapper.init(*std.Io.Writer).streamOut()` | std streams become std.Io |
| `StringToVector(str, out, delim = ",", clear = true)` / `VectorToString(v, out, delim = ",")` | `stringToVector(allocator, str, &list, .{ .delimiter, .clear_vector })` / `vectorToString(allocator, v, .{ .delimiter }) ![]u8` | default arguments, out parameter |
| `FPControlWord<Value, Mask>` (RAII) | `const cw = FPControlWord(value, mask).init(); defer cw.deinit();` | RAII                                 |
| `LinearCurve` copy constructor     | `clone(allocator)`                     | allocating type                         |
| `AABox()` / `AABox(min, max)` / `AABox(DVec3, DVec3)` / `AABox(center, radius)` | `AABox.empty` / `init(min, max)` / `fromDVec3` (`fromRVec3`) / `fromCenterAndRadius` | constructor overloads |
| `AABox::Encapsulate(AABox / Vec3 / Triangle / VertexList + IndexedTriangle)` | `encapsulate` / `encapsulateVec3` / `encapsulateTriangle` / `encapsulateIndexedTriangle` | overloads; the unsuffixed name takes the own type |
| `AABox::Contains` / `Overlaps` / `Translate` / `Transformed` overloads | `contains`, `containsVec3`, `containsDVec3`; `overlaps`, `overlapsPlane`; `translate`, `translateDVec3`; `transformed`, `transformedDMat44` (+ `RVec3` / `RMat44` aliases) | overloads |
| `Plane(Vec4)` / `Plane(normal, constant)` / `sFromPointAndNormal(DVec3, Vec3)` / `sIntersectPlanes(.., outPoint) -> bool` | `fromVec4` / `init` / `fromPointAndNormalDVec3` / `intersectPlanes(..) ?Vec3` | overloads, out parameter |
| `Sphere::Overlaps(AABox)`, `OrientedBox::Overlaps(AABox, eps = 1e-6)` | `overlapsAABox`, `overlapsAABox(box, .{ .epsilon })` | overload, default argument |
| `Triangle(v1, v2, v3, mat = 0, user = 0)`, `IndexedTriangle(i1, i2, i3, mat, user = 0)` | `init(v1, v2, v3, .{ .material_index, .user_data })` | default arguments |
| `IndexedTriangle` used as `IndexedTriangleNoMaterial &` | `toNoMaterial()` | no inheritance (IndexedTriangle is flat) |
| `AABox4Scale(.., 6 out bounds)`, `AABox4VsBox` overloads, `AABox4...` | `aabox4Scale(..) AABox4Bounds`, `aabox4VsBox` / `aabox4VsOrientedBox` / `aabox4VsOrientedBoxMat44`, `aabox4...` | out parameters, overloads |
| `ClipPolyVsPlane/Poly/Edge/AABox<VERTEX_ARRAY>` | `clipPolyVs*(polygon: []const Vec3, .., out_vertices: anytype)` | see Geometry conventions |
| `Indexify(.., inWeldDistance = 1e-4f)` / `Deindexify` | `indexify(allocator, triangles, &out_vertices, &out_triangles, .{ .vertex_weld_distance })` / `deindexify(allocator, ..)` | default argument, allocator |
| `ClosestPoint::GetBaryCentricCoordinates(a, b, outU, outV) -> bool` / `(a, b, c, outU, outV, outW)` | `getBaryCentricCoordinates(a, b) BaryCentricLine` / `getBaryCentricCoordinatesTriangle(a, b, c) BaryCentricTriangle` (`.valid`) | overload, out parameters |
| `GetClosestPointOnLine/Triangle/Tetrahedron(.., outSet)`, `<MustIncludeC>` | `getClosestPointOn*(..) PointAndSet{ .point, .set }`, `.{ .must_include_c = true }` | out parameter, defaulted template flag |
| `RayAABox(.., outMin, outMax)` / `RayAABoxHits(origin, direction, ..)` / `RaySphere(.., outMin, outMax) -> int` / `RayCylinder(origin, dir, radius)` | `rayAABoxMinMax` / `rayAABoxHitsDirection` / `raySphereMinMax(..) RaySphereMinMax` / `rayInfiniteCylinder` | overloads, out parameters |
| `TransformedConvexObject(transform, obj)` etc. (CTAD) | `TransformedConvexObject(T).init(transform, &obj)`, `AddConvexRadius(T).init(&obj, r)`, `MinkowskiDifference(A, B).init(&a, &b)` | references become pointers |
| `ConvexHullBuilder2D(positions)` + `Initialize(.., outEdges)` / `ConvexHullBuilder(positions)` + `Initialize(max, tol, outError)` | `init(allocator, positions)` + `initialize(..) !Result`; `initialize(max, tol) !InitializeResult{ .result, .error_message }` | constructor + Init, out parameter |
| `ConvexHullBuilder::GetCenterOfMassAndVolume` / `DetermineMaxError` (out parameters) | `getCenterOfMassAndVolume() CenterOfMassAndVolume` / `determineMaxError() MaxError` | out parameters |
| `GJKClosestPoint::CastShape(.., radiusA, radiusB, ..)` | `castShapeWithConvexRadius` | overload |
| `GetClosestPointsSimplex(outY, outP, outQ, outNumPoints)` | `getClosestPointsSimplex(out_y, out_p, out_q) u32` | out parameter becomes the return value |
| GJK/EPA in/out values (`ioV`, `ioLambda`, `outPointA`, ...) | stay pointer parameters (`v`, `io_lambda`, `point_a`, ...) | Jolt writes them only on some paths and callers rely on the old values |
| `EPAPenetrationDepth::EStatus` / `ConvexHullBuilder::EResult` | `Status` / `Result` (snake_case values) | enum naming |
| `EPAConvexHullBuilder::Points::GetSizeRef()` | `&points.len` (`Points = StaticArray(Vec3, max_points)`) | no methods can be added to an existing type |
| `TriangleSplitter::Split(.., outLeft, outRight) -> bool` | `split(triangles) ?SplitResult` | out parameters |
| `TriangleSplitterBinning(.., minBins = 8, maxBins = 128, perBin = 6)`, `AABBTreeBuilder(splitter, maxPerLeaf = 16)` | `init(allocator, .., .{ .min_num_bins, .. })`, `init(splitter, .{ .max_triangles_per_leaf })` | default arguments |
| `AABBTreeToBuffer<TriangleCodec, NodeCodec>::Convert(.., outError) -> bool` | `AABBTreeToBuffer(T, N).convert(allocator, ..) Error!void` + `errorMessage(err)` (Jolt's text) | error strings become error sets |
| codec `DecodingContext::Unpack` / `GetTriangle` / `TestRay` / `sGetFlags` overloads | `unpackWithFlags`, `getTriangle(..) TriangleVertices`, `testRay(..) TestRayResult`, `getFlags` / `getTriangleFlags` | overloads, out parameters |
| `WalkTree` visitor `VisitNodes` / `VisitTriangles` / `ShouldAbort` / `ShouldVisitNode` | `visitNodes` / `visitTriangles` / `shouldAbort` / `shouldVisitNode` on an `anytype` visitor pointer | template visitor |
| `BodyID(id, sequence)` / `operator<` / `operator>` / `JPH_MAKE_HASHABLE` | `BodyID.fromIndexAndSequenceNumber` / `lessThan` / `greaterThan` / `getHash()` | constructor overload, operators |
| `SubShapeID()` / `PopID(bits, outRemainder)` | `.empty` / `popID(bits) PopResult{ .id, .remainder }` | default constructor, out parameter |
| `RayCast` / `RRayCast` (CRTP), `RRayCast(const RayCast &)` / `explicit operator RayCast()` | `RayCastT(Vec, Mat, kind)`; distinct types in both precisions; `fromRayCast` / `toRayCast` (same for `ShapeCast` / `RShapeCast`) | templates, conversions |
| `cObjectLayerInvalid`, `cBroadPhaseLayerInvalid`, `PhysicsSettings.h` constants | `object_layer_invalid`, `broad_phase_layer_invalid`, `zolt.physics_settings.default_collision_tolerance`, ... | constants |
| `MassProperties::DecomposePrincipalMomentsOfInertia(outRotation, outDiagonal) -> bool` | `decomposePrincipalMomentsOfInertia() ?PrincipalMomentsOfInertia` | out parameters |
| `PhysicsMaterial::sDefault`, `sRestoreFromBinaryState(stream)`, `GetRTTI()->GetHash()` | `PhysicsMaterial.default` (static constant), `restoreFromBinaryState(allocator, stream) !PhysicsMaterialResult`, `getRTTIHash()` | global, RTTI |
| `Result<T>` copy / assign / move, `SetError(StringFormat(...))` | `clone()` / `assign(&other)` / `assignMove(other)`, `setErrorFmt(fmt, args)` | copy semantics |
| `Shape::CastRay(ray, settings, creator, collector, filter)` (collector overload) | `castRayCollector` (also on `TransformedShape`) | overload |
| `Shape::GetLeafShape` / `GetSubShapeTransformedShape` / `GetSubmergedVolume` out parameters | returned `LeafShape`, `SubShapeTransformedShape`, `SubmergedVolume` structs | out parameters |
| `Shape::sRestoreFromBinaryState` / `sRestoreWithChildren`, `GetWorldSpaceBounds(DMat44)` | `restoreFromBinaryState(allocator, stream)` / `restoreWithChildren`, `getWorldSpaceBoundsDMat44` | static, overload |
| `CollisionDispatch::sCollideShapeVsShape` / `sCastShapeVsShape*` / `sRegister*` | `collideShapeVsShape` / `castShapeVsShape*` / comptime `Registry.registerCollideShape` ... in each type's `register(comptime r)` | global tables become a comptime registry |
| `ConvexShape::GetMaterial()` (non-virtual), `ESupportMode` | `getConvexMaterial()`, `SupportMode` | clashes with the virtual `getMaterial(sub_shape_id)` |
| `XShapeSettings(args, convexRadius = .., material = nullptr)` | `init(allocator, args, .{ .convex_radius, .material })` / `create(...)`; shapes add `initDefault` / `initFromSettings` | default arguments, constructors |
| `CompoundShapeSettings::AddShape(pos, rot, const ShapeSettings * / const Shape *, userData = 0)` | `addShape(pos, rot, ?*ShapeSettings, .{ .user_data })` / `addShapePtr(pos, rot, ?*const Shape, .{ .user_data })` | overloads |
| `CompoundShape::GetIntersectingSubShapes(AABox / OrientedBox, uint *, int)` / `GetSubShapeIndexFromID(id, outRemainder)` | `getIntersectingSubShapes(box, []u32) u32` / `getIntersectingSubShapesOrientedBox` / `getSubShapeIndexFromID(id) SubShapeIndex` | overloads, out parameter |
| `CollisionGroup::sInvalid` / copy / `operator==`, `GroupFilterTable(numSubGroups = 0)` | `CollisionGroup.invalid` / `clone()` / `eql`, `GroupFilterTable.init(allocator, .{ .num_sub_groups })` | value type with a reference, default argument |
| `ContactListener` virtual callbacks, `ValidateResult::AcceptAllContactsForThisBodyPair` | pattern B `ContactListener.init(&impl)` with optional callbacks, `ValidateResult.accept_all_contacts_for_this_body_pair` | interface |
| `PolyhedronSubmergedVolumeCalculator(transform, const Vec3 *, stride, count, surface, buffer)` | `init(transform, StridedPtrConst(Vec3), num_points, surface, []Point)` | pointer + stride, buffer slice |
| `ScaledShapeSettings` / `RotatedTranslatedShapeSettings` / `OffsetCenterOfMassShapeSettings`(..., `const ShapeSettings *` / `const Shape *`) | `init` / `initPtr` (+ `create` / `createPtr`) | overloads |
| `Shape::ScaleShape(scale)`, `MutableCompoundShape::Clone()`, `HeightFieldShape::Clone()` | `scaleShape(allocator, scale) !ShapeResult`, `clone(allocator)` | allocating |
| `MutableCompoundShape::AddShape(pos, rot, shape, userData, index)` / `ModifyShape(.., shape)` / `ModifyShapes(.., Vec3 *, Quat *, strides)` | `addShape(pos, rot, shape, .{ .user_data, .index }) !u32` / `modifyShapeWithShape` / `modifyShapes(.., StridedPtrConst(Vec3), StridedPtrConst(Quat))` | default arguments, overload, pointer + stride |
| `StaticCompoundShapeSettings::Create(TempAllocator &)` | `createShapeWithTempAllocator(allocator, temp_allocator)` | overload |
| `XShape::GetMaterial()` (non-virtual: Convex, Plane), `HeightFieldShape::GetMaterial(x, y)` | `getConvexMaterial()`, `getPlaneMaterial()`, `getMaterialAt(x, y)` | clash with the virtual `getMaterial(sub_shape_id)` |
| `InternalEdgeRemovingCollector(chained, toleranceSq)` / `sCollideShapeVsShape`, `CollideShapeVsShapePerLeaf<LeafCollector>` | in place `c.init(chained, tolerance_sq, allocator)` + `deinit` + `checkError` / `collideShapeVsShape(allocator, ..) !void`, `collideShapeVsShapePerLeaf(LeafCollector, allocator, ..) !void` | local buffers with heap fallback |
| `ConvexHullShapeSettings(const Vec3 *, int, maxConvexRadius, material)` / `(const Array<Vec3> &, ...)`, `GetFaceVertices(face, max, uint *)` | `init(allocator, points: []const Vec3, .{ .max_convex_radius, .material })`, `getFaceVertices(face, out_vertices: []u32) u32` | overloads, pointer + count |
| `MeshShapeSettings::Sanitize()`, `sFindActiveEdges`, `DecodeSubShapeID(id, outBlock, outIndex)`, `GetMaterialList()` | `sanitize() !void`, `findActiveEdges(allocator, ..)`, `decodeSubShapeID(id) DecodedSubShapeID`, `getMaterialList() []const PhysicsMaterialRefC` | allocating, out parameters |
| `HeightFieldShape::GetHeights` / `SetHeights` / `GetMaterials` / `SetMaterials` (`float *` / `uint8 *`, `intptr_t` stride, `TempAllocator &`) | `[*]f32` / `[*]u8` plus `isize` stride, `temp_allocator` parameter | raw strided buffers as in Jolt |
| `HeightFieldShape::ProjectOntoSurface(pos, outPos, outID) -> bool`, `GetSubShapeCoordinates(id, outX, outY, outTri)`, `HeightFieldShapeConstants::c*` | `projectOntoSurface(pos) ?SurfacePosition`, `getSubShapeCoordinates(id) SubShapeCoordinates`, `HeightFieldShapeConstants.no_collision_value` ... | out parameters, constants |
| `PlaneShape::GetVertices(Vec3 *)`, `sPlaneGetOrthogonalBasis(n, outP1, outP2)` | `getVertices() [4]Vec3`, `planeGetOrthogonalBasis(n) OrthogonalBasis` | out parameters |
| `Vec3::sUnitSphere` (static initializer) | `Vec3.unit_sphere` (comptime `StaticArray(Vec3, 1026)`) | static initializer |
| `TwoBodyConstraintSettings::Create(Body &, Body &)` | `createConstraint(allocator, body1, body2)` | clashes with the constructor `create(allocator, ...)` (`new XSettings`) |
| `BroadPhase::Init(BodyManager *, const BroadPhaseLayerInterface &)` | `initBroadPhase` | `init` is the constructor |
| `Body::sFixedToWorld`              | `Body.fixedToWorld()` (a `*Body` to a read-only constant) | static global, Rule M (section 5) |
| `BodyLockInterface::LockRead(BodyID)` / `LockRead(MutexMask)` (also `UnlockRead`, `LockWrite`, `UnlockWrite`) | `lockRead` / `lockReadMask` (`unlockReadMask`, `lockWriteMask`, `unlockWriteMask`) | overloads |
| `BodyLockInterfaceNoLock` / `BodyLockInterfaceLocking` | `BodyLockInterface.initNoLock` / `initLocking` | closed set of `final` classes (section 6) |
| `BodyManager::mBodies.size()`      | `bodies_size` (`std.atomic.Value(u32)`) | TSAN-suppressed race (section 9) |
| `Body::EFlags`, `CachedManifold::EFlags` | `Body.Flags`, `CachedManifold.Flags` (integer constants on an atomic `flags` field) | private flags changed with atomics (section 5) |
| `BodyCreationSettings::mShape` / `mShapePtr` | `shape: ShapeSource` (`.none` / `.settings` / `.shape`) | mutually exclusive members become a tagged union |
| defaulted `EActivation inActivationMode = EActivation::Activate` | `.{ .activation = .activate }` | default arguments |
| `const_cast<KeyValue *>(LockFreeHashMap::Find(key, hash))` | `findMut(key, hash)` | Rule M (section 5) |
| `(T *)TempAllocator::Allocate(n * sizeof(T))` / `Free(p, n * sizeof(T))` | `TempArray(T).alloc(temp_allocator, n)` / `array.free(temp_allocator)` | typed block, empty when nothing is allocated (section 5) |
| `Skeleton::AddJoint(name, parentName = "")` / `AddJoint(name, int parentIndex)` | `addJoint(name, .{ .parent_name })` / `addJointWithParentIndex(name, parent_index)` (both `Allocator.Error!u32`) | overloads, default argument |
| non-const `GetJoints()` / `GetAnimatedJoints()` / `GetJointMatrices()` / `GetMappings()` ... of the Skeleton classes, non-const `GetJoint(i)` / `GetJointMatrix(i)` | `getJointsMut()` / `getAnimatedJointsMut()` / `getJointMatricesMut()` / `getMappingsMut()` ... (the `std.ArrayList` itself, like `PhysicsScene.getBodiesMut`), `getJointMut(i)` / `getJointMatrixMut(i)` | const overloads |
| `SkeletonMapper::CanMapJoint` (`std::function`), `sDefaultCanMapJoint`, `Initialize(.., inCanMapJoint = sDefaultCanMapJoint)` | `CanMapJoint.init(&context, function)`, `defaultCanMapJoint` / `CanMapJoint.default`, `initialize(.., .{ .can_map_joint })` | std::function, default argument |
| `SkeletonPose` copy constructor, `SkeletalAnimation::Keyframe : JointState` | `clone() !SkeletonPose`, `keyframe.base` | allocating type, non-virtual inheritance |
| `RagdollSettings::Part : BodyCreationSettings`, `Part::mToParent` / `AdditionalConstraint::mConstraint` (`Ref<TwoBodyConstraintSettings>`), `Ragdoll::mConstraints` (`Array<Ref<TwoBodyConstraint>>`) | `part.base`, `to_parent` / `constraint: Ref(ConstraintSettings)` with `getToParent` / `setToParent` / `getConstraint`, `constraints: std.ArrayList(Ref(Constraint))` with `getConstraint` / `getConstraintMut` | non-virtual inheritance, an abstract level has no addRef / release |
| `Ragdoll::SetPose(RVec3, const Mat44 *)`, `GetPose(RVec3 &, Mat44 *)`, `DriveToPoseUsingKinematics(RVec3, const Mat44 *, dt)`, `DriveToPoseUsingMotors(prev pose, pose, dt)` | `setPoseMatrices(root, []const Mat44)`, `getPoseMatrices(*RVec3, []Mat44)`, `driveToPoseUsingKinematicsMatrices`, `driveToPoseUsingMotorsWithVelocity` | overloads |
| `Ragdoll::GetRootTransform(outPosition, outRotation)`, `RagdollSettings::BodyIdxPair` (`std::pair<int, int>`) | `getRootTransform() RootTransform{ .position, .rotation }`, `BodyIdxPair{ .first, .second }` | out parameters, std::pair |
| `bool inLockBodies = true` (Ragdoll), `CalculateConstraintPriorities(inBasePriority = 0)`, `DisableParentChildCollisions(inJointMatrices = nullptr, inMinSeparationDistance = 0)` | `.{ .lock_bodies = false }`, `.{ .base_priority }`, `.{ .joint_matrices: ?[]const Mat44, .min_separation_distance }` | default arguments |
| `VehicleDifferentialSettings::CalculateTorqueRatio(left, right, outLeft, outRight)`, `VehicleConstraint::GetWheelLocalBasis(wheel, outForward, outUp, outRight)` / private `CalculateSuspensionForcePoint(wheel, outR1PlusU, outR2)` | `calculateTorqueRatio(left, right) TorqueRatio{ .left, .right }`, `getWheelLocalBasis(wheel) WheelLocalBasis{ .forward, .up, .right }` / `calculateSuspensionForcePoint(wheel) SuspensionForcePoint{ .r1_plus_u, .r2 }` | out parameters |
| `WheeledVehicleController::TireMaxImpulseCallback`, `VehicleConstraint::CombineFunction` / `StepCallback` (`std::function`) | structs with `init(context, function)` and `call(...)`; `TireMaxImpulseCallback.default` and `CombineFunction.default` are Jolt's default functions (`CombineFunction.default`: the geometric mean of the frictions), the step callbacks are optional (`?StepCallback`, null is Jolt's empty function) | std::function |
| non-const `GetEngine()` / `GetTransmission()` (wheeled and tracked controllers), `TrackedVehicleController::GetTracks()`, `VehicleConstraint::GetController()` / `GetWheel(i)` / `GetAntiRollBars()` | `getEngineMut()` / `getTransmissionMut()`, `getTracksMut()`, `getControllerMut()` / `getWheelMut(i)` / `getAntiRollBarsMut()` | const overloads |
| non-const `WheeledVehicleController::GetDifferentials()` / `VehicleConstraint::GetWheels()` (the writable arrays) | `getDifferentialsMut()` / `getWheelsMut()`: slices, the values can change, the number cannot; the Zolt function `setDifferentials(differentials) Allocator.Error!void` replaces the differentials | const overloads; PostCollide's scratch and the BuildIslands buffer are allocated for the numbers |
| `VehicleConstraint` as a `PhysicsStepListener` (public second base class, private `OnStep` override) | `stepListener()`: the pattern B `PhysicsStepListener` for `PhysicsSystem.addStepListener` / `removeStepListener` | multiple inheritance |
| `IsKindOf(&wheel_settings, JPH_RTTI(WheelSettingsWV))` + static cast | `wheel_settings.isKindOf(WheelSettingsWV)`, `cast(T)` / `castMut(T)` (checked) | RTTI |
| `VehicleCollisionTesterRay(layer, up = Vec3::sAxisY(), maxSlopeAngle = 80 degrees)`, `VehicleCollisionTesterCastSphere(layer, radius, up, maxSlopeAngle)`, `VehicleCollisionTesterCastCylinder(layer, convexRadiusFraction = 0.1f)` | `init` / `create(allocator, layer, .., .{ .up, .max_slope_angle })`, `.{ .convex_radius_fraction }` | default arguments |
| `Character::GetPositionAndRotation(outPosition, outRotation, lock)`, the private `Character::CheckCollision(RMat44, ..)` / `CheckCollision(shape, ..)` overloads | `getPositionAndRotation(.{ .lock_bodies }) BodyInterface.PositionAndRotation`, `checkCollisionWithTransform` / `checkCollisionAtBody` (the public overload keeps `checkCollision`) | out parameters, overloads |
| `CharacterVirtual::HasCollidedWith(const BodyID &)` / `HasCollidedWith(const CharacterID &)` / `HasCollidedWith(const CharacterVirtual *)`, `CharacterContactKey(BodyID, SubShapeID)` / `CharacterContactKey(CharacterID, SubShapeID)` | `hasCollidedWith` / `hasCollidedWithCharacterID` / `hasCollidedWithCharacter`, `CharacterContactKey.fromBody` / `fromCharacter` | overloads |
| `CharacterVsCharacterCollisionSimple : CharacterVsCharacterCollision` | `characterVsCharacterCollision()` gives the pattern B interface for `CharacterVirtual.setCharacterVsCharacterCollision` | inheritance |
| `GetRTTI(ptr)`, the virtual `GetRTTI()` | `RTTI.getRTTI(C, ptr)`: the `rtti` vtable entry of the root (virtual classes) or `RTTI.of(C)` (`GetRTTIOfType` is `RTTI.of(C)`, see section 7) | free function, virtual function |
| `IsType(ptr, rtti)` / `IsKindOf(ptr, rtti)` (also the `Ref` / `RefConst` overloads), `RTTI::IsKindOf(rtti)` | `RTTI.isType(C, ptr, rtti)` / `RTTI.isKindOfObject(C, ptr, rtti)` (pass `ref.ptr`), `rtti.isKindOf(other)` | overloads, a name clash with the member |
| `DynamicCast<To>(ptr)`, `StaticCast<To>(ptr)`, `RTTI::CastTo(object, rtti)` | `RTTI.dynamicCast(To, From, ptr)`, `virtual.upcast` / `virtual.downcast`, `rtti.castTo(object, to)` (Zolt adds `rtti.baseOffset(to)` and `RTTI.mostDerived(C, ptr)`) | templates |
| `RTTI::CreateObject()` / `DestructObject(object)` | `rtti.createObject(allocator)` / `rtti.destructObject(object, allocator)` | allocator |
| `JPH_RENAME_CLASS(class, new_name)` | `.renamed = true` and the new `.name` in the declaration | macro |
| `Factory::sInstance` after `RegisterTypes()`, `Factory::Register(types, count)` | `RegisterTypes.factory`, `Factory.init(types)` (compile time: `Factory.init(RegisterTypes.factory_types ++ &[_]type{MyClass})`) | global singleton |
| `Factory::Find(const char *)` / `Find(uint32)`, `CreateObject(name)` | `find(name)` / `findHash(hash)`, `createObject(allocator, name)`; a name ends at the first NUL, like Jolt's `const char *` | overloads, allocator |
| `ObjectStreamIn::sReadObject(istream &, T *&)` / `(istream &, Ref<T> &)` / `(const char *, T *&)` / `(const char *, Ref<T> &)` | `sReadObject(T, allocator, reader, .{})` / `sReadObjectRef(...)` / `sReadObjectFromFile(T, allocator, io, path, .{})` / `sReadObjectRefFromFile(...)`, `Options.factory` defaults to `&RegisterTypes.factory` | overloads, bool returns become errors; the `s` stays because `readObject` is ReadObject |
| `ObjectStreamOut::sWriteObject(ostream &, type, const T &)` / `(const char *, type, const T &)` | `sWriteObject(T, allocator, writer, stream_type, &object)` / `sWriteObjectToFile(T, allocator, io, path, stream_type, &object)` | overloads; the `s` stays because `writeObject` is WriteObject |
| `ObjectStream::EStreamType`, `sVersion`, `sRevision`, `sNullIdentifier`, `EOSDataType::T_Vec3` | `ObjectStream.StreamType`, `version`, `revision`, `null_identifier`, `OSDataType.t_vec3` | nested names |
| `IObjectStreamIn` / `IObjectStreamOut`, `ObjectStreamTextIn` / `ObjectStreamBinaryIn` (and `Out`) | the concrete `ObjectStreamIn` / `ObjectStreamOut` with a tagged union `format` (`.text` / `.binary`) | closed set of `final` classes (section 6) |
| `OSIsType`, `OSReadData`, `OSWriteData`, `OSWriteDataType`, `GetPrimitiveTypeOfType` | `ObjectStream.Codec(M, ...)`, picked at compile time from the member type; `getPrimitiveTypeOfType(T, declared)` | overloads on the member type |
| `IObjectStreamOut::WritePrimitiveData(const T &)` / `WritePrimitiveData(const String &)` | `ObjectStreamOut.writePrimitive(T, value)` / `writeString(value)`; the binary format's `writeString` also takes the allocator (its string table) | overloads; a String is a slice |
| `IObjectStreamIn::ReadPrimitiveData(T &)` / `ReadPrimitiveData(String &)` | `ObjectStreamIn.readPrimitive(T, &value)` / `readString()`, which returns the string, owned by the stream's allocator | overloads, out parameter |
| `ObjectStreamBinaryOut::WriteName(name)` | the `.binary` branch of `ObjectStreamOut.writeName` (the binary format's `writeString`) | closed set of `final` classes (section 6) |
