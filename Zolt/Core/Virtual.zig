//! Zolt addition, no Jolt file: the C++ virtual function machinery (imported as `virtual`)
//! Status: complete
//!
//! C++ single inheritance with virtual functions for class hierarchies with data in the base class (porting guide
//! pattern A): Shape, ShapeSettings, ConvexShape::Support, CollisionCollector, ShapeFilter, PhysicsMaterial,
//! ObjectLayerFilter, BroadPhaseLayerFilter, GroupFilter and later Constraint, BroadPhase, ... See
//! Docs/Zolt/CollisionArchitecture.md, decision D1.
//!
//! | C++                                          | Zig                                                                  |
//! |----------------------------------------------|----------------------------------------------------------------------|
//! | `class B : public A`                         | `B` embeds its parent as the field `base` (one level per C++ class)   |
//! | vptr                                         | `vtable: *const A.VTable` in the root class                          |
//! | a class that adds virtual functions          | `B.VTable = struct { base: A.VTable, newVirtual: *const fn ... }`    |
//! | vtable of a concrete class T (compiler made) | `virtual.make(B.VTable, T)` (or `virtual.vtablePtr(B.VTable, T)`), called by the base class constructor |
//! | `R Foo(...) override` in a concrete class    | `pub fn foo(self: *const T, ...) R` at top level, listed in `pub const overrides = .{ .foo, ... }` |
//! | body of a virtual in an abstract class       | `pub const impl = struct { pub fn foo(self: *const B, ...) R }`      |
//! | `p->Foo()` (virtual call)                    | `p.foo()` on a pointer to the class that introduces `Foo` (dispatcher) |
//! | `B::Foo()` (qualified call to a base)        | `B.impl.foo(&self.base, ...)` (abstract B) / `self.base.foo(...)` (concrete B) |
//! | pure virtual not overridden                  | compile error in `make`                                              |
//! | `virtual ~A()` + `delete this`               | generated vtable entries `deinit` (destructor chain: `destruct` of every level, derived first) and `destroy` (`deinit` + free with the root's `allocator`) |
//! | `static_cast<C *>(a)` / derived to base      | `virtual.downcast(C, a)` / `virtual.upcast(A, c)`                    |
//! | JPH_RTTI (GetRTTI)                           | a data entry `rtti: *const RTTI` in the root VTable, every concrete class declares `pub const rtti` (SerializationArchitecture.md S3) |
//! | `#ifdef JPH_DEBUG_RENDERER virtual ...`      | an option-gated entry `draw: OptionalVirtual(Core.debug_renderer, *const fn ...)`: the function pointer type when the build option is on, `void` when it is off (no slot, no code) |
//!
//! Rules enforced at compile time by `make`:
//! - every virtual function has an implementation somewhere in the chain T -> ... -> introducing class
//!   ("T must implement the pure virtual function X.foo");
//! - the implementation has the parameter and return types of the virtual function (the C++ `override` check);
//! - a concrete class declares `overrides`: every listed name is a `pub fn` of the class and a virtual function, and
//!   every `pub` declaration of the class that has the name of a virtual function is listed (so a misspelled,
//!   private or forgotten override is an error instead of a silent fallback to the base class version);
//! - an abstract class keeps the bodies of virtual functions in `impl`; a top-level declaration with the name of a
//!   virtual function that the class does not introduce is an error (it would be a static call where C++ makes a
//!   virtual call);
//! - a class declares `overrides` or `impl`, never both.
//!
//! Overrides are looked up in every level of the chain (not only in the most derived class), so a class that
//! derives from a concrete class (e.g. a user collector derived from ClosestHitPerBodyCollisionCollector) inherits
//! its parent's overrides exactly like in C++.
//!
//! Option-gated virtual functions (Zolt, RemainingFeaturesArchitecture.md R2). A virtual function that only exists
//! with a build option (Jolt's `#ifdef JPH_DEBUG_RENDERER` virtuals: Shape::Draw, Constraint::DrawConstraint, ...) is
//! an entry of type `OptionalVirtual(enabled, FnPtr)`. When the option is on it is an ordinary entry with all the rules
//! above. When it is off the entry is `void`: it occupies no slot and `make` stores `{}`. The dispatcher and every
//! override are gated declarations, `pub const draw = if (Core.debug_renderer) drawImpl else {};` with a private
//! `fn drawImpl`: the override is listed in `overrides` in both configurations, and without the option its body is
//! never analyzed, so it may read members that are `void` then (`DebugRenderer.If(T)`) and no code is generated.
//!
//! Negative compile checks. Zig cannot test that code does not compile, so these were each verified by hand (in the
//! architecture prototype, with a user convex shape `UserConvexShape : ConvexShape : Shape`) and then reverted. The
//! messages are part of the contract, keep them when changing this file:
//!
//! | Mistake                                         | Error                                                          |
//! |-------------------------------------------------|----------------------------------------------------------------|
//! | pure virtual not implemented                    | `UserConvexShape must implement the pure virtual function Shape.getVolume` |
//! | override not listed in `overrides`              | `UserConvexShape.getVolume overrides a virtual function: add .getVolume to UserConvexShape.overrides (or rename it if it is not an override)` |
//! | listed but private                              | `UserConvexShape.overrides lists getVolumeUnused, but UserConvexShape has no pub declaration getVolumeUnused` |
//! | listed but misspelled / not virtual             | `UserConvexShape.overrides lists getVolumeUnused, which is not a virtual function of ConvexShape.VTable` |
//! | wrong parameter type                            | `UserConvexShape.getSurfaceNormal (in the vtable of UserConvexShape): parameter 1 must have type SubShapeID` |
//! | wrong number of parameters                      | `X.foo (in the vtable of X) has 2 parameters, the virtual function has 3` |
//! | wrong return type                               | `X.foo (in the vtable of X) must return f32`                   |
//! | `*T` receiver on a const virtual                | `UserConvexShape.getVolume (in the vtable of UserConvexShape): the virtual function is const, the first parameter must be *const UserConvexShape` |
//! | top-level virtual name in an abstract class     | `ConvexShape.getVolume has the name of a virtual function: an abstract class keeps its implementation in ConvexShape.impl (a top-level function would be called statically)` |
//! | neither `overrides` nor `impl`                  | ``X must declare `pub const overrides = .{ ... }` (the virtual functions it overrides, C++ `override`)`` |
//! | both `overrides` and `impl`                     | ``X declares both `overrides` (concrete class) and `impl` (abstract class)`` |
//! | data entry not declared (e.g. `rtti`)           | ``X must declare `pub const rtti` `` |
//! | virtual function with more than 12 parameters   | `virtual functions with more than 12 parameters (including self) are not supported, add a thunk to Virtual.zig` |
//! | `downcast` to a type that does not derive       | `X does not derive from Y`                                     |
//! | `checkPrefix` field mismatch                    | `Derived.field does not match the base field Base.field`       |

const std = @import("std");
const Reflection = @import("Reflection.zig");

/// The parent class of `T` (the type of its field `base`)
pub fn Parent(comptime T: type) type {
    return @FieldType(T, "base");
}

/// True when `Derived` is `Base` or derives from it
pub fn isDerivedFrom(comptime Derived: type, comptime Base: type) bool {
    comptime var X: type = Derived;
    inline while (true) {
        if (X == Base) return true;
        if (!@hasField(X, "base")) return false;
        X = Parent(X);
    }
}

/// The type of a vtable entry that only exists when `enabled` (a build option, e.g. `Core.debug_renderer`): `FnPtr`
/// when on, `void` when off. `make` treats a `void` entry as a virtual function that is compiled out (see the file
/// header).
pub fn OptionalVirtual(comptime enabled: bool, comptime FnPtr: type) type {
    return if (enabled) FnPtr else void;
}

/// Pointer to `To` with the constness of the pointer type `P`
pub fn PtrLike(comptime P: type, comptime To: type) type {
    return if (@typeInfo(P).pointer.attrs.@"const") *const To else *To;
}

/// Derived to base pointer conversion (implicit in C++), any number of levels, keeps constness
pub fn upcast(comptime To: type, ptr: anytype) PtrLike(@TypeOf(ptr), To) {
    const From = @typeInfo(@TypeOf(ptr)).pointer.child;
    if (From == To) {
        return ptr;
    } else {
        return upcast(To, &ptr.base);
    }
}

/// `static_cast<To *>(ptr)` from a base class pointer (any number of levels), keeps constness. Unchecked: callers
/// that can receive another type check the dynamic type first (e.g. `Shape.cast` asserts the sub shape type).
pub fn downcast(comptime To: type, ptr: anytype) PtrLike(@TypeOf(ptr), To) {
    const From = @typeInfo(@TypeOf(ptr)).pointer.child;
    if (From == To) {
        return ptr;
    } else {
        if (!@hasField(To, "base")) @compileError(@typeName(To) ++ " does not derive from " ++ @typeName(From));
        const parent: PtrLike(@TypeOf(ptr), Parent(To)) = downcast(Parent(To), ptr);
        return @alignCast(@fieldParentPtr("base", parent));
    }
}

/// Value types with non virtual inheritance that are flattened (RayCastResult : BroadPhaseCastResult,
/// CollideShapeSettings : CollideSettingsBase, ...): compile error unless the first fields of `Derived` have the
/// names and types of the fields of `Base`, in the same order.
pub fn checkPrefix(comptime Base: type, comptime Derived: type) void {
    const base_fields = Reflection.structFields(Base);
    const derived_fields = Reflection.structFields(Derived);
    if (derived_fields.len < base_fields.len) @compileError(@typeName(Derived) ++ " must start with the fields of " ++ @typeName(Base));
    for (base_fields, derived_fields[0..base_fields.len]) |b, d| {
        if (!std.mem.eql(u8, b.name, d.name) or b.type != d.type)
            @compileError(@typeName(Derived) ++ "." ++ d.name ++ " does not match the base field " ++ @typeName(Base) ++ "." ++ b.name);
    }
}

/// Build the vtable of type `VTable` for the concrete class `T` (what the C++ compiler generates for a class).
/// A field `base` of `VTable` (the vtable of the parent class) is built the same way. Entries named `deinit` and
/// `destroy` are generated (virtual destructor), all others resolve to the most derived implementation.
pub fn make(comptime VTable: type, comptime T: type) VTable {
    comptime {
        @setEvalBranchQuota(200_000);
        checkClasses(VTable, T);
        return makeTable(VTable, T);
    }
}

/// Pointer to the vtable of type `VTable` for the concrete class `T` (`make` stored in a constant, one per pair of
/// types). Base class constructors use it: `.{ .vtable = virtual.vtablePtr(VTable, T) }`.
pub fn vtablePtr(comptime VTable: type, comptime T: type) *const VTable {
    return &struct {
        const vt = make(VTable, T);
    }.vt;
}

fn makeTable(comptime VTable: type, comptime T: type) VTable {
    var vt: VTable = undefined;
    for (Reflection.structFields(VTable)) |field| {
        if (isBaseTable(field)) {
            @field(vt, field.name) = makeTable(field.type, T);
        } else if (field.type == void) {
            // Option-gated virtual function that is compiled out (OptionalVirtual): no slot, no code
            @field(vt, field.name) = {};
        } else if (std.mem.eql(u8, field.name, "deinit")) {
            @field(vt, field.name) = deinitChain(Introducer(field.type), T);
        } else if (std.mem.eql(u8, field.name, "destroy")) {
            @field(vt, field.name) = destroyFn(Introducer(field.type), T);
        } else if (@typeInfo(field.type) != .pointer or @typeInfo(@typeInfo(field.type).pointer.child) != .@"fn") {
            // Data entry (e.g. `rtti`, JPH_RTTI): every concrete class declares its own value
            if (!@hasDecl(T, field.name)) @compileError(@typeName(T) ++ " must declare `pub const " ++ field.name ++ "`");
            @field(vt, field.name) = @field(T, field.name);
        } else {
            @field(vt, field.name) = entry(field.type, T, field.name);
        }
    }
    return vt;
}

fn isBaseTable(comptime field: Reflection.StructField) bool {
    return std.mem.eql(u8, field.name, "base") and @typeInfo(field.type) == .@"struct";
}

fn FnInfo(comptime FnPtr: type) std.builtin.Type.Fn {
    return @typeInfo(@typeInfo(FnPtr).pointer.child).@"fn";
}

/// The class that introduces a virtual function: the type that its first parameter points to
fn Introducer(comptime FnPtr: type) type {
    return @typeInfo(FnInfo(FnPtr).param_types[0].?).pointer.child;
}

fn isGenerated(comptime name: []const u8) bool {
    return std.mem.eql(u8, name, "deinit") or std.mem.eql(u8, name, "destroy");
}

fn isFunctionEntry(comptime field: Reflection.StructField) bool {
    return @typeInfo(field.type) == .pointer and @typeInfo(@typeInfo(field.type).pointer.child) == .@"fn" and !isGenerated(field.name);
}

/// True if `name` is a virtual function of `VTable` (including the vtables of the parent classes)
fn isVirtual(comptime VTable: type, comptime name: []const u8) bool {
    for (Reflection.structFields(VTable)) |field| {
        if (isBaseTable(field)) {
            if (isVirtual(field.type, name)) return true;
        } else if (std.mem.eql(u8, field.name, name) and (isFunctionEntry(field) or field.type == void)) {
            return true;
        }
    }
    return false;
}

/// True if class `L` introduces virtual function `name` (it is a direct entry of `L.VTable`): then the top-level
/// declaration `L.name` is the dispatcher of that virtual function.
fn introduces(comptime L: type, comptime name: []const u8) bool {
    if (!@hasDecl(L, "VTable")) return false;
    if (@TypeOf(L.VTable) != type or @typeInfo(L.VTable) != .@"struct") return false;
    for (Reflection.structFields(L.VTable)) |field| {
        if (!isBaseTable(field) and std.mem.eql(u8, field.name, name)) return true;
    }
    return false;
}

fn isListed(comptime L: type, comptime name: []const u8) bool {
    for (L.overrides) |o| {
        if (std.mem.eql(u8, @tagName(o), name)) return true;
    }
    return false;
}

/// Check the `overrides` / `impl` rules for every class of the chain T -> root
fn checkClasses(comptime VTable: type, comptime T: type) void {
    if (!@hasDecl(T, "overrides") and !@hasDecl(T, "impl"))
        @compileError(@typeName(T) ++ " must declare `pub const overrides = .{ ... }` (the virtual functions it overrides, C++ `override`)");
    var L = T;
    while (true) {
        if (@hasDecl(L, "overrides") and @hasDecl(L, "impl"))
            @compileError(@typeName(L) ++ " declares both `overrides` (concrete class) and `impl` (abstract class)");
        if (@hasDecl(L, "overrides")) {
            for (L.overrides) |o| {
                const name = @tagName(o);
                if (!@hasDecl(L, name))
                    @compileError(@typeName(L) ++ ".overrides lists " ++ name ++ ", but " ++ @typeName(L) ++ " has no pub declaration " ++ name);
                if (!isVirtual(VTable, name))
                    @compileError(@typeName(L) ++ ".overrides lists " ++ name ++ ", which is not a virtual function of " ++ @typeName(VTable));
            }
        }
        checkTopLevel(VTable, VTable, L);
        if (!@hasField(L, "base")) break;
        L = Parent(L);
    }
}

/// A top-level declaration of `L` with the name of a virtual function must be a listed override (concrete class) or
/// the dispatcher of a virtual function that `L` introduces
fn checkTopLevel(comptime Full: type, comptime VTable: type, comptime L: type) void {
    for (Reflection.structFields(VTable)) |field| {
        if (isBaseTable(field)) {
            checkTopLevel(Full, field.type, L);
        } else if ((isFunctionEntry(field) or field.type == void) and @hasDecl(L, field.name) and !introduces(L, field.name)) {
            if (@hasDecl(L, "overrides")) {
                if (!isListed(L, field.name))
                    @compileError(@typeName(L) ++ "." ++ field.name ++ " overrides a virtual function: add ." ++ field.name ++ " to " ++ @typeName(L) ++ ".overrides (or rename it if it is not an override)");
            } else {
                @compileError(@typeName(L) ++ "." ++ field.name ++ " has the name of a virtual function: an abstract class keeps its implementation in " ++ @typeName(L) ++ ".impl (a top-level function would be called statically)");
            }
        }
    }
}

/// The class between `T` and `Root` (inclusive) whose implementation of virtual `name` is the most derived one
fn findLevel(comptime T: type, comptime Root: type, comptime name: []const u8) ?type {
    var L = T;
    while (true) {
        if (@hasDecl(L, "overrides")) {
            if (isListed(L, name)) return L;
        } else if (@hasDecl(L, "impl")) {
            if (@hasDecl(L.impl, name)) return L;
        }
        if (L == Root) return null;
        if (!@hasField(L, "base")) @compileError(@typeName(T) ++ " does not derive from " ++ @typeName(Root));
        L = Parent(L);
    }
}

fn entry(comptime FnPtr: type, comptime T: type, comptime name: []const u8) FnPtr {
    const Root = Introducer(FnPtr);
    const L = findLevel(T, Root, name) orelse
        @compileError(@typeName(T) ++ " must implement the pure virtual function " ++ @typeName(Root) ++ "." ++ name);
    const func = if (@hasDecl(L, "overrides")) @field(L, name) else @field(L.impl, name);
    checkSignature(FnPtr, L, @typeName(L) ++ "." ++ name ++ " (in the vtable of " ++ @typeName(T) ++ ")", @TypeOf(func));
    const Named = Thunk(L, @field(Method(name), name));
    if (@TypeOf(Named.call) != FnPtr)
        @compileError(@typeName(L) ++ "." ++ name ++ ": the nearest class that introduces " ++ name ++ " is " ++ @typeName(IntroducerOf(L, name)) ++ ", not " ++ @typeName(Root) ++ " (a virtual function that hides another one of the same name is not supported)");
    return Named.call;
}

/// Readable compile errors when an implementation does not have the signature of the virtual function
fn checkSignature(comptime FnPtr: type, comptime L: type, comptime where: []const u8, comptime Impl: type) void {
    if (@typeInfo(Impl) != .@"fn") @compileError(where ++ " is not a function");
    const expected = FnInfo(FnPtr);
    const actual = @typeInfo(Impl).@"fn";
    if (actual.param_types.len != expected.param_types.len)
        @compileError(std.fmt.comptimePrint("{s} has {d} parameters, the virtual function has {d}", .{ where, actual.param_types.len, expected.param_types.len }));
    const self_type = actual.param_types[0] orelse @compileError(where ++ ": self cannot be anytype");
    const virtual_is_const = @typeInfo(expected.param_types[0].?).pointer.attrs.@"const";
    if (self_type != *const L and self_type != *L)
        @compileError(where ++ ": the first parameter must be *const " ++ @typeName(L) ++ " or *" ++ @typeName(L) ++ ", found " ++ @typeName(self_type));
    if (virtual_is_const and self_type == *L)
        @compileError(where ++ ": the virtual function is const, the first parameter must be *const " ++ @typeName(L));
    for (expected.param_types[1..], actual.param_types[1..], 1..) |e, a, i| {
        if (a == null or e.? != a.?)
            @compileError(std.fmt.comptimePrint("{s}: parameter {d} must have type {s}", .{ where, i, @typeName(e.?) }));
    }
    if (actual.return_type == null or actual.return_type.? != expected.return_type.?)
        @compileError(where ++ " must return " ++ @typeName(expected.return_type.?));
}

/// The name of a virtual function as a value: an enum with one field, so that a `Thunk` type is named
/// `Thunk(<class>,.<name>)`
fn Method(comptime name: []const u8) type {
    return @Enum(u0, .exhaustive, &.{name}, &.{0});
}

/// The class that introduces virtual function `name` for the class `L`: the nearest class from `L` up whose own
/// VTable has the entry `name`
fn IntroducerOf(comptime L: type, comptime name: []const u8) type {
    var X = L;
    while (!introduces(X, name)) {
        if (!@hasField(X, "base")) @compileError(@typeName(L) ++ " and its parent classes do not introduce the virtual function " ++ name);
        X = Parent(X);
    }
    return X;
}

/// The thunk of the virtual function `method` (a `Method` value) that class `L` implements. `call` is the vtable
/// entry: it downcasts its first parameter to `L` and calls the implementation. Zig names this type
/// `Thunk(<L>,.<method>)`, so the thunk shows up in profiles and in `nm` as
/// `Core.Virtual.Thunk(<L>,.<method>).call<N>` (N is the number of parameters, including self). One type per pair of
/// class and virtual function, shared by every vtable that uses it.
fn Thunk(comptime L: type, comptime method: anytype) type {
    const name = @tagName(method);
    const FnPtr = @FieldType(IntroducerOf(L, name).VTable, name);
    const func = if (@hasDecl(L, "overrides")) @field(L, name) else @field(L.impl, name);
    const info = FnInfo(FnPtr);
    const P = info.param_types;
    const R = info.return_type.?;
    const S = P[0].?;
    return struct {
        /// The vtable entry: the thunk with the number of parameters of the virtual function
        pub const call: FnPtr = switch (P.len) {
            1 => &call1,
            2 => &call2,
            3 => &call3,
            4 => &call4,
            5 => &call5,
            6 => &call6,
            7 => &call7,
            8 => &call8,
            9 => &call9,
            10 => &call10,
            11 => &call11,
            12 => &call12,
            else => @compileError("virtual functions with more than 12 parameters (including self) are not supported, add a thunk to Virtual.zig"),
        };

        fn self(s: S) PtrLike(S, L) {
            return downcast(L, s);
        }
        fn t(comptime i: usize) type {
            return P[i].?;
        }
        fn call1(s: S) R {
            return func(self(s));
        }
        fn call2(s: S, a1: t(1)) R {
            return func(self(s), a1);
        }
        fn call3(s: S, a1: t(1), a2: t(2)) R {
            return func(self(s), a1, a2);
        }
        fn call4(s: S, a1: t(1), a2: t(2), a3: t(3)) R {
            return func(self(s), a1, a2, a3);
        }
        fn call5(s: S, a1: t(1), a2: t(2), a3: t(3), a4: t(4)) R {
            return func(self(s), a1, a2, a3, a4);
        }
        fn call6(s: S, a1: t(1), a2: t(2), a3: t(3), a4: t(4), a5: t(5)) R {
            return func(self(s), a1, a2, a3, a4, a5);
        }
        fn call7(s: S, a1: t(1), a2: t(2), a3: t(3), a4: t(4), a5: t(5), a6: t(6)) R {
            return func(self(s), a1, a2, a3, a4, a5, a6);
        }
        fn call8(s: S, a1: t(1), a2: t(2), a3: t(3), a4: t(4), a5: t(5), a6: t(6), a7: t(7)) R {
            return func(self(s), a1, a2, a3, a4, a5, a6, a7);
        }
        fn call9(s: S, a1: t(1), a2: t(2), a3: t(3), a4: t(4), a5: t(5), a6: t(6), a7: t(7), a8: t(8)) R {
            return func(self(s), a1, a2, a3, a4, a5, a6, a7, a8);
        }
        fn call10(s: S, a1: t(1), a2: t(2), a3: t(3), a4: t(4), a5: t(5), a6: t(6), a7: t(7), a8: t(8), a9: t(9)) R {
            return func(self(s), a1, a2, a3, a4, a5, a6, a7, a8, a9);
        }
        fn call11(s: S, a1: t(1), a2: t(2), a3: t(3), a4: t(4), a5: t(5), a6: t(6), a7: t(7), a8: t(8), a9: t(9), a10: t(10)) R {
            return func(self(s), a1, a2, a3, a4, a5, a6, a7, a8, a9, a10);
        }
        fn call12(s: S, a1: t(1), a2: t(2), a3: t(3), a4: t(4), a5: t(5), a6: t(6), a7: t(7), a8: t(8), a9: t(9), a10: t(10), a11: t(11)) R {
            return func(self(s), a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11);
        }
    };
}

/// Generated `deinit` entry: the C++ destructor chain. Calls `destruct` of every class from `T` up to `Root`
/// (derived first). A class declares `pub fn destruct(self: *Class) void` only if it owns members (Refs, arrays).
fn deinitChain(comptime Root: type, comptime T: type) *const fn (self: *Root) void {
    return &struct {
        fn f(self: *Root) void {
            comptime var L = T;
            inline while (true) {
                if (@hasDecl(L, "destruct")) L.destruct(downcast(L, self));
                if (L == Root) break;
                L = Parent(L);
            }
        }
    }.f;
}

/// Generated `destroy` entry: `delete this` through the virtual destructor. Runs the destructor chain and frees the
/// object with the allocator stored in the root class. Roots that are not reference counted (Phase 5: BroadPhase,
/// owned through a plain pointer like Jolt's `delete mBroadPhase`) have no `ref_count` to check.
fn destroyFn(comptime Root: type, comptime T: type) *const fn (self: *Root) void {
    return &struct {
        fn f(self: *Root) void {
            if (@hasField(Root, "ref_count")) self.ref_count.assertUnreferenced();
            const allocator = self.allocator;
            deinitChain(Root, T)(self);
            allocator.destroy(downcast(T, self));
        }
    }.f;
}

test "Virtual: levels, overrides, impl, pure virtuals, destructor chain" {
    const A = struct {
        const Self = @This();
        pub const VTable = struct {
            deinit: *const fn (self: *Self) void,
            name: *const fn (self: *const Self) []const u8,
            value: *const fn (self: *const Self, x: i32) i32,
        };
        vtable: *const VTable,
        destructed: *u32,

        pub fn name(self: *const Self) []const u8 {
            return self.vtable.name(self);
        }
        pub fn value(self: *const Self, x: i32) i32 {
            return self.vtable.value(self, x);
        }
        pub fn destruct(self: *Self) void {
            self.destructed.* += 1;
        }
        pub const impl = struct {
            pub fn value(self: *const Self, x: i32) i32 {
                _ = self;
                return x;
            }
        };
    };
    const B = struct {
        const Self = @This();
        pub const VTable = struct {
            base: A.VTable,
            extra: *const fn (self: *const Self) i32,
        };
        base: A,
        b: i32,

        pub fn extra(self: *const Self) i32 {
            const vt: *const VTable = downcast(VTable, self.base.vtable);
            return vt.extra(self);
        }
        pub fn destruct(self: *Self) void {
            self.base.destructed.* += 10;
        }
        pub const impl = struct {
            pub fn value(self: *const Self, x: i32) i32 {
                return A.impl.value(&self.base, x) + self.b; // B::Value calls A::Value
            }
        };
    };
    const C = struct {
        const Self = @This();
        pub const overrides = .{ .name, .extra };
        base: B,
        c: i32,

        const vtable = make(B.VTable, Self);

        pub fn name(self: *const Self) []const u8 {
            _ = self;
            return "C";
        }
        pub fn extra(self: *const Self) i32 {
            return upcast(A, self).value(0) * 10 + self.c; // unqualified Value() in C++: virtual call
        }
        pub fn destruct(self: *Self) void {
            self.base.base.destructed.* += 100;
        }
    };

    var destructed: u32 = 0;
    var c: C = .{ .base = .{ .base = .{ .vtable = &C.vtable.base, .destructed = &destructed }, .b = 2 }, .c = 3 };
    const a: *const A = upcast(A, &c);
    try std.testing.expectEqualStrings("C", a.name());
    try std.testing.expectEqual(@as(i32, 7), a.value(5));
    try std.testing.expectEqual(@as(i32, 23), downcast(B, a).extra());
    try std.testing.expect(downcast(C, a) == &c);
    try std.testing.expect(isDerivedFrom(C, A) and !isDerivedFrom(A, C));
    c.base.base.vtable.deinit(upcast(A, &c));
    try std.testing.expectEqual(@as(u32, 111), destructed);
}

test "Virtual: heap objects, destroy, data entries and overrides inherited from a concrete parent" {
    const RefCount = @import("Reference.zig").RefCount;

    // Root class with a reference count, the allocator that frees it and a data entry (JPH_RTTI)
    const Root = struct {
        const Self = @This();
        pub const VTable = struct {
            rtti_name: []const u8,
            deinit: *const fn (self: *Self) void,
            destroy: *const fn (self: *Self) void,
            get: *const fn (self: *const Self) i32,
            twice: *const fn (self: *const Self) i32,
        };
        pub const rtti_name = "Root";

        vtable: *const VTable,
        ref_count: RefCount = .{},
        allocator: std.mem.Allocator,
        log: *[4]u8,
        log_len: *usize,

        pub fn get(self: *const Self) i32 {
            return self.vtable.get(self);
        }
        pub fn twice(self: *const Self) i32 {
            return self.vtable.twice(self);
        }
        pub fn addRef(self: *const Self) void {
            self.ref_count.addRef();
        }
        pub fn release(self: *const Self) void {
            if (self.ref_count.release()) self.vtable.destroy(@constCast(self)); // The object is dead afterwards (Rule M exception)
        }
        fn record(self: *const Self, c: u8) void {
            self.log[self.log_len.*] = c;
            self.log_len.* += 1;
        }
        pub fn destruct(self: *Self) void {
            self.record('R');
        }
        pub const impl = struct {
            pub fn get(self: *const Self) i32 {
                _ = self;
                return 1;
            }
            pub fn twice(self: *const Self) i32 {
                return 2 * self.get(); // Virtual call
            }
        };
    };

    // A concrete class that overrides `get`
    const Concrete = struct {
        const Self = @This();
        pub const overrides = .{.get};
        pub const rtti_name = "Concrete";
        base: Root,
        value: i32,

        pub fn get(self: *const Self) i32 {
            return self.value;
        }
        pub fn destruct(self: *Self) void {
            self.base.record('C');
        }
    };

    // A class derived from the concrete class: inherits Concrete.get, overrides twice
    const Derived = struct {
        const Self = @This();
        pub const overrides = .{.twice};
        pub const rtti_name = "Derived";
        base: Concrete,

        fn create(allocator: std.mem.Allocator, value: i32, log: *[4]u8, log_len: *usize) !*Self {
            const self = try allocator.create(Self);
            self.* = .{ .base = .{ .base = .{ .vtable = vtablePtr(Root.VTable, Self), .allocator = allocator, .log = log, .log_len = log_len }, .value = value } };
            return self;
        }
        pub fn twice(self: *const Self) i32 {
            return 3 * self.base.get(); // C++ Concrete::Get() (a concrete parent: its top-level function)
        }
        pub fn destruct(self: *Self) void {
            self.base.base.record('D');
        }
    };

    try std.testing.expect(vtablePtr(Root.VTable, Derived) == vtablePtr(Root.VTable, Derived));
    try std.testing.expect(vtablePtr(Root.VTable, Derived) != vtablePtr(Root.VTable, Concrete));
    try std.testing.expectEqualStrings("Concrete", vtablePtr(Root.VTable, Concrete).rtti_name);

    var log: [4]u8 = undefined;
    var log_len: usize = 0;
    const derived = try Derived.create(std.testing.allocator, 7, &log, &log_len);
    const root: *const Root = upcast(Root, derived);
    try std.testing.expectEqualStrings("Derived", root.vtable.rtti_name);
    try std.testing.expectEqual(@as(i32, 7), root.get()); // Inherited from Concrete
    try std.testing.expectEqual(@as(i32, 21), root.twice());

    // Constness is preserved by the casts
    try std.testing.expect(@TypeOf(downcast(Concrete, root)) == *const Concrete);
    try std.testing.expect(@TypeOf(upcast(Root, derived)) == *Root);
    try std.testing.expect(downcast(Derived, root) == derived);

    // The last release runs the destructor chain (derived first) and frees the object (leak checked)
    root.addRef();
    root.release();
    try std.testing.expectEqualStrings("DCR", log[0..log_len]);
}

test "Virtual: destroy of a root without reference count" {
    // A class hierarchy owned through a plain pointer (Jolt: `delete mBroadPhase`): no ref_count in the root
    const Root = struct {
        const Self = @This();
        pub const VTable = struct {
            deinit: *const fn (self: *Self) void,
            destroy: *const fn (self: *Self) void,
        };
        vtable: *const VTable,
        allocator: std.mem.Allocator,
        destructed: *u32,
        pub const impl = struct {};
    };
    const Concrete = struct {
        const Self = @This();
        pub const overrides = .{};
        base: Root,
        buffer: []u8,

        pub fn destruct(self: *Self) void {
            self.base.allocator.free(self.buffer);
            self.base.destructed.* += 1;
        }
    };

    var destructed: u32 = 0;
    const allocator = std.testing.allocator;
    const concrete = try allocator.create(Concrete);
    concrete.* = .{ .base = .{ .vtable = vtablePtr(Root.VTable, Concrete), .allocator = allocator, .destructed = &destructed }, .buffer = try allocator.alloc(u8, 16) };
    concrete.base.vtable.destroy(&concrete.base); // Leak checked: frees the buffer and the object
    try std.testing.expectEqual(@as(u32, 1), destructed);
}

test "Virtual: checkPrefix" {
    const Base = struct { a: u32 = 1, b: f32 = 2.0 };
    const Derived = struct { a: u32 = 1, b: f32 = 2.0, c: u8 = 3 };
    comptime checkPrefix(Base, Derived);
    try std.testing.expect(isDerivedFrom(Derived, Derived));
    try std.testing.expect(!isDerivedFrom(Derived, Base)); // Flattened value types are not derived
}

test "Virtual: option-gated virtual functions (OptionalVirtual)" {
    // A root with a virtual function that only exists with a build option, built both ways (on and off)
    inline for (.{ true, false }) |enabled| {
        const Root = struct {
            const Self = @This();
            pub const VTable = struct {
                get: *const fn (self: *const Self) i32,
                draw: OptionalVirtual(enabled, *const fn (self: *const Self, out: *i32) void),
            };
            vtable: *const VTable,

            pub fn get(self: *const Self) i32 {
                return self.vtable.get(self);
            }
            /// The dispatcher only exists when the option is on (a `void` declaration otherwise)
            pub const draw = if (enabled) drawDispatch else {};
            fn drawDispatch(self: *const Self, out: *i32) void {
                self.vtable.draw(self, out);
            }
            pub const impl = struct {
                pub fn get(self: *const Self) i32 {
                    _ = self;
                    return 1;
                }
            };
        };
        // The concrete class lists the override in both configurations. It is a gated declaration: without the option
        // the body is not analyzed, so it can read a member that only exists with the option (`void` otherwise).
        const Concrete = struct {
            const Self = @This();
            pub const overrides = .{ .get, .draw };
            base: Root,
            draw_scale: if (enabled) i32 else void = if (enabled) 10 else {},

            pub fn get(self: *const Self) i32 {
                _ = self;
                return 2;
            }
            pub const draw = if (enabled) drawImpl else {};
            fn drawImpl(self: *const Self, out: *i32) void {
                out.* = self.get() * self.draw_scale;
            }
        };

        var c: Concrete = .{ .base = .{ .vtable = vtablePtr(Root.VTable, Concrete) } };
        try std.testing.expectEqual(@as(i32, 2), c.base.get());
        if (enabled) {
            var out: i32 = 0;
            c.base.draw(&out);
            try std.testing.expectEqual(@as(i32, 20), out);
            try std.testing.expect(@sizeOf(Root.VTable) == 2 * @sizeOf(usize));
        } else {
            // Compiled out: no slot in the table and no dispatcher
            try std.testing.expect(@FieldType(Root.VTable, "draw") == void);
            try std.testing.expect(@sizeOf(Root.VTable) == @sizeOf(usize));
            try std.testing.expect(@TypeOf(Root.draw) == void);
        }
    }
}

test "Virtual: thunks are named after the class and the virtual function" {
    // Profiles and `nm` show a vtable entry as Core.Virtual.Thunk(<class>,.<virtual function>).call<N>
    const Root = struct {
        const Self = @This();
        pub const VTable = struct {
            area: *const fn (self: *const Self, scale: f32) f32,
        };
        vtable: *const VTable,

        pub fn area(self: *const Self, scale: f32) f32 {
            return self.vtable.area(self, scale);
        }
        pub const impl = struct {};
    };
    const Square = struct {
        const Self = @This();
        pub const overrides = .{.area};
        base: Root,
        side: f32,

        pub fn area(self: *const Self, scale: f32) f32 {
            return self.side * self.side * scale;
        }
    };

    const square: Square = .{ .base = .{ .vtable = vtablePtr(Root.VTable, Square) }, .side = 3 };
    try std.testing.expectEqual(@as(f32, 18), square.base.area(2));

    // The vtable entry is the `call` of the named thunk type, one type per class and virtual function
    const Named = Thunk(Square, @field(Method("area"), "area"));
    try std.testing.expect(vtablePtr(Root.VTable, Square).area == Named.call);
    try std.testing.expect(Named == Thunk(Square, @field(Method("area"), "area")));
    const name = @typeName(Named);
    try std.testing.expect(std.mem.startsWith(u8, name, "Core.Virtual.Thunk("));
    try std.testing.expect(std.mem.endsWith(u8, name, ".Square,.area)"));
}
