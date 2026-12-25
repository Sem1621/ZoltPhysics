//! Port of: Jolt/Physics/Collision/Shape/ConvexHullShape.h, Jolt/Physics/Collision/Shape/ConvexHullShape.cpp
//! Status: complete
//!
//! Follows the porter template of Docs/Zolt/CollisionArchitecture.md (section 2, SphereShape.zig / BoxShape.zig):
//! - `overrides` lists every C++ `override` in header order. The hull is built with Geometry/ConvexHullBuilder.zig in
//!   `initFromSettings` (D3, Jolt's error texts; the `%g` / `%d` / `%u` of Jolt's StringFormat messages are formatted
//!   like C's printf through the C++ compatible float formatter `StringTools.cppFloat`, so the texts are identical).
//! - The arrays the shape owns (points, faces, planes, vertex indices) are allocated with the shape's allocator and freed
//!   in `destruct`; the settings own a copy of their points (`ConvexHullShapeSettings.points`, freed with the settings).
//! - The support classes are constructed in place in the caller's SupportBuffer (D9). `HullNoConvex` holds up to 256
//!   shrunk points (4 KB), it is initialized field by field in the buffer (`init(self: *HullNoConvex, ...)`), never
//!   built on the stack and copied.
//! - `CHSGetTrianglesContext` is constructed in the caller's GetTrianglesContext (D10).
//! - JPH_STACK_ALLOC in GetSubmergedVolume is a fixed array of `max_points_in_hull` entries (the number of points is at
//!   most that, checked at creation).
//! - The asserts that degenerate point clouds can violate (`mPoints.size() <= 0xff` while remapping the vertices, Jolt's
//!   release build truncates and rejects the hull afterwards, and `offset > 1.0f` in the convex radius reduction) are
//!   only checked with `Core.enable_asserts` (porting guide section 7). The asserts of the hull builder that such clouds
//!   violate are gone in Zolt, every build mode gives a hull or an error (see `ConvexHullBuilder.initialize`).
//! - CastRayHelper of a flat hull (2 faces) starts its edge loop at `mPoints[*end_vtx]`, the first vertex of the second
//!   face, not at the last vertex of the first face. This is ported as is (for a hull of 3 points the edge from the
//!   last vertex back to the first one is not tested, see the inline test).
//! - The volume, center of mass and inertia are sums over the faces, as in Jolt. A flat hull has two faces back to back:
//!   when its plane is askew or far from the origin of the points the sums are what the rounding leaves (Roadmap.md,
//!   "Degenerate input").
//! - GetStats reports Zolt's struct sizes (they differ from C++, see CollisionArchitecture.md section 8).
//! - JPH_DEBUG_RENDERER (RemainingFeaturesArchitecture.md R2, R4, R6): `draw` and `drawShrunkShape` are gated
//!   declarations. sDrawFaceOutlines is `renderer.flags.convex_hull_shape.draw_face_outlines`. Jolt's `mutable mGeometry`
//!   that Draw writes is a heap side block (`draw_cache`, `void` without `-Ddebug_renderer`) with a mutex, allocated with
//!   the shape's allocator in `initFromSettings` and `restoreBinaryState` and freed in `destruct`. It is null for a shape
//!   that was neither, which then draws nothing. Draw locks it with the renderer's io (UB10). When an allocation fails
//!   while drawing (R5) the geometry is not cached and not drawn, the face outlines are still drawn. GetSubmergedVolume
//!   draws the center of buoyancy into `opts.debug.renderer` (Jolt's DebugRenderer::sInstance).
//!
//! Signatures that differ from C++:
//! - The two settings constructors `(const Vec3 *inPoints, int inNumPoints, ...)` and `(const Array<Vec3> &, ...)`
//!   are one `init(allocator, points: []const Vec3, .{ .max_convex_radius, .material })` that copies the points (it
//!   allocates, so it returns `Allocator.Error`). `points` is an `std.ArrayList(Vec3)` owned by the settings'
//!   allocator: `try settings.points.append(settings.asShapeSettings().allocator, p)` is Jolt's `mPoints.push_back(p)`.
//! - `GetFaceVertices(inFaceIndex, inMaxVertices, outVertices)` is `getFaceVertices(face_index, out_vertices: []u32)`,
//!   `inMaxVertices` is the length of the slice.
//! - The private `CastRayHelper(inRay, outMinFraction, outMaxFraction) -> bool` returns a `CastRayHelperResult`.

const std = @import("std");
const Allocator = std.mem.Allocator;
const RTTI = @import("../../../Core/RTTI.zig").RTTI;
const Color = @import("../../../Core/Color.zig").Color;
const Core = @import("../../../Core/Core.zig");
const RMat44 = @import("../../../Math/Real.zig").RMat44;
const DebugRenderer = @import("../../../Renderer/DebugRenderer.zig").DebugRenderer;
const virtual = @import("../../../Core/Virtual.zig");
const Mutex = @import("../../../Core/Mutex.zig").Mutex;
const StaticArray = @import("../../../Core/StaticArray.zig").StaticArray;
const StreamIn = @import("../../../Core/StreamIn.zig").StreamIn;
const StreamOut = @import("../../../Core/StreamOut.zig").StreamOut;
const cppFloat = @import("../../../Core/StringTools.zig").cppFloat;
const UnorderedMap = @import("../../../Core/UnorderedMap.zig").UnorderedMap;
const AABox = @import("../../../Geometry/AABox.zig").AABox;
const ClosestPoint = @import("../../../Geometry/ClosestPoint.zig");
const ConvexHullBuilder = @import("../../../Geometry/ConvexHullBuilder.zig").ConvexHullBuilder;
const Plane = @import("../../../Geometry/Plane.zig").Plane;
const math = @import("../../../Math/Math.zig");
const Trigonometry = @import("../../../Math/Trigonometry.zig");
const Float3 = @import("../../../Math/Float3.zig").Float3;
const Mat44 = @import("../../../Math/Mat44.zig").Mat44;
const Quat = @import("../../../Math/Quat.zig").Quat;
const Vec3 = @import("../../../Math/Vec3.zig").Vec3;
const Vec4 = @import("../../../Math/Vec4.zig").Vec4;
const MassProperties = @import("../../Body/MassProperties.zig").MassProperties;
const PhysicsSettings = @import("../../PhysicsSettings.zig");
const ShapeFile = @import("Shape.zig");
const Shape = ShapeFile.Shape;
const ShapeFunctions = ShapeFile.ShapeFunctions;
const ShapeResult = ShapeFile.ShapeResult;
const ShapeSettings = ShapeFile.ShapeSettings;
const ShapeSubType = ShapeFile.ShapeSubType;
const CastRayCollector = ShapeFile.CastRayCollector;
const CollidePointCollector = ShapeFile.CollidePointCollector;
const ConvexShapeFile = @import("ConvexShape.zig");
const ConvexShape = ConvexShapeFile.ConvexShape;
const ConvexShapeSettings = ConvexShapeFile.ConvexShapeSettings;
const PolyhedronSubmergedVolumeCalculator = @import("PolyhedronSubmergedVolumeCalculator.zig").PolyhedronSubmergedVolumeCalculator;
const ScaleHelpers = @import("ScaleHelpers.zig");
const SubShapeIDFile = @import("SubShapeID.zig");
const SubShapeID = SubShapeIDFile.SubShapeID;
const SubShapeIDCreator = SubShapeIDFile.SubShapeIDCreator;
const PhysicsMaterial = @import("../PhysicsMaterial.zig").PhysicsMaterial;
const RayCastFile = @import("../RayCast.zig");
const RayCast = RayCastFile.RayCast;
const RayCastSettings = RayCastFile.RayCastSettings;
const RayCastResult = @import("../CastResult.zig").RayCastResult;
const ShapeFilter = @import("../ShapeFilter.zig").ShapeFilter;
const TransformedShape = @import("../TransformedShape.zig").TransformedShape;
const CollideSoftBodyVertexIterator = @import("../CollideSoftBodyVertexIterator.zig").CollideSoftBodyVertexIterator;
const Registry = @import("../CollisionDispatch.zig").Registry;

/// Class that constructs a ConvexHullShape
pub const ConvexHullShapeSettings = struct {
    /// JPH_DECLARE_SERIALIZABLE_VIRTUAL / JPH_IMPLEMENT_SERIALIZABLE_VIRTUAL(ConvexHullShapeSettings)
    pub const rtti = RTTI.declare(@This(), .{
        .name = "ConvexHullShapeSettings",
        .kind = .virtual,
        .bases = &.{ConvexShapeSettings},
        .attributes = &.{
            .attr("mPoints", .points),
            .attr("mMaxConvexRadius", .max_convex_radius),
            .attr("mMaxErrorConvexRadius", .max_error_convex_radius),
            .attr("mHullTolerance", .hull_tolerance),
        },
    });

    /// The virtual functions this class overrides (C++ `override`)
    pub const overrides = .{.createShape};

    base: ConvexShapeSettings,
    /// Points to create the hull from. Note that these points don't need to be the vertices of the convex hull, they can contain interior points or points on faces/edges.
    /// (allocated with the allocator of the settings, `asShapeSettings().allocator`)
    points: std.ArrayList(Vec3) = .empty,
    /// Convex radius as supplied by the constructor. Note that during hull creation the convex radius can be made smaller if the value is too big for the hull.
    max_convex_radius: f32 = 0.0,
    /// Maximum distance between the shrunk hull + convex radius and the actual hull.
    max_error_convex_radius: f32 = 0.05,
    /// Points are allowed this far outside of the hull (increasing this yields a hull with less vertices). Note that the actual used value can be larger if the points of the hull are far apart.
    hull_tolerance: f32 = 1.0e-3,

    /// Default constructor for deserialization
    pub fn initDefault(allocator: Allocator) ConvexHullShapeSettings {
        return .{ .base = .init(ConvexHullShapeSettings, allocator, null) };
    }

    /// new ConvexHullShapeSettings (RTTI create): reference count 0, the last release() destroys it
    pub fn createDefault(allocator: Allocator) Allocator.Error!*ConvexHullShapeSettings {
        const self = try allocator.create(ConvexHullShapeSettings);
        self.* = .initDefault(allocator);
        return self;
    }

    /// Create a convex hull from points and maximum convex radius max_convex_radius, the radius is automatically lowered if the hull requires it.
    /// (internally this will be subtracted so the total size will not grow with the convex radius).
    /// The points are copied (both C++ constructors: `(const Vec3 *inPoints, int inNumPoints, ...)` and `(const Array<Vec3> &inPoints, ...)`).
    pub fn init(allocator: Allocator, points: []const Vec3, opts: struct { max_convex_radius: f32 = PhysicsSettings.default_convex_radius, material: ?*const PhysicsMaterial = null }) Allocator.Error!ConvexHullShapeSettings {
        var point_list: std.ArrayList(Vec3) = .empty;
        try point_list.appendSlice(allocator, points);
        return .{ .base = .init(ConvexHullShapeSettings, allocator, opts.material), .points = point_list, .max_convex_radius = opts.max_convex_radius };
    }

    /// new ConvexHullShapeSettings(...): reference count 0, freed by the last release()
    pub fn create(allocator: Allocator, points: []const Vec3, opts: struct { max_convex_radius: f32 = PhysicsSettings.default_convex_radius, material: ?*const PhysicsMaterial = null }) Allocator.Error!*ConvexHullShapeSettings {
        const self = try allocator.create(ConvexHullShapeSettings);
        errdefer allocator.destroy(self);
        self.* = try .init(allocator, points, .{ .max_convex_radius = opts.max_convex_radius, .material = opts.material });
        return self;
    }

    /// ~ConvexHullShapeSettings (frees the points)
    pub fn destruct(self: *ConvexHullShapeSettings) void {
        self.points.deinit(self.base.base.allocator);
    }

    /// Upcast (mutable: createShape writes the cache)
    pub fn asShapeSettings(self: *ConvexHullShapeSettings) *ShapeSettings {
        return &self.base.base;
    }

    /// Destructor of settings that are not on the heap
    pub fn deinit(self: *ConvexHullShapeSettings) void {
        self.asShapeSettings().deinit();
    }

    // See: ShapeSettings
    pub fn createShape(self: *ConvexHullShapeSettings, allocator: Allocator) Allocator.Error!ShapeResult {
        return ShapeSettings.createCached(ConvexHullShape, self, allocator);
    }
};

/// A convex hull
pub const ConvexHullShape = struct {
    /// Concrete class: `Shape.cast(ConvexHullShape)` checks the sub shape type
    pub const shape_sub_type: ShapeSubType = .convex_hull;

    /// The virtual functions this class overrides (C++ `override`, header order), checked by the vtable builder
    pub const overrides = .{ .getCenterOfMass, .getLocalBounds, .getInnerRadius, .getMassProperties, .getSurfaceNormal, .getSupportingFace, .getSupportFunction, .getSubmergedVolume, .draw, .castRay, .castRayCollector, .collidePoint, .collideSoftBodyVertices, .getTrianglesStart, .getTrianglesNext, .saveBinaryState, .getStats, .getVolume, .restoreBinaryState };

    /// Maximum amount of points supported in a convex hull. Note that while constructing a hull, interior points are discarded so you can provide more points.
    /// The ConvexHullShapeSettings::Create function will return an error when too many points are provided.
    pub const max_points_in_hull = 256;

    pub const Face = extern struct {
        /// First index in vertex_idx to use
        first_vertex: u16,
        /// Number of vertices in the vertex_idx to use
        num_vertices: u16 = 0,

        comptime {
            std.debug.assert(@sizeOf(Face) == 4); // Unexpected size
            std.debug.assert(@alignOf(Face) == 2); // Unexpected alignment
        }
    };

    pub const Point = struct {
        /// Position of vertex
        position: Vec3,
        /// Number of faces in the face array below
        num_faces: i32 = 0,
        /// Indices of 3 neighboring faces with the biggest difference in normal (used to shift vertices for convex radius)
        faces: [3]i32 = .{ -1, -1, -1 },

        comptime {
            std.debug.assert(@sizeOf(Point) == 32); // Unexpected size
            std.debug.assert(@alignOf(Point) == 16); // Unexpected alignment (JPH_VECTOR_ALIGNMENT)
        }
    };

    base: ConvexShape,
    /// Center of mass of this convex hull (uninitialized in Jolt)
    center_of_mass: Vec3 = Vec3.zero(),
    /// Inertia matrix assuming density is 1 (needs to be multiplied by density) (uninitialized in Jolt)
    inertia: Mat44 = Mat44.zero(),
    /// Local bounding box for the convex hull
    local_bounds: AABox = .empty,
    /// Points on the convex hull surface
    points: std.ArrayList(Point) = .empty,
    /// Faces of the convex hull surface
    faces: std.ArrayList(Face) = .empty,
    /// Planes for the faces (1-on-1 with faces array, separate because they need to be 16 byte aligned)
    planes: std.ArrayList(Plane) = .empty,
    /// A list of vertex indices (indexing in points) for each of the faces
    vertex_idx: std.ArrayList(u8) = .empty,
    /// Convex radius
    convex_radius: f32 = 0.0,
    /// Total volume of the convex hull (uninitialized in Jolt)
    volume: f32 = 0.0,
    /// Radius of the biggest sphere that fits entirely in the convex hull
    inner_radius: f32 = math.flt_max,

    /// The draw cache (JPH_DEBUG_RENDERER, R6): Jolt's `mutable DebugRenderer::GeometryRef mGeometry`
    draw_cache: if (Core.debug_renderer) ?*DrawCache else void = if (Core.debug_renderer) null else {},

    // static bool sDrawFaceOutlines (Draw the outlines of the faces of the convex hull when drawing the shape,
    // JPH_DEBUG_RENDERER) is `renderer.flags.convex_hull_shape.draw_face_outlines` (R4)

    /// Zolt (R6): the members that Jolt's const Draw writes, in a heap block behind a mutex
    pub const DrawCache = struct {
        mutex: Mutex = .{},
        geometry: DebugRenderer.GeometryRef = .empty,
    };

    /// Zolt (R6): allocate the draw cache in a fallible construction path (once)
    fn createDrawCache(self: *ConvexHullShape) Allocator.Error!void {
        if (self.draw_cache == null) {
            const cache = try self.base.base.allocator.create(DrawCache);
            cache.* = .{};
            self.draw_cache = cache;
        }
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Construction (C++ constructors)

    /// ConvexHullShape(): default constructor, used by restoreFromBinaryState (ShapeFunctions.construct) and by createCached
    pub fn initDefault(allocator: Allocator) ConvexHullShape {
        return .{ .base = .init(ConvexHullShape, allocator, shape_sub_type, null) };
    }

    /// ConvexHullShape(const ConvexHullShapeSettings &inSettings, ShapeResult &outResult): base part first, then the C++ body.
    /// On the stack: `var shape = ConvexHullShape.initDefault(allocator); try shape.initFromSettings(...)`, then
    /// `asShape().setEmbedded()` and finally `asShapeMut().deinit()` (frees the arrays).
    pub fn initFromSettings(self: *ConvexHullShape, settings: *const ConvexHullShapeSettings, result: *ShapeResult, allocator: Allocator) Allocator.Error!void {
        if (Core.debug_renderer) try self.createDrawCache();
        self.base.initFromSettings(&settings.base, result);
        self.convex_radius = settings.max_convex_radius;

        const shape_allocator = self.base.base.allocator;
        const settings_points = settings.points.items;

        // Check convex radius
        if (self.convex_radius < 0.0) {
            result.setError("Invalid convex radius");
            return;
        }

        // Build convex hull
        var builder = ConvexHullBuilder.init(allocator, settings_points);
        defer builder.deinit();
        const build_result = try builder.initialize(max_points_in_hull, settings.hull_tolerance);
        if (build_result.result != .success and build_result.result != .max_vertices_reached) {
            result.setError(build_result.error_message.?);
            return;
        }
        const builder_faces = builder.getFaces();

        // Check the consistency of the resulting hull if we fully built it
        if (build_result.result == .success) {
            const max_error = builder.determineMaxError();
            if (max_error.max_error > 4.0 * math.max(max_error.coplanar_distance, settings.hull_tolerance)) { // Coplanar distance could be bigger than the allowed tolerance if the points are far apart
                result.setErrorFmt("Hull building failed, point {d} had an error of {f} (relative to tolerance: {f})", .{ max_error.max_error_position_idx, cppFloat(max_error.max_error), cppFloat(max_error.max_error / settings.hull_tolerance) });
                return;
            }
        }

        // Calculate center of mass and volume
        const center_of_mass_and_volume = builder.getCenterOfMassAndVolume();
        self.center_of_mass = center_of_mass_and_volume.center_of_mass;
        self.volume = center_of_mass_and_volume.volume;

        // Calculate covariance matrix
        // See:
        // - Why the inertia tensor is the inertia tensor - Jonathan Blow (http://number-none.com/blow/inertia/deriving_i.html)
        // - How to find the inertia tensor (or other mass properties) of a 3D solid body represented by a triangle mesh (Draft) - Jonathan Blow, Atman J Binstock (http://number-none.com/blow/inertia/bb_inertia.doc)
        const one_60th = @as(f32, 1.0) / 60.0;
        const one_120th = @as(f32, 1.0) / 120.0;
        const covariance_canonical = Mat44.init(Vec4.init(one_60th, one_120th, one_120th, 0), Vec4.init(one_120th, one_60th, one_120th, 0), Vec4.init(one_120th, one_120th, one_60th, 0), Vec4.init(0, 0, 0, 1));
        var covariance_matrix = Mat44.zero();
        for (builder_faces) |f| {
            // Fourth point of the tetrahedron is at the center of mass, we subtract it from the other points so we get a tetrahedron with one vertex at zero
            // The first point on the face will be used to form a triangle fan
            var e = f.first_edge.?;
            const v1 = settings_points[@intCast(e.start_idx)].sub(self.center_of_mass);

            // Get the 2nd point
            e = e.next_edge.?;
            var v2 = settings_points[@intCast(e.start_idx)].sub(self.center_of_mass);

            // Loop over the triangle fan
            e = e.next_edge.?;
            while (e != f.first_edge.?) : (e = e.next_edge.?) {
                const v3 = settings_points[@intCast(e.start_idx)].sub(self.center_of_mass);

                // Affine transform that transforms a unit tetrahedron (with vertices (0, 0, 0), (1, 0, 0), (0, 1, 0) and (0, 0, 1) to this tetrahedron
                const a = Mat44.init(Vec4.fromVec3W(v1, 0), Vec4.fromVec3W(v2, 0), Vec4.fromVec3W(v3, 0), Vec4.init(0, 0, 0, 1));

                // Calculate covariance matrix for this tetrahedron
                const det_a = a.getDeterminant3x3();
                const c = a.mul(covariance_canonical).mul(a.transposed()).mulScalar(det_a);

                // Add it
                covariance_matrix = covariance_matrix.add(c);

                // Prepare for next triangle
                v2 = v3;
            }
        }

        // Calculate inertia matrix assuming density is 1, note that element (3, 3) is garbage
        self.inertia = Mat44.identity().mulScalar(covariance_matrix.get(0, 0) + covariance_matrix.get(1, 1) + covariance_matrix.get(2, 2)).sub(covariance_matrix);

        // Convert polygons from the builder to our internal representation
        const VtxMap = UnorderedMap(i32, u8, .{});
        var vertex_map: VtxMap = .empty;
        defer vertex_map.deinit(allocator);
        try vertex_map.ensureTotalCapacity(allocator, @intCast(settings_points.len));
        for (builder_faces) |builder_face| {
            // Determine where the vertices go
            std.debug.assert(self.vertex_idx.items.len <= 0xFFFF);
            const first_vertex: u16 = @truncate(self.vertex_idx.items.len);
            var num_vertices: u16 = 0;

            // Loop over vertices in face
            var edge = builder_face.first_edge.?;
            while (true) {
                // Remap to new index, not all points in the original input set are required to form the hull
                var new_idx: u8 = undefined;
                const original_idx = edge.start_idx;
                if (vertex_map.find(original_idx)) |m| {
                    // Found, reuse
                    new_idx = m.value;
                } else {
                    // This is a new point
                    // Make relative to center of mass
                    const p = settings_points[@intCast(original_idx)].sub(self.center_of_mass);

                    // Update local bounds
                    self.local_bounds.encapsulateVec3(p);

                    // Add to point list
                    if (Core.enable_asserts) std.debug.assert(self.points.items.len <= 0xff); // Jolt's release build truncates, the hull is rejected below
                    new_idx = @truncate(self.points.items.len);
                    try self.points.append(shape_allocator, .{ .position = p });
                    (try vertex_map.getOrPutValue(allocator, original_idx, 0)).* = new_idx;
                }

                // Append to vertex list
                std.debug.assert(self.vertex_idx.items.len < 0xffff);
                try self.vertex_idx.append(shape_allocator, new_idx);
                num_vertices += 1;

                edge = edge.next_edge.?;
                if (edge == builder_face.first_edge.?) break;
            }

            // Add face
            try self.faces.append(shape_allocator, .{ .first_vertex = first_vertex, .num_vertices = num_vertices });

            // Add plane
            const plane = Plane.fromPointAndNormal(builder_face.centroid.sub(self.center_of_mass), builder_face.normal.normalized());
            try self.planes.append(shape_allocator, plane);
        }

        // Test if GetSupportFunction can support this many points
        if (self.points.items.len > max_points_in_hull) {
            result.setErrorFmt("Internal error: Too many points in hull ({d}), max allowed {d}", .{ @as(u32, @intCast(self.points.items.len)), @as(i32, max_points_in_hull) });
            return;
        }

        var faces: std.ArrayList(i32) = .empty;
        defer faces.deinit(allocator);
        for (0..self.points.items.len) |p| {
            // For each point, find faces that use the point
            faces.clearRetainingCapacity();
            for (self.faces.items, 0..) |face, f| {
                for (0..face.num_vertices) |v| {
                    if (self.vertex_idx.items[face.first_vertex + v] == p) {
                        try faces.append(allocator, @intCast(f));
                        break;
                    }
                }
            }

            if (faces.items.len < 2) {
                result.setError("A point must be connected to 2 or more faces!");
                return;
            }

            // Find the 3 normals that form the largest tetrahedron
            // The largest tetrahedron we can get is ((1, 0, 0) x (0, 1, 0)) . (0, 0, 1) = 1, if the volume is only 5% of that,
            // the three vectors are too coplanar and we fall back to using only 2 plane normals
            var biggest_volume: f32 = 0.05;
            var best3 = [3]i32{ -1, -1, -1 };

            // When using 2 normals, we get the two with the biggest angle between them with a minimal difference of 1 degree
            // otherwise we fall back to just using 1 plane normal
            var smallest_dot = Trigonometry.cos(math.degreesToRadians(1.0));
            var best2 = [2]i32{ -1, -1 };

            for (0..faces.items.len) |face1| {
                const normal1 = self.planes.items[@intCast(faces.items[face1])].getNormal();
                for (face1 + 1..faces.items.len) |face2| {
                    const normal2 = self.planes.items[@intCast(faces.items[face2])].getNormal();
                    const cross = normal1.cross(normal2);

                    // Determine the 2 face normals that are most apart
                    const dot = normal1.dot(normal2);
                    if (dot < smallest_dot) {
                        smallest_dot = dot;
                        best2[0] = faces.items[face1];
                        best2[1] = faces.items[face2];
                    }

                    // Determine the 3 face normals that form the largest tetrahedron
                    for (face2 + 1..faces.items.len) |face3| {
                        const normal3 = self.planes.items[@intCast(faces.items[face3])].getNormal();
                        const volume = @abs(cross.dot(normal3));
                        if (volume > biggest_volume) {
                            biggest_volume = volume;
                            best3[0] = faces.items[face1];
                            best3[1] = faces.items[face2];
                            best3[2] = faces.items[face3];
                        }
                    }
                }
            }

            // If we didn't find 3 planes, use 2, if we didn't find 2 use 1
            var chosen: StaticArray(i32, 3) = .empty;
            if (best3[0] != -1) {
                chosen = .fromSlice(&best3);
            } else if (best2[0] != -1) {
                chosen = .fromSlice(&best2);
            } else {
                chosen.append(faces.items[0]);
            }

            // Copy the faces to the points buffer
            const point = &self.points.items[p];
            point.num_faces = @intCast(chosen.len);
            for (chosen.constSlice(), 0..) |face, i|
                point.faces[i] = face;
        }

        // If the convex radius is already zero, there's no point in further reducing it
        if (self.convex_radius > 0.0) {
            // Find out how thin the hull is by walking over all planes and checking the thickness of the hull in that direction
            var min_size: f32 = math.flt_max;
            for (self.planes.items) |plane| {
                // Take the point that is furthest away from the plane as thickness of this hull
                var max_dist: f32 = 0.0;
                for (self.points.items) |point| {
                    const dist = -plane.signedDistance(point.position); // Point is always behind plane, so we need to negate
                    if (dist > max_dist)
                        max_dist = dist;
                }
                min_size = math.min(min_size, max_dist);
            }

            // We need to fit in 2x the convex radius in min_size, so reduce the convex radius if it's bigger than that
            self.convex_radius = math.min(self.convex_radius, 0.5 * min_size);
        }

        // Now walk over all points and see if we have to further reduce the convex radius because of sharp edges
        if (self.convex_radius > 0.0) {
            for (self.points.items) |point| {
                if (point.num_faces != 1) { // If we have a single face, shifting back is easy and we don't need to reduce the convex radius
                    // Get first two planes
                    const p1 = self.planes.items[@intCast(point.faces[0])];
                    const p2 = self.planes.items[@intCast(point.faces[1])];
                    var p3: Plane = undefined;
                    var offset_mask: Vec3 = undefined;

                    if (point.num_faces == 3) {
                        // Get third plane
                        p3 = self.planes.items[@intCast(point.faces[2])];

                        // All 3 planes will be offset by the convex radius
                        offset_mask = Vec3.replicate(1);
                    } else {
                        // Third plane has normal perpendicular to the other two planes and goes through the vertex position
                        std.debug.assert(point.num_faces == 2);
                        p3 = Plane.fromPointAndNormal(point.position, p1.getNormal().cross(p2.getNormal()));

                        // Only the first and 2nd plane will be offset, the 3rd plane is only there to guide the intersection point
                        offset_mask = Vec3.init(1, 1, 0);
                    }

                    // Plane equation: point . normal + constant = 0
                    // Offsetting the plane backwards with convex radius r: point . normal + constant + r = 0
                    // To find the intersection 'point' of 3 planes we solve:
                    // |n1x n1y n1z| |x|     | r + c1 |
                    // |n2x n2y n2z| |y| = - | r + c2 | <=> n point = -r (1, 1, 1) - (c1, c2, c3)
                    // |n3x n3y n3z| |z|     | r + c3 |
                    // Where point = (x, y, z), n1x is the x component of the first plane, c1 = plane constant of plane 1, etc.
                    // The relation between how much the intersection point shifts as a function of r is: -r * n^-1 (1, 1, 1) = r * offset
                    // Where offset = -n^-1 (1, 1, 1) or -n^-1 (1, 1, 0) in case only the first 2 planes are offset
                    // The error that is introduced by a convex radius r is: error = r * |offset| - r
                    // So the max convex radius given error is: r = error / (|offset| - 1)
                    const n = Mat44.init(Vec4.fromVec3W(p1.getNormal(), 0), Vec4.fromVec3W(p2.getNormal(), 0), Vec4.fromVec3W(p3.getNormal(), 0), Vec4.init(0, 0, 0, 1)).transposed();
                    const det_n = n.getDeterminant3x3();
                    if (det_n == 0.0) {
                        // If the determinant is zero, the matrix is not invertible so no solution exists to move the point backwards and we have to choose a convex radius of zero
                        self.convex_radius = 0.0;
                        break;
                    }
                    const adj_n = n.adjointed3x3();
                    const offset = adj_n.mulVec3(offset_mask).divScalar(det_n).length();
                    if (Core.enable_asserts) std.debug.assert(offset > 1.0); // Degenerate hulls (planes with NaN normals) violate this, Jolt's release build continues
                    const max_convex_radius = settings.max_error_convex_radius / (offset - 1.0);
                    self.convex_radius = math.min(self.convex_radius, max_convex_radius);
                }
            }
        }

        // Calculate the inner radius by getting the minimum distance from the origin to the planes of the hull
        self.inner_radius = math.flt_max;
        for (self.planes.items) |p|
            self.inner_radius = math.min(self.inner_radius, -p.getConstant());
        self.inner_radius = math.max(@as(f32, 0.0), self.inner_radius); // Clamp against zero, this should do nothing as the shape is centered around the center of mass but for flat convex hulls there may be numerical round off issues

        result.set(.init(self.asShapeMut()));
    }

    /// ~ConvexHullShape (frees the arrays and the draw cache)
    pub fn destruct(self: *ConvexHullShape) void {
        const allocator = self.base.base.allocator;
        self.points.deinit(allocator);
        self.faces.deinit(allocator);
        self.planes.deinit(allocator);
        self.vertex_idx.deinit(allocator);
        if (Core.debug_renderer) {
            if (self.draw_cache) |cache| {
                cache.geometry.deinit();
                allocator.destroy(cache);
            }
        }
    }

    /// Upcasts (implicit in C++)
    pub fn asShape(self: *const ConvexHullShape) *const Shape {
        return &self.base.base;
    }

    pub fn asShapeMut(self: *ConvexHullShape) *Shape {
        return &self.base.base;
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Non virtual functions

    /// Get the convex radius of this convex hull
    pub fn getConvexRadius(self: *const ConvexHullShape) f32 {
        return self.convex_radius;
    }

    /// Get the planes of this convex hull
    pub fn getPlanes(self: *const ConvexHullShape) []const Plane {
        return self.planes.items;
    }

    /// Get the number of vertices in this convex hull
    pub fn getNumPoints(self: *const ConvexHullShape) u32 {
        return @intCast(self.points.items.len);
    }

    /// Get a vertex of this convex hull relative to the center of mass
    pub fn getPoint(self: *const ConvexHullShape, index: u32) Vec3 {
        return self.points.items[index].position;
    }

    /// Get the number of faces in this convex hull
    pub fn getNumFaces(self: *const ConvexHullShape) u32 {
        return @intCast(self.faces.items.len);
    }

    /// Get the number of vertices in a face
    pub fn getNumVerticesInFace(self: *const ConvexHullShape, face_index: u32) u32 {
        return self.faces.items[face_index].num_vertices;
    }

    /// Get the vertices indices of a face
    /// @param face_index Index of the face.
    /// @param out_vertices Array of vertices indices (its length is the maximum number of vertices to return), the vertices are returned in counter clockwise order and the positions can be obtained using getPoint(index).
    /// @return Number of vertices in face, if this is bigger than out_vertices.len, not all vertices were retrieved.
    pub fn getFaceVertices(self: *const ConvexHullShape, face_index: u32, out_vertices: []u32) u32 {
        const face = self.faces.items[face_index];
        const first_vertex = self.vertex_idx.items[face.first_vertex..];
        const num_vertices = @min(@as(usize, face.num_vertices), out_vertices.len);
        for (0..num_vertices) |i|
            out_vertices[i] = first_vertex[i];
        return face.num_vertices;
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Overrides of virtual functions

    // See Shape::GetCenterOfMass
    pub fn getCenterOfMass(self: *const ConvexHullShape) Vec3 {
        return self.center_of_mass;
    }

    // See Shape::GetLocalBounds
    pub fn getLocalBounds(self: *const ConvexHullShape) AABox {
        return self.local_bounds;
    }

    // See Shape::GetInnerRadius
    pub fn getInnerRadius(self: *const ConvexHullShape) f32 {
        return self.inner_radius;
    }

    // See Shape::GetMassProperties
    pub fn getMassProperties(self: *const ConvexHullShape) MassProperties {
        var p: MassProperties = .{};

        const density = self.base.getDensity();

        // Calculate mass
        p.mass = density * self.volume;

        // Calculate inertia matrix
        p.inertia = self.inertia.mulScalar(density);
        p.inertia.set(3, 3, 1.0);

        return p;
    }

    // See Shape::GetSurfaceNormal
    pub fn getSurfaceNormal(self: *const ConvexHullShape, sub_shape_id: SubShapeID, local_surface_position: Vec3) Vec3 {
        std.debug.assert(sub_shape_id.isEmpty()); // Invalid subshape ID

        const first_plane = self.planes.items[0];
        var best_normal = first_plane.getNormal();
        var best_dist = @abs(first_plane.signedDistance(local_surface_position));

        // Find the face that has the shortest distance to the surface point
        for (1..self.faces.items.len) |i| {
            const plane = self.planes.items[i];
            const plane_normal = plane.getNormal();
            const dist = @abs(plane.signedDistance(local_surface_position));
            if (dist < best_dist) {
                best_dist = dist;
                best_normal = plane_normal;
            }
        }

        return best_normal;
    }

    // See Shape::GetSupportingFace
    pub fn getSupportingFace(self: *const ConvexHullShape, sub_shape_id: SubShapeID, direction: Vec3, scale: Vec3, center_of_mass_transform: Mat44, out_vertices: *Shape.SupportingFace) void {
        std.debug.assert(sub_shape_id.isEmpty()); // Invalid subshape ID

        const inv_scale = scale.reciprocal();

        // Need to transform the plane normals using scale
        // Transforming a direction with matrix M is done through multiplying by (M^-1)^T
        // In this case M is a diagonal matrix with the scale vector, so we need to multiply our normal by 1 / scale and renormalize afterwards
        const plane0_normal = inv_scale.mul(self.planes.items[0].getNormal());
        var best_dot = plane0_normal.dot(direction) / plane0_normal.length();
        var best_face_idx: usize = 0;

        for (1..self.planes.items.len) |i| {
            const plane_normal = inv_scale.mul(self.planes.items[i].getNormal());
            const dot = plane_normal.dot(direction) / plane_normal.length();
            if (dot < best_dot) {
                best_dot = dot;
                best_face_idx = i;
            }
        }

        // Get vertices
        const best_face = self.faces.items[best_face_idx];
        const vertices = self.vertex_idx.items[best_face.first_vertex..][0..best_face.num_vertices];

        // If we have more than 1/2 the capacity of out_vertices worth of vertices, we start skipping vertices (note we can't fill the buffer completely since extra edges will be generated by clipping).
        // TODO: This really needs a better algorithm to determine which vertices are important!
        const max_vertices_to_return: i32 = Shape.SupportingFace.capacity / 2;
        const delta_vtx: i32 = @divTrunc(@as(i32, best_face.num_vertices) + max_vertices_to_return, max_vertices_to_return);

        // Calculate transform with scale
        const transform = center_of_mass_transform.preScaled(scale);

        if (ScaleHelpers.isInsideOut(scale)) {
            // Flip winding of supporting face
            var v: i32 = @as(i32, best_face.num_vertices) - 1;
            while (v >= 0) : (v -= delta_vtx)
                out_vertices.append(transform.mulVec3(self.points.items[vertices[@intCast(v)]].position));
        } else {
            // Normal winding of supporting face
            var v: i32 = 0;
            while (v < best_face.num_vertices) : (v += delta_vtx)
                out_vertices.append(transform.mulVec3(self.points.items[vertices[@intCast(v)]].position));
        }
    }

    // See ConvexShape::GetSupportFunction
    pub fn getSupportFunction(self: *const ConvexHullShape, mode: ConvexShape.SupportMode, buffer: *ConvexShape.SupportBuffer, scale: Vec3) *const ConvexShape.Support {
        // If there's no convex radius, we don't need to shrink the hull
        if (self.convex_radius == 0.0) {
            if (ScaleHelpers.isNotScaled(scale)) {
                const support = buffer.emplace(HullWithConvex);
                support.* = .init(self);
                return &support.base;
            } else {
                const support = buffer.emplace(HullWithConvexScaled);
                support.* = .init(self, scale);
                return &support.base;
            }
        }

        switch (mode) {
            .include_convex_radius, .default => {
                if (ScaleHelpers.isNotScaled(scale)) {
                    const support = buffer.emplace(HullWithConvex);
                    support.* = .init(self);
                    return &support.base;
                } else {
                    const support = buffer.emplace(HullWithConvexScaled);
                    support.* = .init(self, scale);
                    return &support.base;
                }
            },

            .exclude_convex_radius => {
                if (ScaleHelpers.isNotScaled(scale)) {
                    // Create support function
                    const hull = buffer.emplace(HullNoConvex);
                    hull.init(self.convex_radius);
                    const transformed_points = hull.getPoints();
                    std.debug.assert(self.points.items.len <= max_points_in_hull); // Not enough space, this should have been caught during shape creation!

                    for (self.points.items) |point| {
                        var new_point: Vec3 = undefined;

                        if (point.num_faces == 1) {
                            // Simply shift back by the convex radius using our 1 plane
                            new_point = point.position.sub(self.planes.items[@intCast(point.faces[0])].getNormal().mulScalar(self.convex_radius));
                        } else {
                            // Get first two planes and offset inwards by convex radius
                            const p1 = self.planes.items[@intCast(point.faces[0])].offset(-self.convex_radius);
                            const p2 = self.planes.items[@intCast(point.faces[1])].offset(-self.convex_radius);
                            var p3: Plane = undefined;

                            if (point.num_faces == 3) {
                                // Get third plane and offset inwards by convex radius
                                p3 = self.planes.items[@intCast(point.faces[2])].offset(-self.convex_radius);
                            } else {
                                // Third plane has normal perpendicular to the other two planes and goes through the vertex position
                                std.debug.assert(point.num_faces == 2);
                                p3 = Plane.fromPointAndNormal(point.position, p1.getNormal().cross(p2.getNormal()));
                            }

                            // Find intersection point between the three planes
                            new_point = Plane.intersectPlanes(p1, p2, p3) orelse
                                // Fallback: Just push point back using the first plane
                                point.position.sub(p1.getNormal().mulScalar(self.convex_radius));
                        }

                        // Add point
                        transformed_points.append(new_point);
                    }

                    return &hull.base;
                } else {
                    // Calculate scaled convex radius
                    const convex_radius = ScaleHelpers.scaleConvexRadius(self.convex_radius, scale);

                    // Create new support function
                    const hull = buffer.emplace(HullNoConvex);
                    hull.init(convex_radius);
                    const transformed_points = hull.getPoints();
                    std.debug.assert(self.points.items.len <= max_points_in_hull); // Not enough space, this should have been caught during shape creation!

                    // Precalculate inverse scale
                    const inv_scale = scale.reciprocal();

                    for (self.points.items) |point| {
                        // Calculate scaled position
                        const pos = scale.mul(point.position);

                        // Transform normals for plane 1 with scale
                        const n1 = inv_scale.mul(self.planes.items[@intCast(point.faces[0])].getNormal()).normalized();

                        var new_point: Vec3 = undefined;

                        if (point.num_faces == 1) {
                            // Simply shift back by the convex radius using our 1 plane
                            new_point = pos.sub(n1.mulScalar(convex_radius));
                        } else {
                            // Transform normals for plane 2 with scale
                            const n2 = inv_scale.mul(self.planes.items[@intCast(point.faces[1])].getNormal()).normalized();

                            // Get first two planes and offset inwards by convex radius
                            const p1 = Plane.fromPointAndNormal(pos, n1).offset(-convex_radius);
                            const p2 = Plane.fromPointAndNormal(pos, n2).offset(-convex_radius);
                            var p3: Plane = undefined;

                            if (point.num_faces == 3) {
                                // Transform last normal with scale
                                const n3 = inv_scale.mul(self.planes.items[@intCast(point.faces[2])].getNormal()).normalized();

                                // Get third plane and offset inwards by convex radius
                                p3 = Plane.fromPointAndNormal(pos, n3).offset(-convex_radius);
                            } else {
                                // Third plane has normal perpendicular to the other two planes and goes through the vertex position
                                std.debug.assert(point.num_faces == 2);
                                p3 = Plane.fromPointAndNormal(pos, n1.cross(n2));
                            }

                            // Find intersection point between the three planes
                            new_point = Plane.intersectPlanes(p1, p2, p3) orelse
                                // Fallback: Just push point back using the first plane
                                pos.sub(n1.mulScalar(convex_radius));
                        }

                        // Add point
                        transformed_points.append(new_point);
                    }

                    return &hull.base;
                }
            },
        }
    }

    // See Shape::GetSubmergedVolume
    pub fn getSubmergedVolume(self: *const ConvexHullShape, center_of_mass_transform: Mat44, scale: Vec3, surface: Plane, opts: Shape.SubmergedVolumeOptions) Shape.SubmergedVolume {
        // Trivially calculate total volume
        const abs_scale = scale.abs();
        const total_volume = self.volume * abs_scale.getX() * abs_scale.getY() * abs_scale.getZ();

        // Check if shape has been scaled inside out
        const is_inside_out = ScaleHelpers.isInsideOut(scale);

        // Convert the points to world space and determine the distance to the surface
        const num_points: u32 = @intCast(self.points.items.len);
        var buffer: [max_points_in_hull]PolyhedronSubmergedVolumeCalculator.Point = undefined; // JPH_STACK_ALLOC(num_points * sizeof(Point)), at most max_points_in_hull points
        var submerged_vol_calc = PolyhedronSubmergedVolumeCalculator.init(center_of_mass_transform.mul(Mat44.scaleVec3(scale)), .init(&self.points.items[0].position, .{ .stride = @sizeOf(Point) }), num_points, surface, buffer[0..num_points], opts.debug);

        var out: Shape.SubmergedVolume = .{ .total_volume = total_volume, .submerged_volume = undefined, .center_of_buoyancy = undefined };
        if (submerged_vol_calc.areAllAbove()) {
            // We're above the water
            out.submerged_volume = 0.0;
            out.center_of_buoyancy = Vec3.zero();
        } else if (submerged_vol_calc.areAllBelow()) {
            // We're fully submerged
            out.submerged_volume = total_volume;
            out.center_of_buoyancy = center_of_mass_transform.getTranslation();
        } else {
            // Calculate submerged volume
            const reference_point_idx = submerged_vol_calc.getReferencePointIdx();
            for (self.faces.items) |f| {
                const vertices = self.vertex_idx.items[f.first_vertex..][0..f.num_vertices];

                // If any of the vertices of this face are the reference point, the volume will be zero so we can skip this face
                var degenerate = false;
                for (vertices) |v| {
                    if (v == reference_point_idx) {
                        degenerate = true;
                        break;
                    }
                }
                if (degenerate)
                    continue;

                // Triangulate the face
                const i_1: u32 = vertices[0];
                if (is_inside_out) {
                    // Reverse winding
                    for (2..vertices.len) |v| {
                        const i_2: u32 = vertices[v - 1];
                        const i_3: u32 = vertices[v];
                        submerged_vol_calc.addFace(i_1, i_3, i_2);
                    }
                } else {
                    // Normal winding
                    for (2..vertices.len) |v| {
                        const i_2: u32 = vertices[v - 1];
                        const i_3: u32 = vertices[v];
                        submerged_vol_calc.addFace(i_1, i_2, i_3);
                    }
                }
            }

            // Get the results
            const r = submerged_vol_calc.getResult();
            out.submerged_volume = r.submerged_volume;
            out.center_of_buoyancy = r.center_of_buoyancy;
        }

        if (Core.debug_renderer) {
            // Draw center of buoyancy
            if (opts.debug.submergedVolumeRenderer()) |renderer|
                renderer.drawWireSphere(opts.debug.base_offset.addVec3(out.center_of_buoyancy), 0.05, Color.red, .{ .level = 1 });
        }

        return out;
    }

    // See Shape::Draw (JPH_DEBUG_RENDERER)
    pub const draw = if (Core.debug_renderer) drawImpl else {};
    fn drawImpl(self: *const ConvexHullShape, renderer: *DebugRenderer, center_of_mass_transform: RMat44, scale: Vec3, color: Color, use_material_colors: bool, draw_wireframe: bool) void {
        const cache = self.draw_cache orelse return; // Zolt: a shape that was not constructed from settings or restored

        // Zolt (R6): the cache lock, the draw below runs with its own reference to the geometry
        var geometry: DebugRenderer.GeometryRef = blk: {
            cache.mutex.lock(renderer.io);
            defer cache.mutex.unlock(renderer.io);

            if (cache.geometry.get() == null)
                cache.geometry = self.createDrawGeometry(renderer);
            break :blk cache.geometry.clone();
        };
        defer geometry.deinit();

        // Test if the shape is scaled inside out
        const cull_mode: DebugRenderer.CullMode = if (ScaleHelpers.isInsideOut(scale)) .cull_front_face else .cull_back_face;

        // Determine the draw mode
        const draw_mode: DebugRenderer.DrawMode = if (draw_wireframe) .wireframe else .solid;

        // Draw the geometry
        const c = if (use_material_colors) self.base.getConvexMaterial().getDebugColor() else color;
        const transform = center_of_mass_transform.preScaled(scale);
        if (geometry.get()) |g| // Zolt (R5): empty when the renderer could not create it
            renderer.drawGeometryAutoBounds(transform, c, g, .{ .cull_mode = cull_mode, .cast_shadow = .on, .draw_mode = draw_mode });

        // Draw the outline if requested
        if (renderer.flags.convex_hull_shape.draw_face_outlines) {
            for (self.faces.items) |f| {
                const vertices = self.vertex_idx.items[f.first_vertex..][0..f.num_vertices];

                // Draw edges of face
                renderer.drawLine(transform.mulVec3(self.points.items[vertices[vertices.len - 1]].position), transform.mulVec3(self.points.items[vertices[0]].position), Color.grey);
                for (1..vertices.len) |v|
                    renderer.drawLine(transform.mulVec3(self.points.items[vertices[v - 1]].position), transform.mulVec3(self.points.items[vertices[v]].position), Color.grey);
            }
        }
    }

    /// The geometry of Draw (the body of Jolt's `if (mGeometry == nullptr)`), empty when an allocation failed (R5)
    fn createDrawGeometry(self: *const ConvexHullShape, renderer: *DebugRenderer) DebugRenderer.GeometryRef {
        const allocator = renderer.allocator;
        var triangles: std.ArrayList(DebugRenderer.Triangle) = .empty;
        defer triangles.deinit(allocator);
        for (self.faces.items) |f| {
            const vertices = self.vertex_idx.items[f.first_vertex..][0..f.num_vertices];

            // Draw first triangle of polygon
            const v0 = self.points.items[vertices[0]].position;
            const v1 = self.points.items[vertices[1]].position;
            const v2 = self.points.items[vertices[2]].position;
            const uv_direction = v1.sub(v0).normalized();
            triangles.append(allocator, .initUV(v0, v1, v2, Color.white, v0, uv_direction)) catch {
                renderer.setOutOfMemory();
                return .empty;
            };

            // Draw any other triangles in this polygon
            for (3..vertices.len) |v| {
                triangles.append(allocator, .initUV(v0, self.points.items[vertices[v - 1]].position, self.points.items[vertices[v]].position, Color.white, v0, uv_direction)) catch {
                    renderer.setOutOfMemory();
                    return .empty;
                };
            }
        }
        const batch = renderer.createTriangleBatch(triangles.items);
        if (batch.get() == null and renderer.isOutOfMemory())
            return .empty; // The renderer could not create the batch
        return .init(DebugRenderer.Geometry.createWithBatch(allocator, batch, self.getLocalBounds()) catch {
            renderer.setOutOfMemory();
            return .empty;
        });
    }

    /// Debugging helper draw function that draws how all points are moved when a shape is shrunk by the convex radius
    /// (JPH_DEBUG_RENDERER)
    pub const drawShrunkShape = if (Core.debug_renderer) drawShrunkShapeImpl else {};
    fn drawShrunkShapeImpl(self: *const ConvexHullShape, renderer: *DebugRenderer, center_of_mass_transform: RMat44, scale: Vec3) void {
        // Get the shrunk points
        var buffer: ConvexShape.SupportBuffer = .{};
        const support: ?*const HullNoConvex = if (self.convex_radius > 0.0) virtual.downcast(HullNoConvex, self.getSupportFunction(.exclude_convex_radius, &buffer, scale)) else null;

        const transform = center_of_mass_transform.mulMat44(Mat44.scaleVec3(scale));

        for (self.points.items, 0..) |*point, p| {
            const position = transform.mulVec3(point.position);
            const shrunk_point = if (support) |s| transform.mulVec3(s.getPointsConst().constSlice()[p]) else position;

            // Draw difference between shrunk position and position
            renderer.drawLine(position, shrunk_point, Color.green);

            // Draw face normals that are contributing
            for (0..@intCast(point.num_faces)) |i|
                renderer.drawLine(position, position.addVec3(self.planes.items[@intCast(point.faces[i])].getNormal().mulScalar(0.1)), Color.yellow);

            // Draw point index (ConvertToString of an int, which never needs more than 11 characters)
            var text_buffer: [16]u8 = undefined;
            const text = std.fmt.bufPrint(&text_buffer, "{d}", .{@as(i32, @intCast(p))}) catch unreachable;
            renderer.drawText3D(position, text, .{ .color = Color.white, .height = 0.1 });
        }
    }

    /// The result of castRayHelper (Jolt's return value and the outMinFraction / outMaxFraction out parameters, which Jolt
    /// leaves unset on one of the paths that return false)
    const CastRayHelperResult = struct {
        hit: bool,
        min_fraction: f32 = 0.0,
        max_fraction: f32 = 1.0 + math.flt_epsilon,
    };

    /// Helper function that returns the min and max fraction along the ray that hits the convex hull. Returns false if there is no hit.
    fn castRayHelper(self: *const ConvexHullShape, ray: RayCast) CastRayHelperResult {
        if (self.faces.items.len == 2) {
            // If we have only 2 faces, we're a flat convex hull and we need to test edges instead of planes

            // Check if plane is parallel to ray
            const p = self.planes.items[0];
            const plane_normal = p.getNormal();
            const direction_projection = ray.direction.dot(plane_normal);
            if (@abs(direction_projection) >= 1.0e-12) {
                // Calculate intersection point
                const distance_to_plane = ray.origin.dot(plane_normal) + p.getConstant();
                const fraction = -distance_to_plane / direction_projection;
                if (fraction < 0.0 or fraction > 1.0) {
                    // Does not hit plane, no hit
                    return .{ .hit = false, .min_fraction = 0.0, .max_fraction = 1.0 + math.flt_epsilon };
                }
                const intersection_point = ray.origin.add(ray.direction.mulScalar(fraction));

                // Test all edges to see if point is inside polygon
                const f = self.faces.items[0];
                const first_vtx = f.first_vertex;
                const end_vtx = first_vtx + f.num_vertices;
                var p1 = self.points.items[self.vertex_idx.items[end_vtx]].position; // Jolt reads *end_vtx: the first vertex of the second face (the last vertex of this face for a hull from the 2D builder)
                for (self.vertex_idx.items[first_vtx..end_vtx]) |v| {
                    const p2 = self.points.items[v].position;
                    if (p2.sub(p1).cross(intersection_point.sub(p1)).dot(plane_normal) < 0.0) {
                        // Outside polygon, no hit
                        return .{ .hit = false, .min_fraction = 0.0, .max_fraction = 1.0 + math.flt_epsilon };
                    }
                    p1 = p2;
                }

                // Inside polygon, a hit
                return .{ .hit = true, .min_fraction = fraction, .max_fraction = fraction };
            } else {
                // Parallel ray doesn't hit
                return .{ .hit = false, .min_fraction = 0.0, .max_fraction = 1.0 + math.flt_epsilon };
            }
        } else {
            // Clip ray against all planes
            var fractions_set: u32 = 0;
            var all_inside = true;
            var min_fraction: f32 = 0.0;
            var max_fraction: f32 = 1.0 + math.flt_epsilon;
            for (self.planes.items) |p| {
                // Check if the ray origin is behind this plane
                const plane_normal = p.getNormal();
                const distance_to_plane = ray.origin.dot(plane_normal) + p.getConstant();
                const is_outside = distance_to_plane > 0.0;
                all_inside = all_inside and !is_outside;

                // Check if plane is parallel to ray
                const direction_projection = ray.direction.dot(plane_normal);
                if (@abs(direction_projection) >= 1.0e-12) {
                    // Get intersection fraction between ray and plane
                    const fraction = -distance_to_plane / direction_projection;

                    // Update interval of ray that is inside the hull
                    if (direction_projection < 0.0) {
                        min_fraction = math.max(fraction, min_fraction);
                        fractions_set |= 1;
                    } else {
                        max_fraction = math.min(fraction, max_fraction);
                        fractions_set |= 2;
                    }
                } else if (is_outside)
                    return .{ .hit = false }; // Outside the plane and parallel, no hit! (Jolt does not write the fractions)
            }

            // Test if both min and max have been set
            if (fractions_set == 3) {
                // Output fractions
                // Test if the infinite ray intersects with the hull (the length will be checked later)
                return .{ .hit = min_fraction <= max_fraction and max_fraction >= 0.0, .min_fraction = min_fraction, .max_fraction = max_fraction };
            } else {
                // Degenerate case, either the ray is parallel to all planes or the ray has zero length
                // Return if the origin is inside the hull
                return .{ .hit = all_inside, .min_fraction = 0.0, .max_fraction = 1.0 + math.flt_epsilon };
            }
        }
    }

    // See Shape::CastRay
    pub fn castRay(self: *const ConvexHullShape, ray: RayCast, sub_shape_id_creator: SubShapeIDCreator, hit: *RayCastResult) bool {
        // Determine if ray hits the shape
        const r = self.castRayHelper(ray);
        if (r.hit and r.min_fraction < hit.fraction) { // Check if this is a closer hit
            // Better hit than the current hit
            hit.fraction = r.min_fraction;
            hit.sub_shape_id2 = sub_shape_id_creator.getID();
            return true;
        }
        return false;
    }

    // See Shape::CastRay (the collector version)
    pub fn castRayCollector(self: *const ConvexHullShape, ray: RayCast, ray_cast_settings: *const RayCastSettings, sub_shape_id_creator: SubShapeIDCreator, collector: *CastRayCollector, shape_filter: *const ShapeFilter) void {
        // Test shape filter
        if (!shape_filter.shouldCollide(self.asShape(), sub_shape_id_creator.getID()))
            return;

        // Determine if ray hits the shape
        const r = self.castRayHelper(ray);
        if (r.hit and r.min_fraction < collector.getEarlyOutFraction()) { // Check if this is closer than the early out fraction
            // Better hit than the current hit
            var hit: RayCastResult = .{};
            hit.body_id = TransformedShape.getBodyID(collector.getContext());
            hit.sub_shape_id2 = sub_shape_id_creator.getID();

            // Check front side hit
            if (ray_cast_settings.treat_convex_as_solid or r.min_fraction > 0.0) {
                hit.fraction = r.min_fraction;
                collector.addHit(&hit);
            }

            // Check back side hit
            if (ray_cast_settings.back_face_mode_convex == .collide_with_back_faces and r.max_fraction < collector.getEarlyOutFraction()) {
                hit.fraction = r.max_fraction;
                collector.addHit(&hit);
            }
        }
    }

    // See: Shape::CollidePoint
    pub fn collidePoint(self: *const ConvexHullShape, point: Vec3, sub_shape_id_creator: SubShapeIDCreator, collector: *CollidePointCollector, shape_filter: *const ShapeFilter) void {
        // Test shape filter
        if (!shape_filter.shouldCollide(self.asShape(), sub_shape_id_creator.getID()))
            return;

        // Check if point is behind all planes
        for (self.planes.items) |p| {
            if (p.signedDistance(point) > 0.0)
                return;
        }

        // Point is inside
        collector.addHit(&.{ .body_id = TransformedShape.getBodyID(collector.getContext()), .sub_shape_id2 = sub_shape_id_creator.getID() });
    }

    // See: Shape::CollideSoftBodyVertices
    pub fn collideSoftBodyVertices(self: *const ConvexHullShape, center_of_mass_transform: Mat44, scale: Vec3, vertices: *const CollideSoftBodyVertexIterator, num_vertices: u32, colliding_shape_index: i32) void {
        const inverse_transform = center_of_mass_transform.inversedRotationTranslation();

        const inv_scale = scale.reciprocal();
        const is_not_scaled = ScaleHelpers.isNotScaled(scale);
        const scale_flip: f32 = if (ScaleHelpers.isInsideOut(scale)) -1.0 else 1.0;

        var v = vertices.*;
        const sbv_end = vertices.add(@intCast(num_vertices));
        while (!v.eql(&sbv_end)) : (v.increment()) {
            if (v.getInvMass() > 0.0) {
                const local_pos = inverse_transform.mulVec3(v.getPosition());

                // Find most facing plane
                var max_distance: f32 = -math.flt_max;
                var max_plane_normal = Vec3.zero();
                var max_plane_idx: usize = 0;
                if (is_not_scaled) {
                    // Without scale, it is trivial to calculate the distance to the hull
                    for (self.planes.items, 0..) |p, i| {
                        const distance = p.signedDistance(local_pos);
                        if (distance > max_distance) {
                            max_distance = distance;
                            max_plane_normal = p.getNormal();
                            max_plane_idx = i;
                        }
                    }
                } else {
                    // When there's scale we need to calculate the planes first
                    for (0..self.planes.items.len) |i| {
                        // Calculate plane normal and point by scaling the original plane
                        const plane_normal = inv_scale.mul(self.planes.items[i].getNormal()).normalized();
                        const plane_point = scale.mul(self.points.items[self.vertex_idx.items[self.faces.items[i].first_vertex]].position);

                        const distance = plane_normal.dot(local_pos.sub(plane_point));
                        if (distance > max_distance) {
                            max_distance = distance;
                            max_plane_normal = plane_normal;
                            max_plane_idx = i;
                        }
                    }
                }

                // Project point onto that plane, in local space to the vertex
                var closest_point = max_plane_normal.mulScalar(-max_distance);

                // Check edges if we're outside the hull (when inside we know the closest face is also the closest point to the surface)
                const is_outside = max_distance > 0.0;
                if (is_outside) {
                    // Loop over edges
                    var closest_point_dist_sq: f32 = math.flt_max;
                    const face = self.faces.items[max_plane_idx];
                    const face_vertices = self.vertex_idx.items[face.first_vertex..][0..face.num_vertices];
                    for (0..face_vertices.len) |v1| {
                        // Find second point
                        var v2 = v1 + 1;
                        if (v2 == face_vertices.len)
                            v2 = 0;

                        // Get edge points
                        const p1 = scale.mul(self.points.items[face_vertices[v1]].position);
                        const p2 = scale.mul(self.points.items[face_vertices[v2]].position);

                        // Check if the position is outside the edge (if not, the face will be closer)
                        const edge_normal = p2.sub(p1).cross(max_plane_normal);
                        if (scale_flip * edge_normal.dot(local_pos.sub(p1)) > 0.0) {
                            // Get closest point on edge
                            const closest = ClosestPoint.getClosestPointOnLine(p1.sub(local_pos), p2.sub(local_pos)).point;
                            const distance_sq = closest.lengthSq();
                            if (distance_sq < closest_point_dist_sq) {
                                closest_point_dist_sq = distance_sq;
                                closest_point = closest;
                            }
                        }
                    }
                }

                // Check if this is the largest penetration
                var normal = closest_point.negate();
                const normal_length = normal.length();
                var penetration = normal_length;
                if (is_outside)
                    penetration = -penetration
                else
                    normal = normal.negate();
                if (v.updatePenetration(penetration)) {
                    // Calculate contact plane
                    normal = if (normal_length > 1.0e-12) normal.divScalar(normal_length) else max_plane_normal;
                    const plane = Plane.fromPointAndNormal(local_pos.add(closest_point), normal);

                    // Store collision
                    v.setCollision(plane.getTransformed(center_of_mass_transform), colliding_shape_index);
                }
            }
        }
    }

    // See Shape::GetTrianglesStart
    pub fn getTrianglesStart(self: *const ConvexHullShape, context: *Shape.GetTrianglesContext, box: AABox, position_com: Vec3, rotation: Quat, scale: Vec3) void {
        _ = self;
        _ = box;
        context.emplace(CHSGetTrianglesContext).* = .init(Mat44.rotationTranslation(rotation, position_com).mul(Mat44.scaleVec3(scale)), ScaleHelpers.isInsideOut(scale));
    }

    // See Shape::GetTrianglesNext
    pub fn getTrianglesNext(self: *const ConvexHullShape, context: *Shape.GetTrianglesContext, max_triangles_requested: u32, out_triangle_vertices: []Float3, out_materials: ?[]*const PhysicsMaterial) u32 {
        comptime std.debug.assert(Shape.get_triangles_min_triangles_requested >= 12); // cGetTrianglesMinTrianglesRequested is too small
        std.debug.assert(max_triangles_requested >= Shape.get_triangles_min_triangles_requested);

        const ctx = context.get(CHSGetTrianglesContext);

        var triangles_left: i32 = @intCast(max_triangles_requested);
        var total_num_triangles: u32 = 0;
        var out: usize = 0;
        while (ctx.current_face < self.faces.items.len) : (ctx.current_face += 1) {
            const f = self.faces.items[ctx.current_face];

            const vertices = self.vertex_idx.items[f.first_vertex..][0..f.num_vertices];

            // Check if there is still room in the output buffer for this face
            const num_triangles: i32 = @as(i32, f.num_vertices) - 2;
            triangles_left -= num_triangles;
            if (triangles_left < 0)
                break;
            total_num_triangles += @intCast(num_triangles);

            // Get first triangle of polygon
            const v0 = ctx.transform.mulVec3(self.points.items[vertices[0]].position);
            const v1 = ctx.transform.mulVec3(self.points.items[vertices[1]].position);
            const v2 = ctx.transform.mulVec3(self.points.items[vertices[2]].position);
            v0.storeFloat3(&out_triangle_vertices[out]);
            out += 1;
            if (ctx.is_inside_out) {
                // Store first triangle in this polygon flipped
                v2.storeFloat3(&out_triangle_vertices[out]);
                v1.storeFloat3(&out_triangle_vertices[out + 1]);
                out += 2;

                // Store other triangles in this polygon flipped
                for (3..vertices.len) |v| {
                    v0.storeFloat3(&out_triangle_vertices[out]);
                    ctx.transform.mulVec3(self.points.items[vertices[v]].position).storeFloat3(&out_triangle_vertices[out + 1]);
                    ctx.transform.mulVec3(self.points.items[vertices[v - 1]].position).storeFloat3(&out_triangle_vertices[out + 2]);
                    out += 3;
                }
            } else {
                // Store first triangle in this polygon
                v1.storeFloat3(&out_triangle_vertices[out]);
                v2.storeFloat3(&out_triangle_vertices[out + 1]);
                out += 2;

                // Store other triangles in this polygon
                for (3..vertices.len) |v| {
                    v0.storeFloat3(&out_triangle_vertices[out]);
                    ctx.transform.mulVec3(self.points.items[vertices[v - 1]].position).storeFloat3(&out_triangle_vertices[out + 1]);
                    ctx.transform.mulVec3(self.points.items[vertices[v]].position).storeFloat3(&out_triangle_vertices[out + 2]);
                    out += 3;
                }
            }
        }

        // Store materials
        if (out_materials) |materials| {
            const material = self.base.getConvexMaterial();
            for (materials[0..total_num_triangles]) |*m|
                m.* = material;
        }

        return total_num_triangles;
    }

    // See Shape::SaveBinaryState
    pub fn saveBinaryState(self: *const ConvexHullShape, stream: StreamOut) void {
        ConvexShape.impl.saveBinaryState(&self.base, stream);

        stream.write(self.center_of_mass);
        stream.write(self.inertia);
        stream.write(self.local_bounds.min);
        stream.write(self.local_bounds.max);
        stream.writeArray(Point, self.points.items);
        stream.writeArray(Face, self.faces.items);
        stream.writeArray(Plane, self.planes.items);
        stream.writeArray(u8, self.vertex_idx.items);
        stream.write(self.convex_radius);
        stream.write(self.volume);
        stream.write(self.inner_radius);
    }

    // See Shape::GetStats
    pub fn getStats(self: *const ConvexHullShape) Shape.Stats {
        // Count number of triangles
        var triangle_count: u32 = 0;
        for (self.faces.items) |f|
            triangle_count +%= @as(u32, f.num_vertices) -% 2;

        return .init(@sizeOf(ConvexHullShape) +
            self.points.items.len * @sizeOf(Point) +
            self.faces.items.len * @sizeOf(Face) +
            self.planes.items.len * @sizeOf(Plane) +
            self.vertex_idx.items.len * @sizeOf(u8), triangle_count);
    }

    // See Shape::GetVolume
    pub fn getVolume(self: *const ConvexHullShape) f32 {
        return self.volume;
    }

    // See: Shape::RestoreBinaryState
    pub fn restoreBinaryState(self: *ConvexHullShape, stream: StreamIn) Allocator.Error!void {
        if (Core.debug_renderer) try self.createDrawCache();
        try ConvexShape.impl.restoreBinaryState(&self.base, stream);

        const allocator = self.base.base.allocator;
        stream.read(&self.center_of_mass);
        stream.read(&self.inertia);
        stream.read(&self.local_bounds.min);
        stream.read(&self.local_bounds.max);
        try stream.readArray(Point, allocator, &self.points);
        try stream.readArray(Face, allocator, &self.faces);
        try stream.readArray(Plane, allocator, &self.planes);
        try stream.readArray(u8, allocator, &self.vertex_idx);
        stream.read(&self.convex_radius);
        stream.read(&self.volume);
        stream.read(&self.inner_radius);
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Registration (sRegister, runs at compile time)

    /// Register shape functions with the registry
    pub fn register(comptime r: *Registry) void {
        const f = r.shapeFunctions(.convex_hull);
        f.construct = ShapeFunctions.constructor(ConvexHullShape);
        f.color = Color.green;
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Class for GetTrianglesStart/Next

    const CHSGetTrianglesContext = struct {
        transform: Mat44,
        is_inside_out: bool,
        current_face: usize = 0,

        fn init(transform: Mat44, is_inside_out: bool) CHSGetTrianglesContext {
            return .{ .transform = transform, .is_inside_out = is_inside_out };
        }

        comptime {
            std.debug.assert(@sizeOf(CHSGetTrianglesContext) <= Shape.GetTrianglesContext.buffer_size); // GetTrianglesContext too small
        }
    };

    // ---------------------------------------------------------------------------------------------------------------
    // Classes for GetSupportFunction

    /// The hull shrunk by the convex radius (`class HullNoConvex final : public Support`), up to max_points_in_hull
    /// points: constructed in place in the SupportBuffer with `init(self: *HullNoConvex, ...)`
    const HullNoConvex = struct {
        pub const overrides = .{ .getSupport, .getConvexRadius };

        const PointsArray = StaticArray(Vec3, max_points_in_hull);

        base: ConvexShape.Support,
        convex_radius: f32,
        points: PointsArray,

        /// In place constructor (explicit HullNoConvex(float inConvexRadius)), the points start empty
        fn init(self: *HullNoConvex, convex_radius: f32) void {
            self.base = .init(HullNoConvex);
            self.convex_radius = convex_radius;
            self.points.len = 0;
        }

        pub fn getSupport(self: *const HullNoConvex, direction: Vec3) Vec3 {
            // Find the point with the highest projection on direction
            var best_dot: f32 = -math.flt_max;
            var best_point = Vec3.zero();

            for (self.points.constSlice()) |point| {
                // Check if its support is bigger than the current max
                const dot = point.dot(direction);
                if (dot > best_dot) {
                    best_dot = dot;
                    best_point = point;
                }
            }

            return best_point;
        }

        pub fn getConvexRadius(self: *const HullNoConvex) f32 {
            return self.convex_radius;
        }

        fn getPoints(self: *HullNoConvex) *PointsArray {
            return &self.points;
        }

        fn getPointsConst(self: *const HullNoConvex) *const PointsArray {
            return &self.points;
        }

        comptime {
            std.debug.assert(@sizeOf(HullNoConvex) <= ConvexShape.SupportBuffer.buffer_size); // Buffer size too small
        }
    };

    /// The hull including the convex radius (`class HullWithConvex final : public Support`)
    const HullWithConvex = struct {
        pub const overrides = .{ .getSupport, .getConvexRadius };

        base: ConvexShape.Support,
        shape: *const ConvexHullShape,

        fn init(shape: *const ConvexHullShape) HullWithConvex {
            return .{ .base = .init(HullWithConvex), .shape = shape };
        }

        pub fn getSupport(self: *const HullWithConvex, direction: Vec3) Vec3 {
            // Find the point with the highest projection on direction
            var best_dot: f32 = -math.flt_max;
            var best_point = Vec3.zero();

            for (self.shape.points.items) |point| {
                // Check if its support is bigger than the current max
                const dot = point.position.dot(direction);
                if (dot > best_dot) {
                    best_dot = dot;
                    best_point = point.position;
                }
            }

            return best_point;
        }

        pub fn getConvexRadius(self: *const HullWithConvex) f32 {
            _ = self;
            return 0.0;
        }
    };

    /// The scaled hull including the convex radius (`class HullWithConvexScaled final : public Support`)
    const HullWithConvexScaled = struct {
        pub const overrides = .{ .getSupport, .getConvexRadius };

        base: ConvexShape.Support,
        shape: *const ConvexHullShape,
        scale: Vec3,

        fn init(shape: *const ConvexHullShape, scale: Vec3) HullWithConvexScaled {
            return .{ .base = .init(HullWithConvexScaled), .shape = shape, .scale = scale };
        }

        pub fn getSupport(self: *const HullWithConvexScaled, direction: Vec3) Vec3 {
            // Find the point with the highest projection on direction
            var best_dot: f32 = -math.flt_max;
            var best_point = Vec3.zero();

            for (self.shape.points.items) |point| {
                // Calculate scaled position
                const pos = self.scale.mul(point.position);

                // Check if its support is bigger than the current max
                const dot = pos.dot(direction);
                if (dot > best_dot) {
                    best_dot = dot;
                    best_point = pos;
                }
            }

            return best_point;
        }

        pub fn getConvexRadius(self: *const HullWithConvexScaled) f32 {
            _ = self;
            return 0.0;
        }
    };
};

// ---------------------------------------------------------------------------------------------------------------------
// Tests (Jolt has no test file of its own for the convex hull shape: its cases in the shared shape tests are ported in
// ZoltTests/Physics, the bit exact comparison with Jolt is in ZoltParity/Physics/ConvexHullShapeParity.zig)

const testing = std.testing;
const Ref = @import("../../../Core/Reference.zig").Ref;
const StreamWrapper = @import("../../../Core/StreamWrapper.zig");
const RVec3 = @import("../../../Math/Real.zig").RVec3;
const CollisionCollectorImpl = @import("../CollisionCollectorImpl.zig");
const AllHitCollisionCollector = CollisionCollectorImpl.AllHitCollisionCollector;
const PhysicsMaterialSimple = @import("../PhysicsMaterialSimple.zig").PhysicsMaterialSimple;

/// Options of `testCreateHull` (the settings fields)
const TestHullOptions = struct {
    max_convex_radius: f32 = PhysicsSettings.default_convex_radius,
    max_error_convex_radius: f32 = 0.05,
    hull_tolerance: f32 = 1.0e-3,
};

/// Create a hull from settings on the stack, the caller owns the result
fn testCreateHull(allocator: Allocator, points: []const Vec3, opts: TestHullOptions) Allocator.Error!ShapeResult {
    var settings = try ConvexHullShapeSettings.init(allocator, points, .{ .max_convex_radius = opts.max_convex_radius });
    defer settings.deinit();
    settings.max_error_convex_radius = opts.max_error_convex_radius;
    settings.hull_tolerance = opts.hull_tolerance;
    return settings.asShapeSettings().createShape(allocator);
}

/// The corners of a box with half extent `h`, plus points inside the box and in the middle of its faces (they are not
/// part of the hull)
fn testBoxPoints(h: Vec3) [8 + 7]Vec3 {
    var points: [8 + 7]Vec3 = undefined;
    for (0..8) |i| {
        const sign = Vec3.init(if (i & 1 != 0) 1 else -1, if (i & 2 != 0) 1 else -1, if (i & 4 != 0) 1 else -1);
        points[i] = h.mul(sign);
    }
    points[8] = Vec3.zero();
    points[9] = h.mul(Vec3.init(0.5, -0.25, 0.1));
    points[10] = h.mul(Vec3.init(1, 0, 0));
    points[11] = h.mul(Vec3.init(0, -1, 0));
    points[12] = h.mul(Vec3.init(0, 0.5, 1));
    points[13] = h.mul(Vec3.init(-0.9, 0.9, -0.9));
    points[14] = h.mul(Vec3.init(0.3, 1, -0.2));
    return points;
}

/// A 2D regular polygon with `n` vertices and radius 1 in the XZ plane, extruded from y = -1 to y = 1 (`n` vertices
/// per cap)
fn testPrismPoints(comptime n: usize) [2 * n]Vec3 {
    var points: [2 * n]Vec3 = undefined;
    for (0..n) |i| {
        const angle = 2.0 * math.pi * @as(f32, @floatFromInt(i)) / @as(f32, @floatFromInt(n));
        const sc = Vec4.replicate(angle).sinCos();
        points[2 * i] = Vec3.init(sc.cos.getX(), -1, sc.sin.getX());
        points[2 * i + 1] = Vec3.init(sc.cos.getX(), 1, sc.sin.getX());
    }
    return points;
}

test "ConvexHullShapeSettings: defaults, the copied points, heap settings and cached results" {
    const allocator = testing.allocator;

    // Default constructor (for deserialization): no points, a zero convex radius, Jolt's defaults
    var empty = ConvexHullShapeSettings.initDefault(allocator);
    defer empty.deinit();
    try testing.expectEqual(@as(usize, 0), empty.points.items.len);
    try testing.expectEqual(@as(f32, 0.0), empty.max_convex_radius);
    try testing.expectEqual(@as(f32, 0.05), empty.max_error_convex_radius);
    try testing.expectEqual(@as(f32, 1.0e-3), empty.hull_tolerance);
    try testing.expectEqual(@as(f32, 1000.0), empty.base.density);

    // Points can be added to the settings' own list (Jolt's mPoints.push_back)
    for (testBoxPoints(Vec3.one())) |p|
        try empty.points.append(empty.asShapeSettings().allocator, p);
    var empty_result = try empty.asShapeSettings().createShape(allocator);
    defer empty_result.deinit();
    try testing.expectEqual(@as(u32, 8), empty_result.getPtr().?.cast(ConvexHullShape).getNumPoints());
    try testing.expectEqual(@as(f32, 0.0), empty_result.getPtr().?.cast(ConvexHullShape).getConvexRadius());

    // The constructor copies the points and uses the default convex radius
    var points = testBoxPoints(Vec3.one());
    var settings = try ConvexHullShapeSettings.init(allocator, &points, .{});
    defer settings.deinit();
    points[0] = Vec3.replicate(100.0);
    try testing.expect(settings.points.items[0].eql(Vec3.replicate(-1.0)));
    try testing.expectEqual(@as(usize, points.len), settings.points.items.len);
    try testing.expectEqual(PhysicsSettings.default_convex_radius, settings.max_convex_radius);

    // The result is cached
    var result1 = try settings.asShapeSettings().createShape(allocator);
    defer result1.deinit();
    var result2 = try settings.asShapeSettings().createShape(allocator);
    defer result2.deinit();
    try testing.expect(result1.getPtr().? == result2.getPtr().?);

    // Heap settings with a material and a density
    const material = try PhysicsMaterialSimple.create(allocator, "Hull", Color.red);
    const heap_settings = try ConvexHullShapeSettings.create(allocator, &testBoxPoints(Vec3.init(1, 2, 3)), .{ .max_convex_radius = 0.04, .material = material.material() });
    var heap_settings_ref = Ref(ShapeSettings).init(heap_settings.asShapeSettings());
    defer heap_settings_ref.deinit();
    heap_settings.base.density = 250.0;
    var result = try heap_settings.createShape(allocator);
    defer result.deinit();
    const hull = result.getPtr().?.cast(ConvexHullShape);
    try testing.expectEqual(@as(f32, 0.04), hull.getConvexRadius());
    try testing.expect(hull.asShape().getMaterial(.empty) == material.material());
    try testing.expectEqual(@as(f32, 250.0), hull.base.getDensity());
}

test "ConvexHullShapeSettings: Jolt's error texts (convex radius, hull building failures)" {
    const allocator = testing.allocator;

    const cases = [_]struct { points: []const Vec3, opts: TestHullOptions, error_text: []const u8 }{
        .{ .points = &testBoxPoints(Vec3.one()), .opts = .{ .max_convex_radius = -0.01 }, .error_text = "Invalid convex radius" },
        .{ .points = &.{ Vec3.zero(), Vec3.one() }, .opts = .{}, .error_text = "Need at least 3 points to make a hull" },
        .{ .points = &.{ Vec3.zero(), Vec3.one(), Vec3.replicate(2.0), Vec3.replicate(-3.0) }, .opts = .{}, .error_text = "Could not find a suitable initial triangle because its area was too small" },
        .{ .points = &.{ Vec3.zero(), Vec3.zero(), Vec3.zero(), Vec3.zero() }, .opts = .{}, .error_text = "Could not find a suitable initial triangle because its area was too small" },
        // A nearly flat point cloud, the hull is built but a point is too far outside (%g formats like printf: an
        // infinite ratio for a zero tolerance, scientific notation for small numbers)
        .{
            .points = &.{
                Vec3.init(@bitCast(@as(u32, 0xbec02f04)), @bitCast(@as(u32, 0x3f7e6a8e)), @bitCast(@as(u32, 0xb615be2b))),
                Vec3.init(@bitCast(@as(u32, 0x3e4241f8)), @bitCast(@as(u32, 0xbf725c70)), @bitCast(@as(u32, 0x36bcce39))),
                Vec3.init(@bitCast(@as(u32, 0xbf609380)), @bitCast(@as(u32, 0xbf3bb9ae)), @bitCast(@as(u32, 0xb69d3c2d))),
                Vec3.init(@bitCast(@as(u32, 0xbf01ac79)), @bitCast(@as(u32, 0xbf31f43f)), @bitCast(@as(u32, 0x3604fc46))),
                Vec3.init(@bitCast(@as(u32, 0xbf581778)), @bitCast(@as(u32, 0xbe026da4)), @bitCast(@as(u32, 0xb6a700ea))),
            },
            .opts = .{ .hull_tolerance = 0.0 },
            .error_text = "Hull building failed, point 3 had an error of 3.20083e-06 (relative to tolerance: inf)",
        },
        // Same with a tolerance (fixed notation for numbers >= 1e-4)
        .{
            .points = &.{
                Vec3.init(@bitCast(@as(u32, 0xbf727340)), @bitCast(@as(u32, 0xbe462cb4)), @bitCast(@as(u32, 0x362eb9cb))),
                Vec3.init(@bitCast(@as(u32, 0xbf66719f)), @bitCast(@as(u32, 0xbf35ef0a)), @bitCast(@as(u32, 0x3702e95e))),
                Vec3.init(@bitCast(@as(u32, 0x3f2eb4ae)), @bitCast(@as(u32, 0xbe825fae)), @bitCast(@as(u32, 0xb4aaaa26))),
                Vec3.init(@bitCast(@as(u32, 0xbe9d9494)), @bitCast(@as(u32, 0x3da7fb30)), @bitCast(@as(u32, 0xb681caf7))),
                Vec3.init(@bitCast(@as(u32, 0xbe49c3f8)), @bitCast(@as(u32, 0x3d8011c0)), @bitCast(@as(u32, 0xb6b9be67))),
                Vec3.init(@bitCast(@as(u32, 0x3e784cd8)), @bitCast(@as(u32, 0xbf392380)), @bitCast(@as(u32, 0xb6e3d37b))),
                Vec3.init(@bitCast(@as(u32, 0xbf10f196)), @bitCast(@as(u32, 0x3f687d08)), @bitCast(@as(u32, 0x362de3dc))),
                Vec3.init(@bitCast(@as(u32, 0x3f00fd58)), @bitCast(@as(u32, 0x3d96a320)), @bitCast(@as(u32, 0x37135d55))),
                Vec3.init(@bitCast(@as(u32, 0xbf702622)), @bitCast(@as(u32, 0xbe9948dc)), @bitCast(@as(u32, 0x36b144bb))),
                Vec3.init(@bitCast(@as(u32, 0x3f2b4b94)), @bitCast(@as(u32, 0x3f0ffc00)), @bitCast(@as(u32, 0x3535e76c))),
                Vec3.init(@bitCast(@as(u32, 0x3f52cabc)), @bitCast(@as(u32, 0xbde047c0)), @bitCast(@as(u32, 0xb685040e))),
                Vec3.init(@bitCast(@as(u32, 0x3f0a8e44)), @bitCast(@as(u32, 0x3f06d5ce)), @bitCast(@as(u32, 0xb50e7530))),
                Vec3.init(@bitCast(@as(u32, 0x3e9c1524)), @bitCast(@as(u32, 0xbf75733c)), @bitCast(@as(u32, 0xb621d506))),
                Vec3.init(@bitCast(@as(u32, 0xbc6e18c0)), @bitCast(@as(u32, 0xbe009e08)), @bitCast(@as(u32, 0x345c3665))),
                Vec3.init(@bitCast(@as(u32, 0x3eb8e938)), @bitCast(@as(u32, 0x3f2baddc)), @bitCast(@as(u32, 0xb5a2a243))),
            },
            .opts = .{ .hull_tolerance = 1.0e-4 },
            .error_text = "Hull building failed, point 8 had an error of 0.000608124 (relative to tolerance: 6.08124)",
        },
    };
    for (cases) |c| {
        var result = try testCreateHull(allocator, c.points, c.opts);
        defer result.deinit();
        try testing.expectEqualStrings(c.error_text, result.getError());
    }

    // A zero convex radius is valid
    var result = try testCreateHull(allocator, &testBoxPoints(Vec3.one()), .{ .max_convex_radius = 0.0 });
    defer result.deinit();
    try testing.expect(result.isValid());
}

test "ConvexHullShape: a hull point that sees a fan of up to 252 triangles (UB40)" {
    // The last point sees the n - 1 triangles between the first point and an arc of n points. Jolt's FindEdge keeps the
    // faces to visit in an array of 128 entries and writes past its end
    for ([_]usize{ 60, 120, 160, 253 }) |n| {
        var buffer: [253 + 3]Vec3 = undefined;
        const points = buffer[0 .. n + 3];
        points[0] = Vec3.init(-1000, 300, 0);
        for (points[1 .. n + 1], 0..) |*p, i| {
            const angle = math.degreesToRadians(-60.0 + 120.0 * @as(f32, @floatFromInt(i)) / @as(f32, @floatFromInt(n - 1)));
            p.* = Vec3.init(-1000.0 + 1000.0 * Trigonometry.cos(angle), 0, 1000.0 * Trigonometry.sin(angle));
        }
        points[n + 1] = Vec3.init(-400, -300, 0);
        points[n + 2] = Vec3.init(-999.9923, 300.005, -0.0092);

        var result = try testCreateHull(testing.allocator, points, .{});
        defer result.deinit();
        try testing.expect(result.isValid());
        const hull = result.get().get().?.cast(ConvexHullShape);
        try testing.expectEqual(n + 3, hull.getNumPoints());
        try testing.expectEqual(2 * (n + 3) - 4, hull.getNumFaces());
        try testing.expectApproxEqRel(@as(f32, 1.5747e8), hull.getVolume(), 1.0e-3);
    }
}

test "ConvexHullShape: nearly flat points give an error in every build mode" {
    // 15 points in a sheet of 3 mm by 1400 m, 624 m from the origin: a face no longer faces a point of its conflict list
    // (an assert in Jolt, its release build gives this error)
    var sheet = [_]Vec3{
        Vec3.init(47400.53, 20661.094, 62431.93),    Vec3.init(-72556.42, 24031.44, 62432.242),
        Vec3.init(49877.844, 21052.28, 62432.227),   Vec3.init(-2457.2383, 15374.724, 62432.11),
        Vec3.init(-64766.797, 14750.822, 62432.008), Vec3.init(-49644.91, 26723.492, 62431.906),
        Vec3.init(64342.758, 17139.326, 62432.188),  Vec3.init(60700.258, 21303, 62432.227),
        Vec3.init(33507.42, 27175.635, 62431.918),   Vec3.init(-51823.484, 26951.344, 62431.99),
        Vec3.init(70548.84, 16736.281, 62431.93),    Vec3.init(-11917.244, 15077.098, 62432.03),
        Vec3.init(69579.914, 22225.113, 62432.09),   Vec3.init(-25430.455, 27435.209, 62432.11),
        Vec3.init(-71062.68, 15610.234, 62432.004),
    };
    for (&sheet) |*p| p.* = p.mulScalar(0.01);

    // The faces around a point are not one loop (UB41, an assert in Jolt)
    const two_loops = [_]Vec3{
        Vec3.init(-11.273425, -15.523888, 19.647442), Vec3.init(10.64, 14.6447, -18.541),
        Vec3.init(2.038536, 2.805385, -3.548307),     Vec3.init(-20.766, -28.59, 36.19),
        Vec3.init(19.1, 26.2962, -33.286),            Vec3.init(20.926601, 28.80786, -36.468597),
        Vec3.init(-23.721643, -32.65479, 41.339275),
    };

    const cases = [_]struct { points: []const Vec3, error_text: []const u8 }{
        .{ .points = &sheet, .error_text = "Hull building failed, point 8 had an error of 35.4354 (relative to tolerance: 35435.4)" },
        .{ .points = &two_loops, .error_text = "Hull is no longer closed after adding a point because the points are nearly coplanar" },
    };
    for (cases) |c| {
        var result = try testCreateHull(testing.allocator, c.points, .{});
        defer result.deinit();
        try testing.expectEqualStrings(c.error_text, result.getError());
    }
}

test "ConvexHullShape: a box: points, faces, planes, center of mass, bounds, volume, inner radius, mass properties, stats" {
    const allocator = testing.allocator;

    // Box with half extent (1, 2, 3) around (10, 0, 0), the hull removes the interior points and the points on the faces
    var points = testBoxPoints(Vec3.init(1, 2, 3));
    for (&points) |*p| p.* = p.add(Vec3.init(10, 0, 0));
    var result = try testCreateHull(allocator, &points, .{});
    defer result.deinit();
    const hull = result.getPtr().?.cast(ConvexHullShape);
    const shape = hull.asShape();

    try testing.expect(shape.getCenterOfMass().isClose(Vec3.init(10, 0, 0), .{ .max_dist_sq = 1.0e-10 }));
    try testing.expectEqual(@as(u32, 8), hull.getNumPoints());
    try testing.expectEqual(@as(u32, 6), hull.getNumFaces());
    try testing.expectEqual(@as(usize, 6), hull.getPlanes().len);
    for (0..8) |i| {
        // Every corner is a point relative to the center of mass
        var found = false;
        for (0..8) |j| {
            if (hull.getPoint(@intCast(j)).isClose(points[i].sub(Vec3.init(10, 0, 0)), .{ .max_dist_sq = 1.0e-10 })) found = true;
        }
        try testing.expect(found);
    }
    for (0..6) |f| {
        const face_index: u32 = @intCast(f);
        try testing.expectEqual(@as(u32, 4), hull.getNumVerticesInFace(face_index));
        var indices: [8]u32 = @splat(99);
        try testing.expectEqual(@as(u32, 4), hull.getFaceVertices(face_index, &indices));
        try testing.expectEqual(@as(u32, 99), indices[4]);

        // The vertices are on the plane of the face, in counter clockwise order seen from outside
        const plane = hull.getPlanes()[f];
        for (indices[0..4]) |i| try testing.expectApproxEqAbs(@as(f32, 0.0), plane.signedDistance(hull.getPoint(i)), 1.0e-5);
        const v0 = hull.getPoint(indices[0]);
        const normal = hull.getPoint(indices[1]).sub(v0).cross(hull.getPoint(indices[2]).sub(v0));
        try testing.expect(normal.dot(plane.getNormal()) > 0.0);

        // A short output array returns the first vertices and the full count
        var two: [2]u32 = undefined;
        try testing.expectEqual(@as(u32, 4), hull.getFaceVertices(face_index, &two));
        try testing.expectEqualSlices(u32, indices[0..2], &two);
    }

    // Bounds, volume, inner radius
    const bounds = shape.getLocalBounds();
    try testing.expect(bounds.min.isClose(Vec3.init(-1, -2, -3), .{ .max_dist_sq = 1.0e-10 }));
    try testing.expect(bounds.max.isClose(Vec3.init(1, 2, 3), .{ .max_dist_sq = 1.0e-10 }));
    try testing.expectApproxEqRel(@as(f32, 48.0), shape.getVolume(), 1.0e-5);
    try testing.expectApproxEqAbs(@as(f32, 1.0), shape.getInnerRadius(), 1.0e-5);

    // Mass properties: a solid box
    const p = shape.getMassProperties();
    try testing.expectApproxEqRel(@as(f32, 48000.0), p.mass, 1.0e-5);
    const expected_inertia = [3]f32{ 48000.0 / 12.0 * (16.0 + 36.0), 48000.0 / 12.0 * (4.0 + 36.0), 48000.0 / 12.0 * (4.0 + 16.0) };
    for (0..3) |r| {
        for (0..3) |c| {
            if (r == c)
                try testing.expectApproxEqRel(expected_inertia[r], p.inertia.get(@intCast(r), @intCast(c)), 1.0e-4)
            else
                try testing.expectApproxEqAbs(@as(f32, 0.0), p.inertia.get(@intCast(r), @intCast(c)), 1.0e-2);
        }
    }
    try testing.expectEqual(@as(f32, 1.0), p.inertia.get(3, 3));
    try testing.expectEqual(@as(f32, 0.0), p.inertia.get(0, 3));

    // Stats: 2 triangles per face
    const stats = shape.getStats();
    try testing.expectEqual(@as(u32, 12), stats.num_triangles);
    try testing.expectEqual(@sizeOf(ConvexHullShape) + 8 * @sizeOf(ConvexHullShape.Point) + 6 * @sizeOf(ConvexHullShape.Face) + 6 * @sizeOf(Plane) + 24, stats.size_bytes);

    // Shape's defaults
    try testing.expect(shape.getWorldSpaceBounds(Mat44.identity(), Vec3.init(2, -1, 1)).max.isClose(Vec3.init(2, 2, 3), .{ .max_dist_sq = 1.0e-10 }));
    try testing.expect(shape.isValidScale(Vec3.init(1, -2, 3)));
    try testing.expectEqual(@as(u32, 0), shape.getSubShapeIDBitsRecursive());
}

test "ConvexHullShape: the inertia of a needle has principal moments" {
    // 10 m by 10 mm by 10 mm and 1 kg, askew to the axes of its own space. The check of eigenValueSymmetric holds: it
    // compares with the largest moment (Jolt's compares with each one and asserts here)
    const axis = Vec3.init(1, 2, 3).normalized();
    const side = axis.getNormalizedPerpendicular();
    const other_side = axis.cross(side);
    var points: [8]Vec3 = undefined;
    for (&points, 0..) |*p, i| {
        p.* = axis.mulScalar(if (i & 1 != 0) 5 else -5)
            .add(side.mulScalar(if (i & 2 != 0) 0.005 else -0.005))
            .add(other_side.mulScalar(if (i & 4 != 0) 0.005 else -0.005));
    }
    var result = try testCreateHull(testing.allocator, &points, .{});
    defer result.deinit();
    try testing.expect(result.isValid());
    const properties = result.get().get().?.getMassProperties();
    try testing.expectApproxEqRel(@as(f32, 1), properties.mass, 0.05);
    const principal = properties.decomposePrincipalMomentsOfInertia().?;
    try testing.expectApproxEqRel(@as(f32, 100.0 / 12.0), principal.diagonal.getX(), 0.05);
    try testing.expectApproxEqRel(@as(f32, 100.0 / 12.0), principal.diagonal.getY(), 0.05);
    try testing.expect(@abs(principal.diagonal.getZ()) < 0.01);
    try testing.expect(@abs(principal.rotation.getAxisZ().dot(axis)) > 0.999);
}

test "ConvexHullShape: the convex radius is reduced for thin hulls and sharp corners" {
    const allocator = testing.allocator;

    const cases = [_]struct { points: []const Vec3, opts: TestHullOptions, expected: f32 }{
        // Corners of a box: the offset of a corner point is |(1, 1, 1)|, the error allows 0.05 / (sqrt(3) - 1) = 0.068
        .{ .points = &testBoxPoints(Vec3.one()), .opts = .{ .max_convex_radius = 0.05 }, .expected = 0.05 },
        .{ .points = &testBoxPoints(Vec3.one()), .opts = .{ .max_convex_radius = 0.5 }, .expected = 0.05 / (@sqrt(3.0) - 1.0) },
        // A bigger allowed error: limited by the thickness of the hull (2 * 0.1)
        .{ .points = &testBoxPoints(Vec3.init(1, 0.1, 1)), .opts = .{ .max_convex_radius = 5.0, .max_error_convex_radius = 10.0 }, .expected = 0.1 },
        // A zero convex radius stays zero
        .{ .points = &testBoxPoints(Vec3.one()), .opts = .{ .max_convex_radius = 0.0 }, .expected = 0.0 },
    };
    for (cases) |c| {
        var result = try testCreateHull(allocator, c.points, c.opts);
        defer result.deinit();
        try testing.expectApproxEqRel(c.expected, result.getPtr().?.cast(ConvexHullShape).getConvexRadius(), 1.0e-5);
    }

    // A sharp tip: the convex radius gets much smaller than the thickness allows
    var result = try testCreateHull(allocator, &.{ Vec3.init(-1, 0, -1), Vec3.init(1, 0, -1), Vec3.init(0, 0, 1), Vec3.init(0, 10, 0) }, .{ .max_convex_radius = 0.5 });
    defer result.deinit();
    const tip_radius = result.getPtr().?.cast(ConvexHullShape).getConvexRadius();
    try testing.expect(tip_radius > 0.0 and tip_radius < 0.05);
}

test "ConvexHullShape: points use 1, 2 or 3 planes to shrink" {
    const allocator = testing.allocator;

    // A box with a very flat pyramid on top: the planes of the tip are less than 1 degree apart, so it uses 1 plane
    var tip_points: [9]Vec3 = undefined;
    @memcpy(tip_points[0..8], testBoxPoints(Vec3.one())[0..8]);
    tip_points[8] = Vec3.init(0, 1.005, 0);
    var tip_result = try testCreateHull(allocator, &tip_points, .{ .hull_tolerance = 1.0e-4 });
    defer tip_result.deinit();
    const tip_hull = tip_result.getPtr().?.cast(ConvexHullShape);
    try testing.expectEqual(@as(u32, 9), tip_hull.getNumPoints());
    var num_faces_count = [4]u32{ 0, 0, 0, 0 };
    for (tip_hull.points.items) |point| num_faces_count[@intCast(point.num_faces)] += 1;
    try testing.expectEqual(@as(u32, 1), num_faces_count[1]);
    try testing.expectEqual(@as(u32, 8), num_faces_count[3]);

    // A prism with 128 sides: the side planes are so close that the cap vertices use 2 planes
    var prism_result = try testCreateHull(allocator, &testPrismPoints(128), .{});
    defer prism_result.deinit();
    const prism = prism_result.getPtr().?.cast(ConvexHullShape);
    try testing.expectEqual(@as(u32, 256), prism.getNumPoints());
    try testing.expectEqual(@as(u32, 128 + 2), prism.getNumFaces());
    for (prism.points.items) |point| try testing.expectEqual(@as(i32, 2), point.num_faces);
    var num_caps: u32 = 0;
    for (0..prism.getNumFaces()) |f| num_caps += @intFromBool(prism.getNumVerticesInFace(@intCast(f)) == 128);
    try testing.expectEqual(@as(u32, 2), num_caps);

    // Shrinking works for every kind of point: the shrunk points are inside the hull, about the convex radius from it
    // (non uniform scales change the angles between the planes, then the planes that were not used can be closer)
    for ([_]*const ConvexHullShape{ tip_hull, prism }) |hull| {
        for ([_]Vec3{ Vec3.one(), Vec3.init(2, -1, 0.5) }, [_]f32{ 0.99, 0.9 }) |scale, fraction| {
            var buffer: ConvexShape.SupportBuffer = .{};
            const support = hull.base.getSupportFunction(.exclude_convex_radius, &buffer, scale);
            try testing.expect(support.getConvexRadius() > 0.0);
            const no_convex: *const ConvexHullShape.HullNoConvex = @alignCast(@fieldParentPtr("base", support));
            try testing.expectEqual(hull.getNumPoints(), no_convex.getPointsConst().len);
            for (no_convex.getPointsConst().constSlice()) |p| {
                for (hull.getPlanes()) |plane|
                    try testing.expect(plane.scaled(scale).signedDistance(p) < -fraction * support.getConvexRadius());
            }
        }
    }
}

test "ConvexHullShape: support functions of every mode" {
    const allocator = testing.allocator;

    var result = try testCreateHull(allocator, &testBoxPoints(Vec3.init(1, 2, 3)), .{ .max_convex_radius = 0.05 });
    defer result.deinit();
    const hull = result.getPtr().?.cast(ConvexHullShape);
    try testing.expectEqual(@as(f32, 0.05), hull.getConvexRadius());
    var buffer: ConvexShape.SupportBuffer = .{};
    const direction = Vec3.init(1, -1, 1);

    // Include convex radius / default: the corners of the hull, scaled
    for ([_]ConvexShape.SupportMode{ .include_convex_radius, .default }) |mode| {
        const support = hull.base.getSupportFunction(mode, &buffer, Vec3.one());
        try testing.expectEqual(@as(f32, 0.0), support.getConvexRadius());
        try testing.expect(support.getSupport(direction).isClose(Vec3.init(1, -2, 3), .{ .max_dist_sq = 1.0e-10 }));
        const scaled = hull.base.getSupportFunction(mode, &buffer, Vec3.init(-2, 1, 1));
        try testing.expectEqual(@as(f32, 0.0), scaled.getConvexRadius());
        try testing.expect(scaled.getSupport(direction).isClose(Vec3.init(2, -2, 3), .{ .max_dist_sq = 1.0e-10 }));
    }

    // Exclude convex radius: the corners move inwards by the convex radius along every axis
    const support = hull.base.getSupportFunction(.exclude_convex_radius, &buffer, Vec3.one());
    try testing.expectEqual(@as(f32, 0.05), support.getConvexRadius());
    try testing.expect(support.getSupport(direction).isClose(Vec3.init(0.95, -1.95, 2.95), .{ .max_dist_sq = 1.0e-10 }));
    const scaled = hull.base.getSupportFunction(.exclude_convex_radius, &buffer, Vec3.init(-2, 1, 1));
    try testing.expectEqual(@as(f32, 0.05), scaled.getConvexRadius());
    try testing.expect(scaled.getSupport(direction).isClose(Vec3.init(1.95, -1.95, 2.95), .{ .max_dist_sq = 1.0e-10 }));

    // Without a convex radius every mode returns the hull itself
    var zero_result = try testCreateHull(allocator, &testBoxPoints(Vec3.init(1, 2, 3)), .{ .max_convex_radius = 0.0 });
    defer zero_result.deinit();
    const zero_hull = zero_result.getPtr().?.cast(ConvexHullShape);
    for ([_]ConvexShape.SupportMode{ .include_convex_radius, .exclude_convex_radius, .default }) |mode| {
        for ([_]Vec3{ Vec3.one(), Vec3.init(-2, 1, 1) }) |scale| {
            const s = zero_hull.base.getSupportFunction(mode, &buffer, scale);
            try testing.expectEqual(@as(f32, 0.0), s.getConvexRadius());
            try testing.expect(s.getSupport(direction).isClose(Vec3.init(1, -2, 3).mul(scale.abs()), .{ .max_dist_sq = 1.0e-10 }));
        }
    }
}

test "ConvexHullShape: surface normal and supporting face (scaled, inside out, many vertices)" {
    const allocator = testing.allocator;

    var result = try testCreateHull(allocator, &testBoxPoints(Vec3.init(1, 2, 3)), .{});
    defer result.deinit();
    const shape = result.getPtr().?;

    // The closest plane
    try testing.expect(shape.getSurfaceNormal(.empty, Vec3.init(0.9, 0.5, 0.5)).isClose(Vec3.axisX(), .{}));
    try testing.expect(shape.getSurfaceNormal(.empty, Vec3.init(0.1, -1.95, 0.5)).isClose(Vec3.axisY().negate(), .{}));
    try testing.expect(shape.getSurfaceNormal(.empty, Vec3.init(0, 0, 3)).isClose(Vec3.axisZ(), .{}));

    // Supporting face: the face whose normal points against the direction the most, scaled and transformed
    var face: Shape.SupportingFace = .empty;
    shape.getSupportingFace(.empty, Vec3.axisX(), Vec3.init(-2, 1, 1), Mat44.translation(Vec3.init(10, 0, 0)), &face);
    try testing.expectEqual(@as(u32, 4), face.len);
    for (face.constSlice()) |v| try testing.expectApproxEqAbs(@as(f32, 8.0), v.getX(), 1.0e-5);

    // A face with 40 vertices returns every third vertex (half the capacity of the face buffer), inside out scales
    // reverse the order
    var prism_result = try testCreateHull(allocator, &testPrismPoints(40), .{});
    defer prism_result.deinit();
    const prism = prism_result.getPtr().?;
    var top: Shape.SupportingFace = .empty;
    prism.getSupportingFace(.empty, Vec3.axisY().negate(), Vec3.one(), Mat44.identity(), &top);
    try testing.expectEqual(@as(u32, 14), top.len);
    for (top.constSlice()) |v| try testing.expectApproxEqAbs(@as(f32, 1.0), v.getY(), 1.0e-5);
    var flipped: Shape.SupportingFace = .empty;
    prism.getSupportingFace(.empty, Vec3.axisY().negate(), Vec3.init(-1, 1, 1), Mat44.identity(), &flipped);
    try testing.expectEqual(@as(u32, 14), flipped.len);
    const top_face = prism.cast(ConvexHullShape);
    var top_index: u32 = 0;
    for (0..top_face.getNumFaces()) |f| {
        if (top_face.getPlanes()[f].getNormal().getY() > 0.99) top_index = @intCast(f);
    }
    var top_vertices: [40]u32 = undefined;
    try testing.expectEqual(@as(u32, 40), top_face.getFaceVertices(top_index, &top_vertices));
    for (0..14) |i| {
        try testing.expect(top.constSlice()[i].eql(top_face.getPoint(top_vertices[3 * i])));
        try testing.expect(flipped.constSlice()[i].eql(top_face.getPoint(top_vertices[39 - 3 * i]).mul(Vec3.init(-1, 1, 1))));
    }
}

test "ConvexHullShape: ray casts (solid hulls, flat hulls), collide point, filters and the collector context" {
    const allocator = testing.allocator;

    var result = try testCreateHull(allocator, &testBoxPoints(Vec3.init(1, 2, 3)), .{});
    defer result.deinit();
    const shape = result.getPtr().?;
    const creator = SubShapeIDCreator.pushID(.{}, 2, 3);

    // Single hit
    var hit: RayCastResult = .{};
    try testing.expect(shape.castRay(.init(Vec3.init(-2, 0, 0), Vec3.init(4, 0, 0)), creator, &hit));
    try testing.expectApproxEqAbs(@as(f32, 0.25), hit.fraction, 1.0e-6);
    try testing.expect(hit.sub_shape_id2.eql(creator.getID()));
    try testing.expect(!shape.castRay(.init(Vec3.init(-2, 0, 0), Vec3.init(4, 0, 0)), creator, &hit)); // Not closer
    try testing.expect(!shape.castRay(.init(Vec3.init(-2, 5, 0), Vec3.init(4, 0, 0)), creator, &hit)); // Parallel and outside
    try testing.expect(!shape.castRay(.init(Vec3.init(-2, 0, 0), Vec3.init(0.5, 0, 0)), creator, &hit)); // Too short
    try testing.expect(shape.castRay(.init(Vec3.zero(), Vec3.init(4, 0, 0)), creator, &hit)); // Starts inside
    try testing.expectEqual(@as(f32, 0.0), hit.fraction);
    var zero_hit: RayCastResult = .{};
    try testing.expect(shape.castRay(.init(Vec3.init(0.5, 0, 0), Vec3.zero()), creator, &zero_hit)); // Zero length inside
    try testing.expect(!shape.castRay(.init(Vec3.init(5, 0, 0), Vec3.zero()), creator, &zero_hit)); // Zero length outside

    // Collector: front and back face hits, the body ID of the context
    var settings: RayCastSettings = .{};
    settings.setBackFaceMode(.collide_with_back_faces);
    var hits = AllHitCollisionCollector(CastRayCollector).init(allocator);
    defer hits.deinit();
    const context = TransformedShape.init(RVec3.zero(), Quat.identity(), null, .init(8), .{});
    hits.base.setContext(&context);
    shape.castRayCollector(.init(Vec3.init(-2, 0, 0), Vec3.init(4, 0, 0)), &settings, creator, &hits.base, &.{});
    try hits.checkError();
    try testing.expectEqual(@as(usize, 2), hits.hits.items.len);
    try testing.expectApproxEqAbs(@as(f32, 0.25), hits.hits.items[0].fraction, 1.0e-6);
    try testing.expectApproxEqAbs(@as(f32, 0.75), hits.hits.items[1].fraction, 1.0e-6);
    try testing.expect(hits.hits.items[0].body_id.eql(.init(8)));
    try testing.expect(hits.hits.items[1].sub_shape_id2.eql(creator.getID()));

    // Starting inside: no front face hit unless the hull is treated as solid
    hits.reset();
    settings.treat_convex_as_solid = false;
    shape.castRayCollector(.init(Vec3.zero(), Vec3.init(4, 0, 0)), &settings, creator, &hits.base, &.{});
    try hits.checkError();
    try testing.expectEqual(@as(usize, 1), hits.hits.items.len);
    try testing.expectApproxEqAbs(@as(f32, 0.25), hits.hits.items[0].fraction, 1.0e-6);

    // The shape filter rejects the shape
    const RejectAll = struct {
        pub const overrides = .{.shouldCollide};
        base: ShapeFilter = .init(@This()),
        pub fn shouldCollide(self: *const @This(), shape2: *const Shape, sub_shape_id2: SubShapeID) bool {
            _ = .{ self, shape2, sub_shape_id2 };
            return false;
        }
    };
    const reject: RejectAll = .{};
    hits.reset();
    shape.castRayCollector(.init(Vec3.init(-2, 0, 0), Vec3.init(4, 0, 0)), &settings, creator, &hits.base, &reject.base);
    try testing.expectEqual(@as(usize, 0), hits.hits.items.len);

    // Collide point (the surface counts as inside)
    var points = AllHitCollisionCollector(CollidePointCollector).init(allocator);
    defer points.deinit();
    points.base.setContext(&context);
    shape.collidePoint(Vec3.init(1, -2, 3), creator, &points.base, &.{});
    shape.collidePoint(Vec3.init(1.01, 0, 0), creator, &points.base, &.{});
    shape.collidePoint(Vec3.zero(), creator, &points.base, &reject.base);
    try points.checkError();
    try testing.expectEqual(@as(usize, 1), points.hits.items.len);
    try testing.expect(points.hits.items[0].sub_shape_id2.eql(creator.getID()));
    try testing.expect(points.hits.items[0].body_id.eql(.init(8)));

    // A flat hull (2 faces, the polygon is tested edge by edge)
    var flat_result = try testCreateHull(allocator, &.{ Vec3.init(-1, 0, -1), Vec3.init(1, 0, -1), Vec3.init(1, 0, 1), Vec3.init(-1, 0, 1), Vec3.init(0, 0, 0.5) }, .{});
    defer flat_result.deinit();
    const flat = flat_result.getPtr().?;
    try testing.expectEqual(@as(u32, 2), flat.cast(ConvexHullShape).getNumFaces());
    try testing.expectEqual(@as(f32, 0.0), flat.getVolume());
    var flat_hit: RayCastResult = .{};
    try testing.expect(flat.castRay(.init(Vec3.init(0.5, 2, 0.5), Vec3.init(0, -4, 0)), creator, &flat_hit));
    try testing.expectApproxEqAbs(@as(f32, 0.5), flat_hit.fraction, 1.0e-6);
    flat_hit = .{};
    try testing.expect(flat.castRay(.init(Vec3.init(0.5, -2, -0.5), Vec3.init(0, 4, 0)), creator, &flat_hit)); // From below
    try testing.expectApproxEqAbs(@as(f32, 0.5), flat_hit.fraction, 1.0e-6);
    flat_hit = .{};
    try testing.expect(!flat.castRay(.init(Vec3.init(1.5, 2, 0.5), Vec3.init(0, -4, 0)), creator, &flat_hit)); // Outside the polygon
    try testing.expect(!flat.castRay(.init(Vec3.init(0.5, 2, 0.5), Vec3.init(0, -1, 0)), creator, &flat_hit)); // Too short
    try testing.expect(!flat.castRay(.init(Vec3.init(-2, 0, 0), Vec3.init(4, 0, 0)), creator, &flat_hit)); // Parallel
    hits.reset();
    flat.castRayCollector(.init(Vec3.init(0.5, 2, 0.5), Vec3.init(0, -4, 0)), &settings, creator, &hits.base, &.{});
    try testing.expectEqual(@as(usize, 2), hits.hits.items.len); // Front and back face at the same fraction
    try testing.expectEqual(hits.hits.items[0].fraction, hits.hits.items[1].fraction);

    // A triangle: Jolt starts the edge loop at the vertex after the face (the first vertex of the back face), so the
    // edge from the last vertex back to the first one is not tested and a ray just outside of it hits
    var triangle_result = try testCreateHull(allocator, &.{ Vec3.init(-1, 0, -1), Vec3.init(1, 0, -1), Vec3.init(0, 0, 1) }, .{});
    defer triangle_result.deinit();
    const triangle = triangle_result.getPtr().?.cast(ConvexHullShape);
    try testing.expectEqual(@as(u32, 2), triangle.getNumFaces());
    var triangle_vertices: [3]u32 = undefined;
    _ = triangle.getFaceVertices(0, &triangle_vertices);
    const a = triangle.getPoint(triangle_vertices[0]);
    const b = triangle.getPoint(triangle_vertices[1]);
    const c = triangle.getPoint(triangle_vertices[2]);
    const center = a.add(b).add(c).divScalar(3.0);
    for ([_][2]Vec3{ .{ a, b }, .{ b, c }, .{ c, a } }, 0..) |edge, e| {
        const mid = edge[0].add(edge[1]).mulScalar(0.5);
        const outside = mid.add(mid.sub(center).mulScalar(0.1));
        var edge_hit: RayCastResult = .{};
        const did_hit = triangle.asShape().castRay(.init(outside.add(Vec3.init(0, 1, 0)), Vec3.init(0, -2, 0)), creator, &edge_hit);
        try testing.expectEqual(e == 2, did_hit);
    }
}

test "ConvexHullShape: GetSubmergedVolume" {
    const allocator = testing.allocator;

    var result = try testCreateHull(allocator, &testBoxPoints(Vec3.one()), .{});
    defer result.deinit();
    const shape = result.getPtr().?;
    const transform = Mat44.translation(Vec3.init(0, 5, 0));
    const surface = Plane.fromPointAndNormal(Vec3.init(0, 5, 0), Vec3.axisY());

    for ([_]Vec3{ Vec3.one(), Vec3.init(1, -1, 1), Vec3.init(2, 1, -0.5) }) |scale| {
        const total = 8.0 * @abs(scale.getX() * scale.getY() * scale.getZ());

        // Fully above / below the surface
        const above = shape.getSubmergedVolume(Mat44.translation(Vec3.init(0, 10, 0)), scale, surface, .{});
        try testing.expectApproxEqRel(total, above.total_volume, 1.0e-5);
        try testing.expectEqual(@as(f32, 0.0), above.submerged_volume);
        try testing.expect(above.center_of_buoyancy.eql(Vec3.zero()));
        const below = shape.getSubmergedVolume(Mat44.translation(Vec3.init(1, -10, 2)), scale, surface, .{});
        try testing.expectEqual(below.total_volume, below.submerged_volume);
        try testing.expect(below.center_of_buoyancy.eql(Vec3.init(1, -10, 2)));

        // Half submerged: the center of buoyancy is in the middle of the lower half (inside out scales give the same result)
        const half = shape.getSubmergedVolume(transform, scale, surface, .{});
        try testing.expectApproxEqRel(total, half.total_volume, 1.0e-5);
        try testing.expectApproxEqRel(0.5 * total, half.submerged_volume, 1.0e-4);
        try testing.expect(half.center_of_buoyancy.isClose(Vec3.init(0, 5 - 0.5 * @abs(scale.getY()), 0), .{ .max_dist_sq = 1.0e-8 }));
    }
}

test "ConvexHullShape: CollideSoftBodyVertices (unscaled and scaled, inside, outside a face and an edge)" {
    const allocator = testing.allocator;

    var result = try testCreateHull(allocator, &testBoxPoints(Vec3.one()), .{});
    defer result.deinit();
    const shape = result.getPtr().?;

    const transform = Mat44.rotationTranslation(Quat.rotation(Vec3.axisY(), 0.5 * math.pi), Vec3.init(10, 0, 0));
    for ([_]Vec3{ Vec3.one(), Vec3.init(2, 1, 1), Vec3.init(-1, 1, 1) }) |scale| {
        const sx = @abs(scale.getX());
        var positions = [_]Vec3{
            transform.mulVec3(Vec3.init(sx - 0.5, 0.1, 0.2)), // Inside, closest to +X
            transform.mulVec3(Vec3.init(sx + 2, 0, 0)), // Outside +X
            transform.mulVec3(Vec3.init(sx + 2, 3, 0)), // Outside the edge between +X and +Y
            transform.mulVec3(Vec3.zero()), // Infinite mass
        };
        var inv_masses = [_]f32{ 1, 1, 1, 0 };
        var planes: [4]Plane = @splat(Plane.init(Vec3.zero(), 0.0));
        var penetrations: [4]f32 = @splat(-math.flt_max);
        var indices: [4]i32 = @splat(-1);
        const vertices = CollideSoftBodyVertexIterator.init(.init(&positions[0], .{}), .init(&inv_masses[0], .{}), .init(&planes[0], .{}), .init(&penetrations[0], .{}), .init(&indices[0], .{}));
        shape.collideSoftBodyVertices(transform, scale, &vertices, 4, 7);

        // Inside: the closest face is +X (0.5 away)
        try testing.expectApproxEqAbs(@as(f32, 0.5), penetrations[0], 1.0e-5);
        try testing.expectEqual(@as(i32, 7), indices[0]);
        try testing.expect(planes[0].getNormal().isClose(transform.multiply3x3(Vec3.axisX()), .{ .max_dist_sq = 1.0e-10 }));
        try testing.expectApproxEqAbs(@as(f32, 0.0), planes[0].signedDistance(transform.mulVec3(Vec3.init(sx, 0, 0))), 1.0e-5);

        // Outside a face: negative penetration, the normal of the face
        try testing.expectApproxEqAbs(@as(f32, -2.0), penetrations[1], 1.0e-5);
        try testing.expect(planes[1].getNormal().isClose(transform.multiply3x3(Vec3.axisX()), .{ .max_dist_sq = 1.0e-10 }));

        // Outside an edge: the closest point on the edge
        try testing.expectApproxEqAbs(-@sqrt(@as(f32, 8.0)), penetrations[2], 1.0e-5);
        try testing.expect(planes[2].getNormal().isClose(transform.multiply3x3(Vec3.init(1, 1, 0).normalized()), .{ .max_dist_sq = 1.0e-10 }));
        try testing.expectApproxEqAbs(@as(f32, 0.0), planes[2].signedDistance(transform.mulVec3(Vec3.init(sx, 1, 0))), 1.0e-5);

        // Infinite mass: skipped
        try testing.expectEqual(-math.flt_max, penetrations[3]);
        try testing.expectEqual(@as(i32, -1), indices[3]);

        // A deeper penetration is not replaced
        penetrations[0] = 1.0;
        indices[0] = -1;
        shape.collideSoftBodyVertices(transform, scale, &vertices, 1, 7);
        try testing.expectEqual(@as(f32, 1.0), penetrations[0]);
        try testing.expectEqual(@as(i32, -1), indices[0]);
    }
}

test "ConvexHullShape: GetTrianglesStart / Next (blocks, inside out scales, materials)" {
    const allocator = testing.allocator;

    const material = try PhysicsMaterialSimple.create(allocator, "Hull", Color.red);
    var settings = try ConvexHullShapeSettings.init(allocator, &testPrismPoints(10), .{ .material = material.material() });
    defer settings.deinit();
    var result = try settings.asShapeSettings().createShape(allocator);
    defer result.deinit();
    const hull = result.getPtr().?.cast(ConvexHullShape);
    const shape = hull.asShape();

    // 10 sides (2 triangles each) and 2 caps (8 triangles each)
    try testing.expectEqual(@as(u32, 36), shape.getStats().num_triangles);
    const transform = Mat44.rotationTranslation(Quat.rotation(Vec3.axisZ(), 0.3), Vec3.init(1, 2, 3));
    for ([_]Vec3{ Vec3.one(), Vec3.init(1, -2, 1) }) |scale| {
        var context: Shape.GetTrianglesContext = .{};
        shape.getTrianglesStart(&context, AABox.biggest(), transform.getTranslation(), transform.getQuaternion(), scale);
        var vertices: [3 * 32]Float3 = undefined;
        var materials: [32]*const PhysicsMaterial = undefined;

        // The faces are returned whole: 32 triangles fit the caps and 8 sides, the remaining sides come next
        var total: u32 = 0;
        var calls: u32 = 0;
        while (true) : (calls += 1) {
            const count = shape.getTrianglesNext(&context, 32, &vertices, &materials);
            if (count == 0) break;
            for (materials[0..count]) |m| try testing.expect(m == material.material());
            for (0..count) |t| {
                // Every triangle is on the surface of the hull and faces outwards
                const v0 = Vec3.fromFloat3(vertices[3 * t]);
                const v1 = Vec3.fromFloat3(vertices[3 * t + 1]);
                const v2 = Vec3.fromFloat3(vertices[3 * t + 2]);
                const normal = v1.sub(v0).cross(v2.sub(v0));
                const center = v0.add(v1).add(v2).divScalar(3.0);
                try testing.expect(normal.dot(center.sub(transform.getTranslation())) > 0.0);
            }
            total += count;
        }
        try testing.expectEqual(@as(u32, 36), total);
        try testing.expectEqual(@as(u32, 2), calls);
    }
}

// Jolt's shared shape tests that use the convex hull (TestConvexHullShape, TestEmbeddedShape, TestCast2DBoxVsBox,
// BoxVsConvexHullNoConvexRadius, ...) are in ZoltTests/Physics (ShapeTests.zig, CastShapeTests.zig, ...)

test "ConvexHullShape: binary state, restoreFromBinaryState and the registration" {
    const allocator = testing.allocator;

    var result = try testCreateHull(allocator, &testBoxPoints(Vec3.init(1, 2, 3)), .{ .max_convex_radius = 0.25 });
    defer result.deinit();
    const hull = result.getPtr().?.castMut(ConvexHullShape);
    hull.asShapeMut().setUserData(0x123456789);
    hull.base.setDensity(321.0);

    var buffer: [1024]u8 = undefined;
    var writer: std.Io.Writer = .fixed(&buffer);
    var out = StreamWrapper.StreamOutWrapper.init(&writer);
    hull.asShape().saveBinaryState(out.streamOut());
    // Sub type, user data, density, center of mass, inertia, bounds, the 4 arrays (count + data), convex radius, volume, inner radius
    try testing.expectEqual(@as(usize, 1 + 8 + 4 + 12 + 64 + 24 + (4 + 8 * 32) + (4 + 6 * 4) + (4 + 6 * 16) + (4 + 24) + 4 + 4 + 4), writer.buffered().len);

    var reader: std.Io.Reader = .fixed(writer.buffered());
    var in = StreamWrapper.StreamInWrapper.init(&reader);
    var restored_result = try Shape.restoreFromBinaryState(allocator, in.streamIn());
    defer restored_result.deinit();
    const restored = restored_result.getPtr().?.cast(ConvexHullShape);
    try testing.expectEqual(@as(u64, 0x123456789), restored.asShape().getUserData());
    try testing.expectEqual(@as(f32, 321.0), restored.base.getDensity());
    try testing.expect(restored.center_of_mass.eql(hull.center_of_mass));
    try testing.expect(restored.inertia.eql(hull.inertia));
    try testing.expect(restored.local_bounds.eql(hull.local_bounds));
    try testing.expectEqualSlices(u8, std.mem.sliceAsBytes(hull.points.items), std.mem.sliceAsBytes(restored.points.items));
    try testing.expectEqualSlices(ConvexHullShape.Face, hull.faces.items, restored.faces.items);
    try testing.expectEqualSlices(u8, std.mem.sliceAsBytes(hull.planes.items), std.mem.sliceAsBytes(restored.planes.items));
    try testing.expectEqualSlices(u8, hull.vertex_idx.items, restored.vertex_idx.items);
    try testing.expectEqual(hull.convex_radius, restored.convex_radius);
    try testing.expectEqual(hull.volume, restored.volume);
    try testing.expectEqual(hull.inner_radius, restored.inner_radius);

    // Saving the restored shape gives the same bytes
    var buffer2: [1024]u8 = undefined;
    var writer2: std.Io.Writer = .fixed(&buffer2);
    var out2 = StreamWrapper.StreamOutWrapper.init(&writer2);
    restored.asShape().saveBinaryState(out2.streamOut());
    try testing.expectEqualSlices(u8, writer.buffered(), writer2.buffered());

    // Truncated: Jolt's error text
    var short_reader: std.Io.Reader = .fixed(writer.buffered()[0 .. writer.buffered().len - 1]);
    var short_in = StreamWrapper.StreamInWrapper.init(&short_reader);
    var short_result = try Shape.restoreFromBinaryState(allocator, short_in.streamIn());
    defer short_result.deinit();
    try testing.expectEqualStrings("Failed to restore shape", short_result.getError());

    // ShapeFunctions
    try testing.expect(ShapeFunctions.get(.convex_hull).construct != null);
    try testing.expect(ShapeFunctions.get(.convex_hull).color.eql(Color.green));
    const constructed = try ShapeFunctions.get(.convex_hull).construct.?(allocator);
    defer constructed.destroy();
    try testing.expect(constructed.getSubType() == .convex_hull);
    try testing.expectEqual(@as(f32, math.flt_max), constructed.getInnerRadius());
}

test "ConvexHullShape: every creation path that allocates reports out of memory" {
    const allocator = testing.allocator;
    const points = testBoxPoints(Vec3.init(1, 2, 3));

    // Settings: the copy of the points, the settings object
    var failing = std.testing.FailingAllocator.init(allocator, .{ .fail_index = 0 });
    try testing.expectError(error.OutOfMemory, ConvexHullShapeSettings.init(failing.allocator(), &points, .{}));
    for (0..2) |fail_index| {
        var failing_create = std.testing.FailingAllocator.init(allocator, .{ .fail_index = fail_index });
        try testing.expectError(error.OutOfMemory, ConvexHullShapeSettings.create(failing_create.allocator(), &points, .{}));
    }
    try testing.expectError(error.OutOfMemory, ShapeFunctions.get(.convex_hull).construct.?(failing.allocator()));

    // CreateShape: the shape, the hull builder, the vertex map, the arrays of the shape. Out of memory is not cached and
    // leaks nothing.
    var settings = try ConvexHullShapeSettings.init(allocator, &points, .{ .max_convex_radius = 0.2 });
    defer settings.deinit();
    var fail_index: usize = 0;
    while (true) : (fail_index += 1) {
        var failing_create = std.testing.FailingAllocator.init(allocator, .{ .fail_index = fail_index });
        var result = settings.asShapeSettings().createShape(failing_create.allocator()) catch |err| {
            try testing.expectEqual(error.OutOfMemory, err);
            try testing.expect(settings.base.base.cached_result.isEmpty());
            continue;
        };
        defer result.deinit();
        try testing.expect(result.isValid());
        try testing.expectEqual(@as(u32, 8), result.getPtr().?.cast(ConvexHullShape).getNumPoints());
        try testing.expect(fail_index > 10); // Many allocations were tested
        break;
    }

    // Restore: the shape and its 4 arrays
    var result = try settings.asShapeSettings().createShape(allocator);
    defer result.deinit();
    var buffer: [1024]u8 = undefined;
    var writer: std.Io.Writer = .fixed(&buffer);
    var out = StreamWrapper.StreamOutWrapper.init(&writer);
    result.getPtr().?.saveBinaryState(out.streamOut());
    fail_index = 0;
    while (true) : (fail_index += 1) {
        var failing_restore = std.testing.FailingAllocator.init(allocator, .{ .fail_index = fail_index });
        var reader: std.Io.Reader = .fixed(writer.buffered());
        var in = StreamWrapper.StreamInWrapper.init(&reader);
        var restored = Shape.restoreFromBinaryState(failing_restore.allocator(), in.streamIn()) catch |err| {
            try testing.expectEqual(error.OutOfMemory, err);
            continue;
        };
        defer restored.deinit();
        try testing.expect(restored.isValid());
        try testing.expectEqual(@as(usize, if (Core.debug_renderer) 6 else 5), fail_index); // The draw cache is one more
        break;
    }
}
