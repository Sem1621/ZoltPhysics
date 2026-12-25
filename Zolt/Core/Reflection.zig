//! Zolt addition, no Jolt file: the fields of a struct or an enum as one comptime array, for the reflection loops.
//! `std.builtin.Type` lists the names, the types and the values in separate arrays.
//! Status: complete

const std = @import("std");

pub const StructField = struct {
    name: [:0]const u8,
    type: type,
    attrs: std.builtin.Type.Struct.FieldAttributes,
};

pub const EnumField = struct {
    name: [:0]const u8,
    value: comptime_int,
};

/// The fields of the struct T in declaration order. Inline, so that the result is comptime-known at the caller
pub inline fn structFields(comptime T: type) *const [@typeInfo(T).@"struct".field_names.len]StructField {
    return comptime blk: {
        const info = @typeInfo(T).@"struct";
        var fields: [info.field_names.len]StructField = undefined;
        for (&fields, info.field_names, info.field_types, info.field_attrs) |*field, name, Field, attrs|
            field.* = .{ .name = name, .type = Field, .attrs = attrs };
        const result = fields;
        break :blk &result;
    };
}

/// The fields of the enum T in declaration order
pub inline fn enumFields(comptime T: type) *const [@typeInfo(T).@"enum".field_names.len]EnumField {
    return comptime blk: {
        const info = @typeInfo(T).@"enum";
        var fields: [info.field_names.len]EnumField = undefined;
        for (&fields, info.field_names, info.field_values) |*field, name, value|
            field.* = .{ .name = name, .value = value };
        const result = fields;
        break :blk &result;
    };
}

test "Reflection lists the fields in declaration order" {
    const S = struct { a: u8, b: f32 = 1 };
    const fields = structFields(S);
    try std.testing.expectEqual(2, fields.len);
    try std.testing.expectEqualStrings("b", fields[1].name);
    try std.testing.expect(fields[1].type == f32);
    try std.testing.expectEqual(@as(?f32, 1), fields[1].attrs.defaultValue(f32));

    const E = enum(u8) { x = 3, y };
    try std.testing.expectEqualStrings("y", enumFields(E)[1].name);
    try std.testing.expectEqual(4, enumFields(E)[1].value);
}
