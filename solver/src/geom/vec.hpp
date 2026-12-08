// Basic 2D types: Vec2, Ring, AABB, Circle (docs/ALGO.md §2, §9 task 4).
#pragma once

#include <cmath>
#include <vector>

namespace geom {

struct Vec2 {
    double x = 0.0, y = 0.0;
};

inline Vec2 operator+(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
inline Vec2 operator-(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
inline Vec2 operator-(Vec2 a) { return {-a.x, -a.y}; }
inline Vec2 operator*(Vec2 a, double s) { return {a.x * s, a.y * s}; }
inline Vec2 operator*(double s, Vec2 a) { return {a.x * s, a.y * s}; }
inline Vec2& operator+=(Vec2& a, Vec2 b) { a.x += b.x; a.y += b.y; return a; }
inline Vec2& operator-=(Vec2& a, Vec2 b) { a.x -= b.x; a.y -= b.y; return a; }
inline bool operator==(Vec2 a, Vec2 b) { return a.x == b.x && a.y == b.y; }
inline bool operator!=(Vec2 a, Vec2 b) { return !(a == b); }
inline double dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
inline double cross(Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; }
inline double norm(Vec2 a) { return std::hypot(a.x, a.y); }
inline double norm2(Vec2 a) { return a.x * a.x + a.y * a.y; }
// Orientation of (o, a, b): > 0 left turn (CCW), < 0 right turn, 0 collinear (in double).
inline double orient(Vec2 o, Vec2 a, Vec2 b) { return cross(a - o, b - o); }
// Rot(theta) * v.
inline Vec2 rotate(Vec2 v, double c, double s) { return {c * v.x - s * v.y, s * v.x + c * v.y}; }
inline Vec2 rotate(Vec2 v, double theta) { return rotate(v, std::cos(theta), std::sin(theta)); }

// Closed polygon, counter-clockwise, no closing duplicate vertex.
using Ring = std::vector<Vec2>;

struct AABB {
    double x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0;
};

// Closed boxes: touching counts as overlapping.
inline bool overlaps(const AABB& a, const AABB& b) {
    return a.x0 <= b.x1 && b.x0 <= a.x1 && a.y0 <= b.y1 && b.y0 <= a.y1;
}
inline AABB grown(const AABB& a, double d) { return {a.x0 - d, a.y0 - d, a.x1 + d, a.y1 + d}; }
inline AABB intersection(const AABB& a, const AABB& b) {
    return {a.x0 > b.x0 ? a.x0 : b.x0, a.y0 > b.y0 ? a.y0 : b.y0,
            a.x1 < b.x1 ? a.x1 : b.x1, a.y1 < b.y1 ? a.y1 : b.y1};
}
// Euclidean distance between two boxes (0 when they overlap).
inline double boxDistance(const AABB& a, const AABB& b) {
    const double dx = std::fmax(0.0, std::fmax(a.x0 - b.x1, b.x0 - a.x1));
    const double dy = std::fmax(0.0, std::fmax(a.y0 - b.y1, b.y0 - a.y1));
    return std::hypot(dx, dy);
}

struct Circle {
    Vec2 c;
    double r = 0.0;
};

}  // namespace geom
