#ifndef LEDAS_GEOM_H
#define LEDAS_GEOM_H

#include <cmath>
#include <ostream>

#define EPS 1e-12

namespace ledas_geom {

class Vector3D {
public:
    double x{};
    double y{};
    double z{};

    Vector3D() = default;
    Vector3D(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

    Vector3D operator+(const Vector3D& other) const {
        return {x + other.x, y + other.y, z + other.z};
    }

    Vector3D operator-(const Vector3D& other) const {
        return {x - other.x, y - other.y, z - other.z};
    }

    Vector3D operator*(double scalar) const {
        return {x * scalar, y * scalar, z * scalar};
    }

    Vector3D operator/(double scalar) const {
        return {x / scalar, y / scalar, z / scalar};
    }

    Vector3D& operator+=(const Vector3D& other) {
        x += other.x; y += other.y; z += other.z;
        return *this;
    }

    Vector3D& operator-=(const Vector3D& other) {
        x -= other.x; y -= other.y; z -= other.z;
        return *this;
    }

    double dot(const Vector3D& other) const {
        return x * other.x + y * other.y + z * other.z;
    }

    Vector3D cross(const Vector3D& other) const {
        return {
            y * other.z - z * other.y,
            z * other.x - x * other.z,
            x * other.y - y * other.x
        };
    }

    double normSquared() const {
        return x * x + y * y + z * z;
    }

    double norm() const {
        return std::sqrt(normSquared());
    }

    bool almostEqual(const Vector3D& other, double eps = EPS) const {
        return (*this - other).normSquared() <= eps * eps;
    }
};

inline std::ostream& operator<<(std::ostream& os, const Vector3D& vec) {
    os << "(" << vec.x << ", " << vec.y << ", " << vec.z << ")";
    return os;
}

class Segment3D {
public:
    Vector3D start;
    Vector3D end;

    Segment3D() = default;
    Segment3D(const Vector3D& start_, const Vector3D& end_) : start(start_), end(end_) {}

    Vector3D direction() const {
        return end - start;
    }

    bool isDegenerate(double eps = EPS) const {
        return direction().normSquared() <= eps * eps;
    }
};

bool intersect(const Segment3D& seg1,
               const Segment3D& seg2,
               Vector3D& intersectionPoint,
               double eps = EPS);

} // namespace ledas_geom

// ================== IMPLEMENTATION SECTION ==================

#ifdef LEDAS_GEOM_IMPLEMENTATION

#include <algorithm>

namespace ledas_geom {
namespace detail {

inline double absd(double val) {
    return val < 0 ? -val : val;
}

inline bool isNearZero(double val, double eps = EPS) {
    return absd(val) <= eps;
}

inline bool inSegment01(double t, double eps = EPS) {
    return t >= -eps && t <= 1.0 + eps;
}

inline bool isPointOnSegment(const Vector3D& point,
                             const Segment3D& segment,
                             double eps = EPS) {
    const Vector3D dir = segment.direction();
    const double len2 = dir.normSquared();

    if (len2 <= eps * eps) {
        return (point - segment.start).normSquared() <= eps * eps;
    }

    const Vector3D w = point - segment.start;
    const double t = w.dot(dir) / len2;

    if (!inSegment01(t, eps)) {
        return false;
    }

    Vector3D projection = segment.start + dir * t;
    return projection.almostEqual(point, eps);
}

inline int dominantAxis(const Vector3D& vec) {
    double ax = std::abs(vec.x);
    double ay = std::abs(vec.y);
    double az = std::abs(vec.z);

    if (ax >= ay && ax >= az) {
        return 0; // X is dominant
    } else if (ay >= ax && ay >= az) {
        return 1; // Y is dominant
    } else {
        return 2; // Z is dominant
    }
}

inline double getAxis(const Vector3D& vec, int axis) {
    switch (axis) {
        case 0: return vec.x;
        case 1: return vec.y;
        case 2: return vec.z;
        default: return 0.0; // unreachable
    }
}

inline bool intersectCollinear(const Segment3D& seg1,
                              const Segment3D& seg2,
                              Vector3D& intersectionPoint,
                              double eps = EPS) {
    const Vector3D u = seg1.direction();
    const Vector3D p = seg1.start;
    const Vector3D q = seg2.start;

    int axis = dominantAxis(u);
    double p0 = getAxis(p, axis);
    double p1 = getAxis(seg1.end, axis);
    double q0 = getAxis(q, axis);
    double q1 = getAxis(seg2.end, axis);

    if (p1 < p0) std::swap(p0, p1);
    if (q1 < q0) std::swap(q0, q1);

    double left = std::max(p0, q0);
    double right = std::min(p1, q1);

    if (left > right + eps) {
        return false;
    }

    if (!isNearZero(right - left, eps)) {
        return false;
    }

    double uAxis = getAxis(u, axis);
    double t = 0.0;
    if (!isNearZero(uAxis, eps)) {
        double pStartAxis = getAxis(p, axis);
        t = (left - pStartAxis) / uAxis;
    }

    intersectionPoint = p + u * t;
    return true;
}

inline bool intersectNonParallel(const Segment3D& seg1,
                                 const Segment3D& seg2,
                                 Vector3D& intersectionPoint,
                                 double eps = EPS) {
    const Vector3D p = seg1.start;
    const Vector3D q = seg2.start;
    const Vector3D u = seg1.direction();
    const Vector3D v = seg2.direction();
    const Vector3D w0 = p - q;
    
    const double a = u.dot(u);
    const double b = u.dot(v);
    const double c = v.dot(v);
    const double d = u.dot(w0);
    const double e = v.dot(w0);

    const double D = a * c - b * b;
    if (isNearZero(D, eps)) {
        return false;
    }

    const double s = (b * e - c * d) / D;
    const double t = (a * e - b * d) / D;

    if (!inSegment01(s, eps) || !inSegment01(t, eps)) {
        return false;
    }

    const Vector3D pointOnSeg1 = p + u * s;
    const Vector3D pointOnSeg2 = q + v * t;

    if (!pointOnSeg1.almostEqual(pointOnSeg2, eps)) {
        return false;
    }

    intersectionPoint = (pointOnSeg1 + pointOnSeg2) * 0.5;
    return true;
}
} // namespace detail

inline bool intersect(const Segment3D& seg1,
                      const Segment3D& seg2,
                      Vector3D& intersectionPoint,
                      double eps) {
    const bool deg1 = seg1.isDegenerate(eps);
    const bool deg2 = seg2.isDegenerate(eps);

    if (deg1 && deg2) {
        if (seg1.start.almostEqual(seg2.start, eps)) {
            intersectionPoint = seg1.start;
            return true;
        }
        return false;
    }

    if (deg1) {
        if (detail::isPointOnSegment(seg1.start, seg2, eps)) {
            intersectionPoint = seg1.start;
            return true;
        }
        return false;
    }

    if (deg2) {
        if (detail::isPointOnSegment(seg2.start, seg1, eps)) {
            intersectionPoint = seg2.start;
            return true;
        }
        return false;
    }

    const Vector3D u = seg1.direction();
    const Vector3D v = seg2.direction();
    const Vector3D w0 = seg1.start - seg2.start;

    const Vector3D uxv = u.cross(v);
    if (uxv.norm() <= eps * (u.norm() + v.norm())) {
        if (u.cross(w0).norm() > eps * u.norm()) {
            return false;
        }
        return detail::intersectCollinear(seg1, seg2, intersectionPoint, eps);
    }

    return detail::intersectNonParallel(seg1, seg2, intersectionPoint, eps);
}

} // namespace ledas_geom

#endif // LEDAS_GEOM_IMPLEMENTATION

#endif // LEDAS_GEOM_H