// Minimal fixed-size linear algebra for flight code (no heap, no exceptions).
// Quaternions are scalar-last [x y z w]; q_AB rotates B-frame vectors into A.
#ifndef COMPONENTS_COMMON_VEC_HPP
#define COMPONENTS_COMMON_VEC_HPP
#include <cmath>

namespace Fsw {

struct V3 {
    double x = 0, y = 0, z = 0;
    V3() = default;
    V3(double a, double b, double c) : x(a), y(b), z(c) {}
    double& operator[](int i) { return i == 0 ? x : (i == 1 ? y : z); }
    double operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
};
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator-(V3 a) { return {-a.x, -a.y, -a.z}; }
inline V3 operator*(double s, V3 a) { return {s * a.x, s * a.y, s * a.z}; }
inline V3 operator*(V3 a, double s) { return s * a; }
inline double dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double norm(V3 a) { return std::sqrt(dot(a, a)); }
inline V3 unit(V3 a) {
    const double n = norm(a);
    return n > 0 ? (1.0 / n) * a : V3{0, 0, 0};
}

struct M3 {
    double m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    V3 row(int i) const { return {m[i][0], m[i][1], m[i][2]}; }
};
inline V3 operator*(const M3& A, V3 v) {
    return {A.m[0][0] * v.x + A.m[0][1] * v.y + A.m[0][2] * v.z, A.m[1][0] * v.x + A.m[1][1] * v.y + A.m[1][2] * v.z,
            A.m[2][0] * v.x + A.m[2][1] * v.y + A.m[2][2] * v.z};
}
inline M3 operator*(const M3& A, const M3& B) {
    M3 C;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            C.m[i][j] = 0;
            for (int k = 0; k < 3; k++) C.m[i][j] += A.m[i][k] * B.m[k][j];
        }
    return C;
}
inline M3 transpose(const M3& A) {
    M3 T;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) T.m[i][j] = A.m[j][i];
    return T;
}
inline M3 rows(V3 a, V3 b, V3 c) {
    M3 M;
    for (int j = 0; j < 3; j++) {
        M.m[0][j] = a[j];
        M.m[1][j] = b[j];
        M.m[2][j] = c[j];
    }
    return M;
}
inline M3 rotz(double a) {
    M3 R;
    R.m[0][0] = std::cos(a); R.m[0][1] = std::sin(a); R.m[0][2] = 0;
    R.m[1][0] = -std::sin(a); R.m[1][1] = std::cos(a); R.m[1][2] = 0;
    R.m[2][0] = 0; R.m[2][1] = 0; R.m[2][2] = 1;
    return R;
}
inline M3 roty(double a) {
    M3 R;
    R.m[0][0] = std::cos(a); R.m[0][1] = 0; R.m[0][2] = -std::sin(a);
    R.m[1][0] = 0; R.m[1][1] = 1; R.m[1][2] = 0;
    R.m[2][0] = std::sin(a); R.m[2][1] = 0; R.m[2][2] = std::cos(a);
    return R;
}

struct Q {
    double x = 0, y = 0, z = 0, w = 1;
};
inline Q qmul(Q a, Q b) {  // a (x) b, Hamilton, scalar-last
    return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}
inline Q qconj(Q a) { return {-a.x, -a.y, -a.z, a.w}; }
inline Q qnorm(Q a) {
    const double n = std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w);
    Q r{a.x / n, a.y / n, a.z / n, a.w / n};
    if (r.w < 0) r = {-r.x, -r.y, -r.z, -r.w};
    return r;
}
// DCM (A<-B, "C_AB") from quaternion q_AB: v_A = C v_B ... we use passive DCM_BN convention:
// dcm(q_BN) maps N-frame components into B-frame components.
inline M3 q2dcm(Q q) {
    const double x = q.x, y = q.y, z = q.z, w = q.w;
    M3 C;
    C.m[0][0] = w * w + x * x - y * y - z * z; C.m[0][1] = 2 * (x * y + w * z); C.m[0][2] = 2 * (x * z - w * y);
    C.m[1][0] = 2 * (x * y - w * z); C.m[1][1] = w * w - x * x + y * y - z * z; C.m[1][2] = 2 * (y * z + w * x);
    C.m[2][0] = 2 * (x * z + w * y); C.m[2][1] = 2 * (y * z - w * x); C.m[2][2] = w * w - x * x - y * y + z * z;
    return C;
}
inline Q dcm2q(const M3& C) {  // inverse of q2dcm (Shepperd)
    const double tr = C.m[0][0] + C.m[1][1] + C.m[2][2];
    Q q;
    if (tr > 0) {
        const double s = 2 * std::sqrt(tr + 1);
        q.w = 0.25 * s;
        q.x = (C.m[1][2] - C.m[2][1]) / s;
        q.y = (C.m[2][0] - C.m[0][2]) / s;
        q.z = (C.m[0][1] - C.m[1][0]) / s;
    } else if (C.m[0][0] > C.m[1][1] && C.m[0][0] > C.m[2][2]) {
        const double s = 2 * std::sqrt(1 + C.m[0][0] - C.m[1][1] - C.m[2][2]);
        q.w = (C.m[1][2] - C.m[2][1]) / s;
        q.x = 0.25 * s;
        q.y = (C.m[0][1] + C.m[1][0]) / s;
        q.z = (C.m[2][0] + C.m[0][2]) / s;
    } else if (C.m[1][1] > C.m[2][2]) {
        const double s = 2 * std::sqrt(1 + C.m[1][1] - C.m[0][0] - C.m[2][2]);
        q.w = (C.m[2][0] - C.m[0][2]) / s;
        q.x = (C.m[0][1] + C.m[1][0]) / s;
        q.y = 0.25 * s;
        q.z = (C.m[1][2] + C.m[2][1]) / s;
    } else {
        const double s = 2 * std::sqrt(1 + C.m[2][2] - C.m[0][0] - C.m[1][1]);
        q.w = (C.m[0][1] - C.m[1][0]) / s;
        q.x = (C.m[2][0] + C.m[0][2]) / s;
        q.y = (C.m[1][2] + C.m[2][1]) / s;
        q.z = 0.25 * s;
    }
    return qnorm(q);
}
// Passive DCM for a rotation by vector phi (axis * angle): C = I cos a + (1-cos a) e e^T - sin a [e x]
inline M3 rotp(V3 phi) {
    const double a = norm(phi);
    M3 C;
    if (a < 1e-15) return C;
    const V3 e = (1.0 / a) * phi;
    const double c = std::cos(a), s = std::sin(a), k = 1 - c;
    C.m[0][0] = c + k * e.x * e.x;       C.m[0][1] = k * e.x * e.y + s * e.z; C.m[0][2] = k * e.x * e.z - s * e.y;
    C.m[1][0] = k * e.y * e.x - s * e.z; C.m[1][1] = c + k * e.y * e.y;       C.m[1][2] = k * e.y * e.z + s * e.x;
    C.m[2][0] = k * e.z * e.x + s * e.y; C.m[2][1] = k * e.z * e.y - s * e.x; C.m[2][2] = c + k * e.z * e.z;
    return C;
}
// Propagate C_BN with body rate w over dt (C_dot = -[w x] C)
inline M3 dcmprop(const M3& C, V3 w, double dt) { return rotp(dt * w) * C; }
// Small-angle rotation (rad, body axes) taking C_est to C_meas: C_meas ~ rotp(theta) C_est
inline V3 dcmerr(const M3& meas, const M3& est) {
    const M3 E = meas * transpose(est);
    return {0.5 * (E.m[1][2] - E.m[2][1]), 0.5 * (E.m[2][0] - E.m[0][2]), 0.5 * (E.m[0][1] - E.m[1][0])};
}
// Re-orthonormalise a DCM (via quaternion round trip)
inline M3 ortho(const M3& C) { return q2dcm(dcm2q(C)); }
// MRP of attitude error from DCM_BR
inline V3 dcm2mrp(const M3& C) {
    Q q = dcm2q(C);
    const double d = 1 + q.w;
    return {q.x / d, q.y / d, q.z / d};
}

constexpr double PI = 3.14159265358979323846;
constexpr double D2R = PI / 180.0;

// GMST (rad) from Unix UTC seconds (UT1 ~ UTC), IAU 1982 linear term
inline double gmst(double unix_s) {
    const double d = unix_s / 86400.0 + 2440587.5 - 2451545.0;
    double g = std::fmod(280.46061837 + 360.98564736629 * d, 360.0);
    if (g < 0) g += 360.0;
    return g * D2R;
}
// IAU 1976 precession: J2000 mean -> mean of date (P), for Unix UTC seconds
inline M3 precession(double unix_s) {
    const double T = (unix_s / 86400.0 + 2440587.5 - 2451545.0) / 36525.0;
    const double as = D2R / 3600.0;
    const double zeta = (2306.2181 * T + 0.30188 * T * T) * as;
    const double z = (2306.2181 * T + 1.09468 * T * T) * as;
    const double theta = (2004.3109 * T - 0.42665 * T * T) * as;
    return rotz(-z) * roty(theta) * rotz(-zeta);
}
// Earth-fixed -> J2000 (no nutation / polar motion): r_N = P^T Rz(-gmst) r_P
inline M3 ecef2eci(double unix_s) { return transpose(precession(unix_s)) * transpose(rotz(gmst(unix_s))); }

}  // namespace Fsw
#endif
