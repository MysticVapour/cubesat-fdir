// On-board environment models used as analytic redundancy: geomagnetic field (truncated WMM),
// Sun direction (low-precision almanac, ~0.01 deg) and a cylindrical Earth shadow.
#ifndef COMPONENTS_COMMON_GEO_HPP
#define COMPONENTS_COMMON_GEO_HPP
#include "Components/Common/Vec.hpp"
#include "Components/Common/WmmCoef.hpp"
namespace Fsw {

// Field (T) in Earth-fixed axes at Earth-fixed position r (m), Unix time t (s).
inline V3 wmmEcef(V3 r, double unix_s) {
    constexpr double A = 6371200.0;
    const double dt = 1970.0 + unix_s / (365.25 * 86400.0) - WMM_EPOCH;
    const double R = norm(r), rho = std::fmax(std::sqrt(r.x * r.x + r.y * r.y), 1.0);
    const double ct = r.z / R, st = rho / R, cp = r.x / rho, sp = r.y / rho;
    double P[WMM_N + 1][WMM_N + 1] = {{0}}, dP[WMM_N + 1][WMM_N + 1] = {{0}};   // Schmidt; dP = d/dtheta
    double cm[WMM_N + 1], sm[WMM_N + 1];
    P[0][0] = 1.0;
    cm[0] = 1; sm[0] = 0;
    for (int m = 1; m <= WMM_N; m++) {
        cm[m] = cm[m - 1] * cp - sm[m - 1] * sp;
        sm[m] = sm[m - 1] * cp + cm[m - 1] * sp;
    }
    for (int n = 1; n <= WMM_N; n++) {
        for (int m = 0; m <= n; m++) {
            if (n == m) {
                const double k = (n == 1) ? 1.0 : std::sqrt((2.0 * n - 1) / (2.0 * n));
                P[n][n] = k * st * P[n - 1][n - 1];
                dP[n][n] = k * (st * dP[n - 1][n - 1] + ct * P[n - 1][n - 1]);
            } else {
                const double d = std::sqrt(static_cast<double>(n * n - m * m));
                const double a = (2.0 * n - 1) / d;
                const double b = (n >= 2 && m <= n - 2) ? std::sqrt(static_cast<double>((n - 1) * (n - 1) - m * m)) / d : 0.0;
                P[n][m] = a * ct * P[n - 1][m] - (b != 0.0 ? b * P[n - 2][m] : 0.0);
                dP[n][m] = a * (ct * dP[n - 1][m] - st * P[n - 1][m]) - (b != 0.0 ? b * dP[n - 2][m] : 0.0);
            }
        }
    }
    double br = 0, bt = 0, bp = 0;
    double pw[WMM_N + 1];
    pw[0] = (A / R) * (A / R);
    for (int n = 1; n <= WMM_N; n++) pw[n] = pw[n - 1] * (A / R);
    for (const WmmRow& c : WMM) {
        const double g = c.g + dt * c.gd, h = c.h + dt * c.hd;
        const double q = g * cm[c.m] + h * sm[c.m];
        br += (c.n + 1) * pw[c.n] * q * P[c.n][c.m];
        bt -= pw[c.n] * q * dP[c.n][c.m];
        bp -= pw[c.n] * c.m * (-g * sm[c.m] + h * cm[c.m]) * P[c.n][c.m] / std::fmax(st, 1e-6);
    }
    const V3 er(st * cp, st * sp, ct), et(ct * cp, ct * sp, -st), ep(-sp, cp, 0);
    return 1e-9 * (br * er + bt * et + bp * ep);
}

// Unit vector to the Sun in J2000-like axes (mean ecliptic longitude of date reduced by precession).
inline V3 sunEci(double unix_s) {
    const double d = unix_s / 86400.0 + 2440587.5 - 2451545.0;
    const double g = std::fmod(357.529 + 0.98560028 * d, 360.0) * D2R;
    const double q = std::fmod(280.459 + 0.98564736 * d, 360.0);
    const double L = (q + 1.915 * std::sin(g) + 0.020 * std::sin(2 * g)) * D2R;
    const double e = (23.439 - 3.6e-7 * d) * D2R;
    return transpose(precession(unix_s)) * V3(std::cos(L), std::cos(e) * std::sin(L), std::sin(e) * std::sin(L));
}

// Cylindrical shadow with a safety margin: +1 clearly sunlit, -1 clearly eclipsed, 0 near the boundary.
inline int sunlit(V3 rN, V3 sN) {
    constexpr double RE = 6378137.0, MARGIN = 60000.0;
    const double s = dot(rN, sN);
    if (s > 0) return 1;
    const double perp = norm(rN - s * sN);
    return perp > RE + MARGIN ? 1 : (perp < RE - MARGIN ? -1 : 0);
}
}  // namespace Fsw
#endif
