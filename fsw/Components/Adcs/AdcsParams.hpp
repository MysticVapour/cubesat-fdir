// Hardware and estimator constants shared by the ADCS source files (device ICD values and nominal knowledge).
#ifndef COMPONENTS_ADCS_PARAMS_HPP
#define COMPONENTS_ADCS_PARAMS_HPP
#include "Components/Common/Vec.hpp"
namespace Components {
namespace AdcsP {
using namespace Fsw;
constexpr double DT = 0.1;                        // 10 Hz
constexpr double GYRO_LSB = 0.005 * D2R;          // rad/s per count (device ICD)
constexpr double MAG_LSB = 13e-9;                 // T per count
constexpr double RW_RPM_LSB = 1.0;
constexpr double RW_JS = 0.015 / (6000.0 * 2 * PI / 60.0);  // kg m^2, from max momentum / max speed
constexpr double RW_UMAX = 0.004;
constexpr double RW_FC = 5.0e-5, RW_FV = 1.0e-7;   // bearing friction, N m and N m s/rad (nominal, device ICD)
constexpr double RW_FC_W = 0.5;                   // rad/s: dry friction is blended in over this speed
constexpr double RW_NULL_K = 0.02;                 // 1/s: damping of the wheel mode that puts no torque on the body
constexpr double RW_FC_U = 5.0e-6;                // N m: and, at rest, over this commanded torque
constexpr double MTQ_MAX = 0.2;
constexpr double MU = 3.986004418e14;
constexpr double W_EARTH = 7.2921150e-5;
// pyramid wheel axes (body), columns of G
const V3 G[4] = {{0.5773502691896258, 0.5773502691896258, 0.5773502691896258},
                 {-0.5773502691896258, 0.5773502691896258, 0.5773502691896258},
                 {-0.5773502691896258, -0.5773502691896258, 0.5773502691896258},
                 {0.5773502691896258, -0.5773502691896258, 0.5773502691896258}};
// star tracker mounting (C_SB rows): boresight -z_B
const M3 C_SB = rows({-1, 0, 0}, {0, 1, 0}, {0, 0, -1});
// CSS head normals: +x -x +y -y +z -z
const V3 CSS_N[6] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
const double INERTIA[3] = {0.121, 0.185, 0.0827};   // nominal knowledge (kg m^2)
// estimator gains (per star tracker update at 5 Hz)
constexpr double KQ = 0.1, KB = 0.00025, ST_DT = 0.2;   // bias time constant ~ 13 min (overdamped)
constexpr double ST_SIGMA_DEG = 0.003;
constexpr double UNC_GROWTH_DEG_S = 2.0 / 3600.0;    // assumed post-calibration bias uncertainty
constexpr double UNC_INVALID_DEG = 5.0;
constexpr double INT_TAU_MAX = 3.0e-4;            // N m, anti-windup clamp

}  // namespace AdcsP
}  // namespace Components
#endif
