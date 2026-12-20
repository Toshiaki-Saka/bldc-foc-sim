// =============================================================================
//  ipmsm_model.cpp  —  salient motor model (plant) — implementation
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim (shared by models 06 and 07)
//  Voltage equations (incremental form) integrated with the midpoint method.
//
//  License : Apache-2.0 (see LICENSE at repo root)
// =============================================================================

#include "ipmsm_model.hpp"
#include <cmath>
#include "frame.hpp"

// For id > 0 the stator field adds to the magnet and the iron saturates:
//   lambda_d = psi + Ls*id + (Ld - Ls)*I0*tanh(id/I0),  Ls = ld_sat*Ld.
// The slope at id = 0 is Ld on both sides, so the curve is smooth.
Eigen::Vector2d IpmsmModel::flux() const {
    const double ls      = p_.ld_sat * p_.ld;
    const double ld_part = i_(0) > 0.0
                               ? ls * i_(0) + (p_.ld - ls) * p_.i_sat * std::tanh(i_(0) / p_.i_sat)
                               : p_.ld * i_(0);
    return {p_.psi + ld_part, p_.lq * i_(1)};
}

double IpmsmModel::ld_incremental() const {
    if (i_(0) <= 0.0)
        return p_.ld;
    const double t = std::tanh(i_(0) / p_.i_sat);
    return p_.ld * (p_.ld_sat + (1.0 - p_.ld_sat) * (1.0 - t * t));
}

double IpmsmModel::torque() const {
    const Eigen::Vector2d f = flux();
    return 1.5 * p_.pole_pairs * (f(0) * i_(1) - f(1) * i_(0));
}

Eigen::Vector3d IpmsmModel::phase_current() const {
    return frame::to_uvw(i_, theta_);
}

void IpmsmModel::step(const Eigen::Vector3d& v_uvw, double load_torque) {
    struct Rate {
        Eigen::Vector2d di;
        double          domega;
        double          dtheta;
    };
    const auto rate = [&](const IpmsmModel& m) -> Rate {
        const Eigen::Vector2d v  = frame::to_dq(v_uvw, m.theta_);
        const Eigen::Vector2d f  = m.flux();
        const double          we = p_.pole_pairs * m.omega_;
        return {{(v(0) - p_.r * m.i_(0) + we * f(1)) / m.ld_incremental(),
                 (v(1) - p_.r * m.i_(1) - we * f(0)) / p_.lq},
                (m.torque() - load_torque - p_.b * m.omega_) / p_.j,
                we};
    };

    const double h = kDt / kPlantSubstep;
    for (int n = 0; n < kPlantSubstep; ++n) {
        const Rate r1  = rate(*this);
        IpmsmModel mid = *this;
        mid.i_ += 0.5 * h * r1.di;
        mid.omega_ += 0.5 * h * r1.domega;
        mid.theta_ += 0.5 * h * r1.dtheta;
        const Rate r2 = rate(mid);
        i_ += h * r2.di;
        omega_ += h * r2.domega;
        theta_ = frame::wrap(theta_ + h * r2.dtheta);
    }
}
