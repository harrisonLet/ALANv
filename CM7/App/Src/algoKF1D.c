/////////////////////////////////////////////////////////////////////////////////////////
// One-axis constant-velocity Kalman filter, state x = [p, v], measurement z = [p, v] (H = I)
/////////////////////////////////////////////////////////////////////////////////////////

#include "algoKF1D.h"

#include <math.h>

/////////////////////////////////////////////////////////////////////////////////////////

#define KF_MIN_DET 1e-12

/////////////////////////////////////////////////////////////////////////////////////////

void algoKF1D_init(KF1D_t *kf, double p, double v, double p_var, double v_var) {
    kf->p = p;
    kf->v = v;
    kf->Ppp = p_var;
    kf->Ppv = 0.0;
    kf->Pvv = v_var;
}

void algoKF1D_predict(KF1D_t *kf, double dt, double accel_var) {
    double dt2 = dt * dt;

    kf->p += kf->v * dt;

    // P = F P F^T + Q, with F = [[1, dt], [0, 1]] and Q from white acceleration noise.
    // Ppp must be updated before Ppv because it uses the old Ppv.
    kf->Ppp += 2.0 * dt * kf->Ppv + dt2 * kf->Pvv + accel_var * dt2 * dt2 / 4.0;
    kf->Ppv += dt * kf->Pvv + accel_var * dt2 * dt / 2.0;
    kf->Pvv += accel_var * dt2;
}

double algoKF1D_mahalanobis2(const KF1D_t *kf, double z_p, double z_v, double p_var, double v_var) {
    double yp = z_p - kf->p;
    double yv = z_v - kf->v;

    // S = P + R
    double Spp = kf->Ppp + p_var;
    double Spv = kf->Ppv;
    double Svv = kf->Pvv + v_var;
    double det = Spp * Svv - Spv * Spv;
    if (det < KF_MIN_DET) { return INFINITY; }

    // y^T S^-1 y
    return (Svv * yp * yp - 2.0 * Spv * yp * yv + Spp * yv * yv) / det;
}

void algoKF1D_update(KF1D_t *kf, double z_p, double z_v, double p_var, double v_var) {
    double yp = z_p - kf->p;
    double yv = z_v - kf->v;

    // S = P + R, and its inverse
    double Spp = kf->Ppp + p_var;
    double Spv = kf->Ppv;
    double Svv = kf->Pvv + v_var;
    double det = Spp * Svv - Spv * Spv;
    if (det < KF_MIN_DET) { return; }
    double Ipp =  Svv / det;
    double Ipv = -Spv / det;
    double Ivv =  Spp / det;

    // K = P S^-1
    double Kpp = kf->Ppp * Ipp + kf->Ppv * Ipv;
    double Kpv = kf->Ppp * Ipv + kf->Ppv * Ivv;
    double Kvp = kf->Ppv * Ipp + kf->Pvv * Ipv;
    double Kvv = kf->Ppv * Ipv + kf->Pvv * Ivv;

    kf->p += Kpp * yp + Kpv * yv;
    kf->v += Kvp * yp + Kvv * yv;

    // P = (I - K) P
    double Ppp = (1.0 - Kpp) * kf->Ppp - Kpv * kf->Ppv;
    double Ppv = (1.0 - Kpp) * kf->Ppv - Kpv * kf->Pvv;
    double Pvp = -Kvp * kf->Ppp + (1.0 - Kvv) * kf->Ppv;
    double Pvv = -Kvp * kf->Ppv + (1.0 - Kvv) * kf->Pvv;

    kf->Ppp = Ppp;
    kf->Ppv = 0.5 * (Ppv + Pvp); // keep the matrix symmetric against rounding drift
    kf->Pvv = Pvv;
}
