#ifndef ALGO_KF_H
#define ALGO_KF_H

#include <stdbool.h>

/**
 * One-axis constant-velocity Kalman filter. The state is position and velocity, and both are
 * measured directly (for example by GPS). Use one instance per axis.
 */
typedef struct {
    double p, v;
    double Ppp, Ppv, Pvv; /**< Represents the 2x2 matrix of covariance, Ppv == Pvp */
} KF1D_t;

/** Starts the filter from a single measurement. Variances are sigma^2 (position in p units, velocity in p units per s). */
void algoKF1D_init(KF1D_t *kf, double p, double v, double p_var, double v_var);

/** Moves the state forward by dt seconds. accel_var is the variance of the unmodeled acceleration, sigma_a^2. */
void algoKF1D_predict(KF1D_t *kf, double dt, double accel_var);

/** Squared normalized innovation of a measurement against the current state, used to reject outliers. */
double algoKF1D_mahalanobis2(const KF1D_t *kf, double z_p, double z_v, double p_var, double v_var);

/** Corrects the state with a position and velocity measurement. */
void algoKF1D_update(KF1D_t *kf, double z_p, double z_v, double p_var, double v_var);

#endif