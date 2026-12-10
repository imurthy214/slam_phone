#ifndef RUMOCA_PHONEMOTIONEKF_ODE_H
#define RUMOCA_PHONEMOTIONEKF_ODE_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    RUMOCA_PHONEMOTIONEKF_Y_LEN = 275,
    RUMOCA_PHONEMOTIONEKF_P_LEN = 45,
    RUMOCA_PHONEMOTIONEKF_DERIVATIVE_LEN = 116
};
/* Default value of every compiled parameter slot (P layout). NaN marks a slot
 * the host must supply (an input) or that init_params computes. */
extern const double PhoneMotionEKF_default_p[RUMOCA_PHONEMOTIONEKF_P_LEN];

/* Compute the parameters defined by other parameters (e.g. a weight matrix
 * built from scalar parameters) in place, from the base parameters already in
 * p (length P_LEN). Call after changing any parameter, before derivative_rhs.
 * Returns 0 on success. */
int PhoneMotionEKF_init_params(double *p);

/* Write the start values that are computed from parameters (e.g. trainable
 * weights carried as states) into the state slots of y (length Y_LEN); other
 * slots are left as given. Call after init_params. Returns 0 on success. */
int PhoneMotionEKF_init_state(const double *p, double *y);

/* Returns 0 on success. On failure, out is left unchanged. */
int PhoneMotionEKF_derivative_rhs(
    double time,
    const double *y,
    const double *p,
    double *out);

/* Assign every algebraic slot of y (length Y_LEN) from its state slots, time,
 * and p with the exact assignments derivative_rhs applies to its private copy.
 * Call it to read algebraic variables and outputs; integration does not need
 * it. Returns 0 on success. */
int PhoneMotionEKF_refresh_algebraics(double time, double *y, const double *p);

/* Base slot of the named variable in y (y_slot) or of the named parameter or
 * input in p (p_slot). An array variable occupies consecutive row-major slots
 * from its base. Returns -1 for an unknown name. */
int PhoneMotionEKF_y_slot(const char *name);
int PhoneMotionEKF_p_slot(const char *name);

#ifdef __cplusplus
}
#endif

#endif
