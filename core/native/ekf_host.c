// Fixed-step host for the Rumoca c-ode export of PhoneMotionEKF.
// Rumoca emits only the right-hand side; this file owns integration (RK4),
// the parameter vector and the output table. It is built twice: to
// WebAssembly for browsers (one linear memory, so Safari can load it) and
// natively for tests and the iOS app.
#include "PhoneMotionEKF_ode.h"

#define Y_LEN RUMOCA_PHONEMOTIONEKF_Y_LEN
#define P_LEN RUMOCA_PHONEMOTIONEKF_P_LEN
#define X_LEN RUMOCA_PHONEMOTIONEKF_DERIVATIVE_LEN

#ifdef __wasm__
#define EXPORT(name) __attribute__((export_name(name)))
#else
#define EXPORT(name)
#endif

static double y[Y_LEN], p[P_LEN], y0_[Y_LEN], k[4][X_LEN];
static double out[32];
static double max_step = 0.005;  // 200 Hz internal prediction rate
static double time_s = 0.0;
static int ready = 0;

// Output table: name, width. Slots are resolved once, by name, so the host
// never hard-codes the compiled layout.
static const char *const OUT_NAMES[] = {
    "position", "velocity", "quaternion", "gyroBias", "attitudeStd",
    "stationarity", "gravityWeight", "filteredAccel", "heightStd", "headingInnovation", "headingStd", "tiltStd"};
static const char *const OUT_FALLBACK[] = {"p", "v", "qn", "bg", 0, 0, 0, "f", 0, 0, 0, 0};
static const int OUT_WIDTH[] = {3, 3, 4, 3, 3, 1, 1, 3, 1, 1, 1, 1};
#define OUT_GROUPS 12
static int out_slot[OUT_GROUPS];
static int accel_slot, gyro_slot;

EXPORT("ekf_output_count") int ekf_output_count(void) { return 25; }
EXPORT("ekf_outputs") double *ekf_outputs(void) { return out; }
EXPORT("ekf_params") double *ekf_params(void) { return p; }
EXPORT("ekf_param_count") int ekf_param_count(void) { return P_LEN; }
EXPORT("ekf_time") double ekf_time(void) { return time_s; }

/* Base slot of a named parameter or input in the parameter vector, or -1.
 * Names are passed as a NUL-terminated string in linear memory. */
static char name_buffer[64];
EXPORT("ekf_name_buffer") char *ekf_name_buffer(void) { return name_buffer; }
EXPORT("ekf_param_slot") int ekf_param_slot(void) { return PhoneMotionEKF_p_slot(name_buffer); }

static void read_outputs(void) {
    int at = 0;
    for (int g = 0; g < OUT_GROUPS; ++g)
        for (int i = 0; i < OUT_WIDTH[g]; ++i)
            out[at++] = out_slot[g] < 0 ? 0.0 / 0.0 : y[out_slot[g] + i];
}

/* Restore default parameters. Call before setting any parameter. Returns 0. */
EXPORT("ekf_defaults") int ekf_defaults(void) {
    for (int i = 0; i < P_LEN; ++i) p[i] = PhoneMotionEKF_default_p[i];
    accel_slot = PhoneMotionEKF_p_slot("accel");
    gyro_slot = PhoneMotionEKF_p_slot("gyro");
    p[accel_slot] = 0.0; p[accel_slot + 1] = 0.0; p[accel_slot + 2] = p[0];
    p[gyro_slot] = p[gyro_slot + 1] = p[gyro_slot + 2] = 0.0;
    for (int g = 0; g < OUT_GROUPS; ++g) {
        out_slot[g] = PhoneMotionEKF_y_slot(OUT_NAMES[g]);
        if (out_slot[g] < 0 && OUT_FALLBACK[g]) out_slot[g] = PhoneMotionEKF_y_slot(OUT_FALLBACK[g]);
    }
    return 0;
}

/* Start values from the current parameters (initialRoll, initialPitch, ...). */
EXPORT("ekf_reset") int ekf_reset(void) {
    for (int i = 0; i < Y_LEN; ++i) y[i] = 0.0;
    int status = PhoneMotionEKF_init_params(p);
    if (!status) status = PhoneMotionEKF_init_state(p, y);
    if (!status) status = PhoneMotionEKF_refresh_algebraics(0.0, y, p);
    time_s = 0.0; ready = !status;
    read_outputs();
    return status;
}

EXPORT("ekf_set_max_step") void ekf_set_max_step(double seconds) {
    if (seconds > 1e-5 && seconds <= 0.05) max_step = seconds;
}

static int rk4(double h) {
    int status = 0;
    for (int i = 0; i < Y_LEN; ++i) y0_[i] = y[i];
    status |= PhoneMotionEKF_derivative_rhs(time_s, y0_, p, k[0]);
    for (int i = 0; i < X_LEN; ++i) y[i] = y0_[i] + 0.5 * h * k[0][i];
    status |= PhoneMotionEKF_derivative_rhs(time_s + 0.5 * h, y, p, k[1]);
    for (int i = 0; i < X_LEN; ++i) y[i] = y0_[i] + 0.5 * h * k[1][i];
    status |= PhoneMotionEKF_derivative_rhs(time_s + 0.5 * h, y, p, k[2]);
    for (int i = 0; i < X_LEN; ++i) y[i] = y0_[i] + h * k[2][i];
    status |= PhoneMotionEKF_derivative_rhs(time_s + h, y, p, k[3]);
    if (status) { for (int i = 0; i < Y_LEN; ++i) y[i] = y0_[i]; return status; }
    for (int i = 0; i < X_LEN; ++i)
        y[i] = y0_[i] + h / 6.0 * (k[0][i] + 2.0 * k[1][i] + 2.0 * k[2][i] + k[3][i]);
    time_s += h;
    return 0;
}

/* Hold one IMU sample (body specific force m/s^2, rate rad/s) for dt seconds,
 * integrating in equal substeps no longer than max_step. Returns the number
 * of substeps taken, or a negative value on failure. */
EXPORT("ekf_step") int ekf_step(double ax, double ay, double az,
                                double gx, double gy, double gz, double dt) {
    if (!ready || !(dt > 0.0) || dt > 1.0) return -1;
    p[accel_slot] = ax; p[accel_slot + 1] = ay; p[accel_slot + 2] = az;
    p[gyro_slot] = gx; p[gyro_slot + 1] = gy; p[gyro_slot + 2] = gz;
    int n = (int)(dt / max_step);
    if (n * max_step < dt - 1e-12) ++n;
    if (n < 1) n = 1;
    const double h = dt / n;
    for (int i = 0; i < n; ++i)
        if (rk4(h)) return -2;
    if (PhoneMotionEKF_refresh_algebraics(time_s, y, p)) return -3;
    read_outputs();
    return n;
}
