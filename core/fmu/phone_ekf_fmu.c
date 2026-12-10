/* FMI 2.0 Co-Simulation wrapper for the Rumoca c-ode export of
 * PhoneMotionEKF. Like core/native/ekf_host.c it owns integration (fixed-step
 * RK4, at most maxStep per substep) and holds the inputs over each step, but
 * every instance keeps its own state, so a master can run several. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "PhoneMotionEKF_ode.h"
#include "fmi2.h"
#include "variables.h"
#include "fmu_guid.h"  /* PHONE_EKF_GUID, written by scripts/build_fmu.py */

#define Y_LEN RUMOCA_PHONEMOTIONEKF_Y_LEN
#define P_LEN RUMOCA_PHONEMOTIONEKF_P_LEN
#define X_LEN RUMOCA_PHONEMOTIONEKF_DERIVATIVE_LEN

enum { INSTANTIATED, INITIALIZING, STEPPING, TERMINATED };

typedef struct {
    double y[Y_LEN], p[P_LEN], y0[Y_LEN], k[4][X_LEN];
    double time, max_step;
    int state, slot[FMU_VARIABLE_COUNT], fresh;
    fmi2CallbackFunctions cb;
    char name[64];
} Ekf;

static void log_error(Ekf *e, const char *message) {
    if (e && e->cb.logger) e->cb.logger(e->cb.componentEnvironment, e->name, fmi2Error, "error", "%s", message);
}

/* Output names in the export may be the protected state names. */
static int output_slot(const char *base) {
    static const char *const alias[][2] = {{"position", "p"}, {"velocity", "v"}, {"quaternion", "qn"},
                                           {"gyroBias", "bg"}, {"filteredAccel", "f"}};
    int slot = PhoneMotionEKF_y_slot(base);
    for (size_t i = 0; slot < 0 && i < sizeof alias / sizeof alias[0]; ++i)
        if (!strcmp(base, alias[i][0])) slot = PhoneMotionEKF_y_slot(alias[i][1]);
    return slot;
}

static int resolve(Ekf *e) {
    for (size_t i = 0; i < FMU_VARIABLE_COUNT; ++i) {
        const FmuVariable *v = &FMU_VARIABLES[i];
        int base = v->kind == FMU_OUTPUT ? output_slot(v->base)
                 : v->kind == FMU_HOST_PARAMETER ? 0 : PhoneMotionEKF_p_slot(v->base);
        if (base < 0) return -1;
        e->slot[i] = base + (v->index < 0 ? 0 : v->index);
    }
    return 0;
}

static void defaults(Ekf *e) {
    for (int i = 0; i < P_LEN; ++i) e->p[i] = PhoneMotionEKF_default_p[i];
    const double gravity = e->p[PhoneMotionEKF_p_slot("gravity")];
    const int accel = PhoneMotionEKF_p_slot("accel"), gyro = PhoneMotionEKF_p_slot("gyro"), mag = PhoneMotionEKF_p_slot("mag");
    for (int i = 0; i < 3; ++i) { e->p[accel + i] = 0.0; e->p[gyro + i] = 0.0; e->p[mag + i] = 0.0; }
    e->p[accel + 2] = gravity;
    e->p[PhoneMotionEKF_p_slot("magWeight")] = 0.0;
    e->p[PhoneMotionEKF_p_slot("baroHeight")] = 0.0;
    e->p[PhoneMotionEKF_p_slot("baroWeight")] = 0.0;
    e->max_step = FMU_DEFAULT_MAX_STEP;
    e->time = 0.0;
}

/* Start values from the current parameters; also used to read outputs while
 * a master is still initializing. */
static int initialize(Ekf *e) {
    double p[P_LEN];
    memcpy(p, e->p, sizeof p);
    for (int i = 0; i < Y_LEN; ++i) e->y[i] = 0.0;
    int status = PhoneMotionEKF_init_params(p);
    if (!status) status = PhoneMotionEKF_init_state(p, e->y);
    if (!status) status = PhoneMotionEKF_refresh_algebraics(e->time, e->y, p);
    if (!status) memcpy(e->p, p, sizeof p);
    e->fresh = !status;
    return status;
}

static int rk4(Ekf *e, double h) {
    int status = 0;
    memcpy(e->y0, e->y, sizeof e->y);
    status |= PhoneMotionEKF_derivative_rhs(e->time, e->y0, e->p, e->k[0]);
    for (int i = 0; i < X_LEN; ++i) e->y[i] = e->y0[i] + 0.5 * h * e->k[0][i];
    status |= PhoneMotionEKF_derivative_rhs(e->time + 0.5 * h, e->y, e->p, e->k[1]);
    for (int i = 0; i < X_LEN; ++i) e->y[i] = e->y0[i] + 0.5 * h * e->k[1][i];
    status |= PhoneMotionEKF_derivative_rhs(e->time + 0.5 * h, e->y, e->p, e->k[2]);
    for (int i = 0; i < X_LEN; ++i) e->y[i] = e->y0[i] + h * e->k[2][i];
    status |= PhoneMotionEKF_derivative_rhs(e->time + h, e->y, e->p, e->k[3]);
    if (status) { memcpy(e->y, e->y0, sizeof e->y); return status; }
    for (int i = 0; i < X_LEN; ++i)
        e->y[i] = e->y0[i] + h / 6.0 * (e->k[0][i] + 2.0 * e->k[1][i] + 2.0 * e->k[2][i] + e->k[3][i]);
    e->time += h;
    return 0;
}

/* ---- Instance lifecycle --------------------------------------------------- */

FMI2_EXPORT const char *fmi2GetTypesPlatform(void) { return "default"; }
FMI2_EXPORT const char *fmi2GetVersion(void) { return "2.0"; }
FMI2_EXPORT fmi2Status fmi2SetDebugLogging(fmi2Component c, fmi2Boolean on, size_t n, const fmi2String cat[]) {
    (void)c; (void)on; (void)n; (void)cat; return fmi2OK;
}

FMI2_EXPORT fmi2Component fmi2Instantiate(fmi2String name, fmi2Type type, fmi2String guid, fmi2String location,
                                          const fmi2CallbackFunctions *cb, fmi2Boolean visible, fmi2Boolean logging) {
    (void)location; (void)visible; (void)logging;
    if (type != fmi2CoSimulation || !cb || !cb->allocateMemory || !cb->freeMemory) return NULL;
    if (guid && strcmp(guid, PHONE_EKF_GUID)) {
        if (cb->logger) cb->logger(cb->componentEnvironment, name, fmi2Error, "error", "GUID does not match this FMU");
        return NULL;
    }
    Ekf *e = (Ekf *)cb->allocateMemory(1, sizeof(Ekf));
    if (!e) return NULL;
    memcpy((void *)&e->cb, cb, sizeof *cb);
    snprintf(e->name, sizeof e->name, "%s", name ? name : "PhoneMotionEKF");
    if (resolve(e)) { log_error(e, "A variable is missing from the compiled model"); cb->freeMemory(e); return NULL; }
    defaults(e);
    e->state = INSTANTIATED;
    return e;
}

FMI2_EXPORT void fmi2FreeInstance(fmi2Component c) {
    Ekf *e = (Ekf *)c;
    if (e) e->cb.freeMemory(e);
}

FMI2_EXPORT fmi2Status fmi2SetupExperiment(fmi2Component c, fmi2Boolean tolDefined, fmi2Real tol, fmi2Real start,
                                           fmi2Boolean stopDefined, fmi2Real stop) {
    (void)tolDefined; (void)tol; (void)stopDefined; (void)stop;
    Ekf *e = (Ekf *)c;
    if (!e || e->state != INSTANTIATED) return fmi2Error;
    e->time = start;
    return fmi2OK;
}

FMI2_EXPORT fmi2Status fmi2EnterInitializationMode(fmi2Component c) {
    Ekf *e = (Ekf *)c;
    if (!e || e->state != INSTANTIATED) return fmi2Error;
    e->state = INITIALIZING;
    return fmi2OK;
}

FMI2_EXPORT fmi2Status fmi2ExitInitializationMode(fmi2Component c) {
    Ekf *e = (Ekf *)c;
    if (!e || e->state != INITIALIZING) return fmi2Error;
    if (initialize(e)) { log_error(e, "Initialization failed"); return fmi2Error; }
    e->state = STEPPING;
    return fmi2OK;
}

FMI2_EXPORT fmi2Status fmi2Terminate(fmi2Component c) {
    Ekf *e = (Ekf *)c;
    if (!e) return fmi2Error;
    e->state = TERMINATED;
    return fmi2OK;
}

FMI2_EXPORT fmi2Status fmi2Reset(fmi2Component c) {
    Ekf *e = (Ekf *)c;
    if (!e) return fmi2Error;
    defaults(e);
    e->fresh = 0;
    e->state = INSTANTIATED;
    return fmi2OK;
}

/* ---- Variable access ------------------------------------------------------ */

FMI2_EXPORT fmi2Status fmi2GetReal(fmi2Component c, const fmi2ValueReference vr[], size_t n, fmi2Real value[]) {
    Ekf *e = (Ekf *)c;
    if (!e) return fmi2Error;
    if (!e->fresh && e->state != STEPPING && initialize(e)) return fmi2Error;
    for (size_t i = 0; i < n; ++i) {
        if (vr[i] >= FMU_VARIABLE_COUNT) return fmi2Error;
        const FmuVariable *v = &FMU_VARIABLES[vr[i]];
        value[i] = v->kind == FMU_OUTPUT ? e->y[e->slot[vr[i]]]
                 : v->kind == FMU_HOST_PARAMETER ? e->max_step : e->p[e->slot[vr[i]]];
    }
    return fmi2OK;
}

FMI2_EXPORT fmi2Status fmi2SetReal(fmi2Component c, const fmi2ValueReference vr[], size_t n, const fmi2Real value[]) {
    Ekf *e = (Ekf *)c;
    if (!e || e->state == TERMINATED) return fmi2Error;
    for (size_t i = 0; i < n; ++i) {
        if (vr[i] >= FMU_VARIABLE_COUNT) return fmi2Error;
        const FmuVariable *v = &FMU_VARIABLES[vr[i]];
        if (v->kind == FMU_OUTPUT) { log_error(e, "Outputs cannot be set"); return fmi2Error; }
        if (v->kind != FMU_INPUT && e->state == STEPPING) { log_error(e, "Parameters are fixed after initialization"); return fmi2Error; }
        if (!isfinite(value[i])) { log_error(e, "Values must be finite"); return fmi2Error; }
        if (v->kind == FMU_HOST_PARAMETER) {
            if (!(value[i] > 1e-5 && value[i] <= 0.05)) { log_error(e, "maxStep must be between 1e-5 and 0.05 s"); return fmi2Error; }
            e->max_step = value[i];
        } else {
            e->p[e->slot[vr[i]]] = value[i];
        }
        if (e->state != STEPPING) e->fresh = 0;
    }
    return fmi2OK;
}

#define NO_VARIABLES(T, getter, setter)                                                                         \
    FMI2_EXPORT fmi2Status getter(fmi2Component c, const fmi2ValueReference vr[], size_t n, T value[]) {      \
        (void)c; (void)vr; (void)value; return n ? fmi2Error : fmi2OK;                                         \
    }                                                                                                          \
    FMI2_EXPORT fmi2Status setter(fmi2Component c, const fmi2ValueReference vr[], size_t n, const T value[]) { \
        (void)c; (void)vr; (void)value; return n ? fmi2Error : fmi2OK;                                         \
    }
NO_VARIABLES(fmi2Integer, fmi2GetInteger, fmi2SetInteger)
NO_VARIABLES(fmi2Boolean, fmi2GetBoolean, fmi2SetBoolean)
NO_VARIABLES(fmi2String, fmi2GetString, fmi2SetString)

/* ---- Unsupported optional features (declared false in the XML) ------------ */

FMI2_EXPORT fmi2Status fmi2GetFMUstate(fmi2Component c, fmi2FMUstate *s) { (void)c; (void)s; return fmi2Error; }
FMI2_EXPORT fmi2Status fmi2SetFMUstate(fmi2Component c, fmi2FMUstate s) { (void)c; (void)s; return fmi2Error; }
FMI2_EXPORT fmi2Status fmi2FreeFMUstate(fmi2Component c, fmi2FMUstate *s) { (void)c; (void)s; return fmi2Error; }
FMI2_EXPORT fmi2Status fmi2SerializedFMUstateSize(fmi2Component c, fmi2FMUstate s, size_t *n) { (void)c; (void)s; (void)n; return fmi2Error; }
FMI2_EXPORT fmi2Status fmi2SerializeFMUstate(fmi2Component c, fmi2FMUstate s, fmi2Byte b[], size_t n) { (void)c; (void)s; (void)b; (void)n; return fmi2Error; }
FMI2_EXPORT fmi2Status fmi2DeSerializeFMUstate(fmi2Component c, const fmi2Byte b[], size_t n, fmi2FMUstate *s) { (void)c; (void)b; (void)n; (void)s; return fmi2Error; }
FMI2_EXPORT fmi2Status fmi2GetDirectionalDerivative(fmi2Component c, const fmi2ValueReference u[], size_t nu,
                                                    const fmi2ValueReference z[], size_t nz, const fmi2Real dv[], fmi2Real dz[]) {
    (void)c; (void)u; (void)nu; (void)z; (void)nz; (void)dv; (void)dz; return fmi2Error;
}
FMI2_EXPORT fmi2Status fmi2SetRealInputDerivatives(fmi2Component c, const fmi2ValueReference vr[], size_t n,
                                                   const fmi2Integer order[], const fmi2Real value[]) {
    (void)c; (void)vr; (void)n; (void)order; (void)value; return fmi2Error;
}
FMI2_EXPORT fmi2Status fmi2GetRealOutputDerivatives(fmi2Component c, const fmi2ValueReference vr[], size_t n,
                                                    const fmi2Integer order[], fmi2Real value[]) {
    (void)c; (void)vr; (void)n; (void)order; (void)value; return fmi2Error;
}

/* ---- Co-Simulation --------------------------------------------------------- */

FMI2_EXPORT fmi2Status fmi2DoStep(fmi2Component c, fmi2Real current, fmi2Real h, fmi2Boolean noSetPrior) {
    (void)noSetPrior;
    Ekf *e = (Ekf *)c;
    if (!e || e->state != STEPPING) return fmi2Error;
    if (!(h > 0.0)) { log_error(e, "Step size must be positive"); return fmi2Error; }
    if (fabs(current - e->time) > 1e-9 * (1.0 + fabs(current))) { log_error(e, "Communication point does not match the FMU's time"); return fmi2Error; }
    int n = (int)(h / e->max_step);
    if (n * e->max_step < h - 1e-12) ++n;
    if (n < 1) n = 1;
    const double sub = h / n;
    for (int i = 0; i < n; ++i)
        if (rk4(e, sub)) { log_error(e, "Model evaluation failed"); return fmi2Error; }
    e->time = current + h;  /* no accumulated rounding */
    if (PhoneMotionEKF_refresh_algebraics(e->time, e->y, e->p)) { log_error(e, "Model evaluation failed"); return fmi2Error; }
    return fmi2OK;
}

FMI2_EXPORT fmi2Status fmi2CancelStep(fmi2Component c) { (void)c; return fmi2Error; }

FMI2_EXPORT fmi2Status fmi2GetStatus(fmi2Component c, const fmi2StatusKind k, fmi2Status *v) { (void)c; (void)k; (void)v; return fmi2Discard; }
FMI2_EXPORT fmi2Status fmi2GetRealStatus(fmi2Component c, const fmi2StatusKind k, fmi2Real *v) {
    Ekf *e = (Ekf *)c;
    if (!e || k != fmi2LastSuccessfulTime) return fmi2Discard;
    *v = e->time; return fmi2OK;
}
FMI2_EXPORT fmi2Status fmi2GetIntegerStatus(fmi2Component c, const fmi2StatusKind k, fmi2Integer *v) { (void)c; (void)k; (void)v; return fmi2Discard; }
FMI2_EXPORT fmi2Status fmi2GetBooleanStatus(fmi2Component c, const fmi2StatusKind k, fmi2Boolean *v) {
    Ekf *e = (Ekf *)c;
    if (!e || k != fmi2Terminated) return fmi2Discard;
    *v = fmi2False; return fmi2OK;
}
FMI2_EXPORT fmi2Status fmi2GetStringStatus(fmi2Component c, const fmi2StatusKind k, fmi2String *v) { (void)c; (void)k; (void)v; return fmi2Discard; }
