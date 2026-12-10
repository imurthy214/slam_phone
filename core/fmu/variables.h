/* The FMU's variables. A variable's value reference is its index in
 * FMU_VARIABLES; describe.c writes modelDescription.xml from this table and
 * the FMU resolves each entry to a slot of the Rumoca export by name. */
#ifndef SLAM_PHONE_FMU_VARIABLES_H
#define SLAM_PHONE_FMU_VARIABLES_H

enum { FMU_INPUT, FMU_PARAMETER, FMU_HOST_PARAMETER, FMU_OUTPUT };

typedef struct {
    const char *base;  /* Modelica name, without the index */
    int index;         /* 0-based element of an array, or -1 for a scalar */
    int kind;
    const char *unit;
    const char *description;
} FmuVariable;

#define VEC3(kind, base, unit, desc) \
    {base, 0, kind, unit, desc}, {base, 1, kind, unit, desc}, {base, 2, kind, unit, desc}

static const FmuVariable FMU_VARIABLES[] = {
    /* Inputs, held over each communication step. */
    VEC3(FMU_INPUT, "accel", "m/s2", "Specific force in body coordinates (accelerometer)"),
    VEC3(FMU_INPUT, "gyro", "rad/s", "Angular velocity in body coordinates (gyroscope)"),
    VEC3(FMU_INPUT, "mag", "", "Magnetic field in body coordinates, any units (only its direction is used)"),
    {"magWeight", -1, FMU_INPUT, "", "Compass trust, 0 (off) to 1"},
    {"baroHeight", -1, FMU_INPUT, "m", "Barometric height relative to the start"},
    {"baroWeight", -1, FMU_INPUT, "", "Barometer trust, 0 (off) to 1"},
    /* Tuning and initial conditions: set before initialization. */
    {"gravity", -1, FMU_PARAMETER, "m/s2", "Gravitational acceleration"},
    {"accelTimeConstant", -1, FMU_PARAMETER, "s", "Accelerometer prefilter time constant"},
    {"gyroNoise", -1, FMU_PARAMETER, "", "Gyro white noise density, rad/s/sqrt(Hz)"},
    {"gyroRateNoise", -1, FMU_PARAMETER, "", "Extra gyro noise density per rad/s of rotation, 1/sqrt(Hz)"},
    {"gyroBiasWalk", -1, FMU_PARAMETER, "", "Gyro bias random walk, rad/s2/sqrt(Hz)"},
    {"accelNoise", -1, FMU_PARAMETER, "", "Accelerometer noise in velocity propagation, m/s2/sqrt(Hz)"},
    {"gravityNoise", -1, FMU_PARAMETER, "", "Gravity-reference noise density while moving, m/s2/sqrt(Hz)"},
    {"stillGravityNoise", -1, FMU_PARAMETER, "", "Gravity-reference noise density while still, m/s2/sqrt(Hz)"},
    {"stillTimeConstant", -1, FMU_PARAMETER, "s", "How long the device must be still before it counts as still"},
    {"accelGate", -1, FMU_PARAMETER, "m/s2", "Specific-force error from g that halves the gravity correction"},
    {"zeroVelocityNoise", -1, FMU_PARAMETER, "", "Zero-velocity noise density, m/s/sqrt(Hz)"},
    {"stationaryAccel", -1, FMU_PARAMETER, "m/s2", "Specific-force error from g tolerated while still"},
    {"stationaryRate", -1, FMU_PARAMETER, "rad/s", "Angular rate tolerated while still"},
    {"headingNoise", -1, FMU_PARAMETER, "", "Compass heading noise density, rad/sqrt(Hz)"},
    {"heightNoise", -1, FMU_PARAMETER, "", "Barometric height noise density, m/sqrt(Hz)"},
    {"heightWalk", -1, FMU_PARAMETER, "", "Height process noise density, m/sqrt(s)"},
    {"initialRoll", -1, FMU_PARAMETER, "rad", "Initial roll"},
    {"initialPitch", -1, FMU_PARAMETER, "rad", "Initial pitch"},
    {"initialYaw", -1, FMU_PARAMETER, "rad", "Initial yaw"},
    {"initialVelocityStd", -1, FMU_PARAMETER, "m/s", "Initial velocity uncertainty"},
    {"initialAttitudeStd", -1, FMU_PARAMETER, "rad", "Initial tilt uncertainty"},
    {"initialBiasStd", -1, FMU_PARAMETER, "rad/s", "Initial gyro bias uncertainty"},
    {"initialHeadingStd", -1, FMU_PARAMETER, "rad", "Initial heading uncertainty"},
    {"initialHeightStd", -1, FMU_PARAMETER, "m", "Initial height uncertainty"},
    {"maxStep", -1, FMU_HOST_PARAMETER, "s", "Longest internal RK4 step (0.005 s = 200 Hz prediction)"},
    /* Estimates. */
    VEC3(FMU_OUTPUT, "position", "m", "Position, world east-north-up"),
    VEC3(FMU_OUTPUT, "velocity", "m/s", "Velocity, world east-north-up"),
    {"quaternion", 0, FMU_OUTPUT, "", "Attitude quaternion w (body to world)"},
    {"quaternion", 1, FMU_OUTPUT, "", "Attitude quaternion x"},
    {"quaternion", 2, FMU_OUTPUT, "", "Attitude quaternion y"},
    {"quaternion", 3, FMU_OUTPUT, "", "Attitude quaternion z"},
    VEC3(FMU_OUTPUT, "gyroBias", "rad/s", "Estimated gyro bias"),
    VEC3(FMU_OUTPUT, "attitudeStd", "rad", "Attitude error standard deviation, body axes"),
    {"stationarity", -1, FMU_OUTPUT, "", "1 when still, 0 when moving"},
    {"gravityWeight", -1, FMU_OUTPUT, "", "1 when the accelerometer reads only gravity"},
    VEC3(FMU_OUTPUT, "filteredAccel", "m/s2", "Prefiltered specific force"),
    {"heightStd", -1, FMU_OUTPUT, "m", "Height error standard deviation"},
    {"headingInnovation", -1, FMU_OUTPUT, "rad", "Compass minus estimated heading"},
    {"headingStd", -1, FMU_OUTPUT, "rad", "Heading error standard deviation"},
    {"tiltStd", -1, FMU_OUTPUT, "rad", "Tilt error standard deviation"},
};
#define FMU_VARIABLE_COUNT (sizeof FMU_VARIABLES / sizeof FMU_VARIABLES[0])
#define FMU_DEFAULT_MAX_STEP 0.005

#endif
