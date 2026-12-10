/* Writes the FMU's modelDescription.xml to stdout from FMU_VARIABLES and the
 * compiled model's default parameters, so the XML always matches the binary. */
#include <stdio.h>
#include <string.h>

#include "PhoneMotionEKF_ode.h"
#include "fmu_guid.h"
#include "variables.h"

static const char *causality(int kind) {
    return kind == FMU_INPUT ? "input" : kind == FMU_OUTPUT ? "output" : "parameter";
}

static void name(char *out, size_t size, const FmuVariable *v) {
    if (v->index < 0) snprintf(out, size, "%s", v->base);
    else snprintf(out, size, "%s[%d]", v->base, v->index + 1);
}

static double start(const FmuVariable *v) {
    if (v->kind == FMU_HOST_PARAMETER) return FMU_DEFAULT_MAX_STEP;
    if (!strcmp(v->base, "accel") && v->index == 2) return PhoneMotionEKF_default_p[PhoneMotionEKF_p_slot("gravity")];
    if (v->kind == FMU_INPUT) return 0.0;
    return PhoneMotionEKF_default_p[PhoneMotionEKF_p_slot(v->base) + (v->index < 0 ? 0 : v->index)];
}

int main(void) {
    printf("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
    printf("<fmiModelDescription fmiVersion=\"2.0\" modelName=\"PhoneMotionEKF\" guid=\"%s\"\n", PHONE_EKF_GUID);
    printf("  description=\"Attitude, velocity and height EKF for phone motion sensors (IMU, compass, barometer)\"\n");
    printf("  generationTool=\"slam_phone: Rumoca c-ode export with an FMI 2.0 Co-Simulation wrapper\"\n");
    printf("  variableNamingConvention=\"structured\" numberOfEventIndicators=\"0\">\n");
    printf("  <CoSimulation modelIdentifier=\"PhoneMotionEKF\" needsExecutionTool=\"false\"\n");
    printf("    canHandleVariableCommunicationStepSize=\"true\" canInterpolateInputs=\"false\" maxOutputDerivativeOrder=\"0\"\n");
    printf("    canRunAsynchronuously=\"false\" canBeInstantiatedOnlyOncePerProcess=\"false\" canNotUseMemoryManagementFunctions=\"false\"\n");
    printf("    canGetAndSetFMUstate=\"false\" canSerializeFMUstate=\"false\" providesDirectionalDerivative=\"false\">\n");
    printf("    <SourceFiles>\n      <File name=\"phone_ekf_fmu.c\"/>\n      <File name=\"PhoneMotionEKF_ode.c\"/>\n    </SourceFiles>\n");
    printf("  </CoSimulation>\n");

    /* Every unit used must be declared. */
    printf("  <UnitDefinitions>\n");
    for (size_t i = 0; i < FMU_VARIABLE_COUNT; ++i) {
        const char *unit = FMU_VARIABLES[i].unit;
        int seen = !*unit;
        for (size_t j = 0; j < i && !seen; ++j) seen = !strcmp(FMU_VARIABLES[j].unit, unit);
        if (!seen) printf("    <Unit name=\"%s\"/>\n", unit);
    }
    printf("  </UnitDefinitions>\n");
    printf("  <DefaultExperiment startTime=\"0\" stopTime=\"10\" stepSize=\"0.01\"/>\n");

    printf("  <ModelVariables>\n");
    for (size_t i = 0; i < FMU_VARIABLE_COUNT; ++i) {
        const FmuVariable *v = &FMU_VARIABLES[i];
        char n[64];
        name(n, sizeof n, v);
        printf("    <!-- index %u -->\n", (unsigned)(i + 1));
        printf("    <ScalarVariable name=\"%s\" valueReference=\"%u\" description=\"%s\" causality=\"%s\"", n, (unsigned)i,
               v->description, causality(v->kind));
        if (v->kind == FMU_OUTPUT) printf(" variability=\"continuous\" initial=\"calculated\">\n      <Real");
        else if (v->kind == FMU_INPUT) printf(" variability=\"continuous\">\n      <Real start=\"%.17g\"", start(v));
        else printf(" variability=\"fixed\" initial=\"exact\">\n      <Real start=\"%.17g\"", start(v));
        if (*v->unit) printf(" unit=\"%s\"", v->unit);
        printf("/>\n    </ScalarVariable>\n");
    }
    printf("  </ModelVariables>\n");

    printf("  <ModelStructure>\n    <Outputs>\n");
    for (size_t i = 0; i < FMU_VARIABLE_COUNT; ++i)
        if (FMU_VARIABLES[i].kind == FMU_OUTPUT) printf("      <Unknown index=\"%u\"/>\n", (unsigned)(i + 1));
    printf("    </Outputs>\n    <InitialUnknowns>\n");
    for (size_t i = 0; i < FMU_VARIABLE_COUNT; ++i)
        if (FMU_VARIABLES[i].kind == FMU_OUTPUT) printf("      <Unknown index=\"%u\"/>\n", (unsigned)(i + 1));
    printf("    </InitialUnknowns>\n  </ModelStructure>\n");
    printf("</fmiModelDescription>\n");
    return 0;
}
