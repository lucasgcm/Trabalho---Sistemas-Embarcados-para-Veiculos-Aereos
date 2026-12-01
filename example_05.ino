#include <Arduino.h>
#include <math.h>

// ============================================================
#define CONTROL_DT 0.004f
#define OUTPUT_LIMIT 400.0f

struct LADRC {
  float z1;       // Estimated angular rate
  float z2;       // Estimated disturbance
  float b0;       // Estimated control effectiveness
  float wc;       // Controller bandwidth
  float wo;       // Observer bandwidth
  float output;   // Requested control output
};

LADRC rollController = {
  0.0f, 0.0f, 1.0f, 5.0f, 15.0f, 0.0f
};

LADRC pitchController = {
  0.0f, 0.0f, 1.0f, 5.0f, 15.0f, 0.0f
};

LADRC yawController = {
  0.0f, 0.0f, 1.0f, 3.0f, 10.0f, 0.0f
};

// Previous applied input in the simulated plant.
float previousRollInput = 0.0f;
float previousPitchInput = 0.0f;
float previousYawInput = 0.0f;

// Simulated angular rates.
float simulatedRollRate = 0.0f;
float simulatedPitchRate = 0.0f;
float simulatedYawRate = 0.0f;

// Simulated external disturbances.
float rollDisturbance = 5.0f;
float pitchDisturbance = -3.0f;
float yawDisturbance = 1.0f;

// Receiver-like test setpoints.
float rollSetpoint = 0.0f;
float pitchSetpoint = 0.0f;
float yawSetpoint = 0.0f;

unsigned long previousMicros = 0;

// ============================================================
// LADRC initialization
// ============================================================

void resetLADRC(LADRC &controller, float measuredRate) {
  controller.z1 = measuredRate;
  controller.z2 = 0.0f;
  controller.output = 0.0f;
}

// ============================================================
// First-order LADRC
// ============================================================

float calculateLADRC(
  LADRC &controller,
  float setpoint,
  float measuredRate,
  float appliedInput,
  float dt
) {
  if (dt <= 0.0f || dt > 0.01f ||
      controller.b0 == 0.0f) {
    controller.output = 0.0f;
    return 0.0f;
  }

  float error = measuredRate - controller.z1;

  float beta1 = 2.0f * controller.wo;
  float beta2 = controller.wo * controller.wo;

  float z1Dot =
    controller.z2 +
    controller.b0 * appliedInput +
    beta1 * error;

  float z2Dot =
    beta2 * error;

  controller.z1 += dt * z1Dot;
  controller.z2 += dt * z2Dot;

  float desiredAcceleration =
    controller.wc * (setpoint - controller.z1);

  float output =
    (desiredAcceleration - controller.z2) /
    controller.b0;

  if (output > OUTPUT_LIMIT)
    output = OUTPUT_LIMIT;

  if (output < -OUTPUT_LIMIT)
    output = -OUTPUT_LIMIT;

  controller.output = output;

  return output;
}

// ============================================================

void updateSimulationPlant(float dt) {

  simulatedRollRate +=
    (rollDisturbance + previousRollInput) * dt;

  simulatedPitchRate +=
    (pitchDisturbance + previousPitchInput) * dt;

  simulatedYawRate +=
    (yawDisturbance + previousYawInput) * dt;
}

// ============================================================
// Calculate all three controllers
// ============================================================

void updateControllers(float dt) {

  previousRollInput = calculateLADRC(
    rollController,
    rollSetpoint,
    simulatedRollRate,
    previousRollInput,
    dt
  );

  previousPitchInput = calculateLADRC(
    pitchController,
    pitchSetpoint,
    simulatedPitchRate,
    previousPitchInput,
    dt
  );

  previousYawInput = calculateLADRC(
    yawController,
    yawSetpoint,
    simulatedYawRate,
    previousYawInput,
    dt
  );
}

// ============================================================
// Serial telemetry
// ============================================================

void printAxis(
  const char *name,
  LADRC &controller,
  float setpoint,
  float measuredRate
) {
  Serial.print(name);
  Serial.print(",");

  Serial.print(setpoint);
  Serial.print(",");

  Serial.print(measuredRate);
  Serial.print(",");

  Serial.print(controller.z1);
  Serial.print(",");

  Serial.print(controller.z2);
  Serial.print(",");

  Serial.println(controller.output);
}

// ============================================================
void setup() {

  Serial.begin(115200);

  resetLADRC(rollController, 0.0f);
  resetLADRC(pitchController, 0.0f);
  resetLADRC(yawController, 0.0f);

  previousMicros = micros();

  Serial.println(
    "Axis,Setpoint,MeasuredRate,EstimatedRate,"
    "EstimatedDisturbance,ControlOutput"
  );
}

// ============================================================
void loop() {

  unsigned long now = micros();

  float dt = (now - previousMicros) * 0.000001f;

  if (dt < CONTROL_DT)
    return;

  previousMicros = now;

  // Apply a roll setpoint for controller simulation.
  static unsigned long testStart = millis();

  if (millis() - testStart < 3000) {
    rollSetpoint = 0.0f;
  }
  else {
    rollSetpoint = 30.0f;
  }

  pitchSetpoint = 0.0f;
  yawSetpoint = 0.0f;

  // Controller calculations.
  updateControllers(dt);

  updateSimulationPlant(dt);

  // Telemetry.
  printAxis(
    "ROLL",
    rollController,
    rollSetpoint,
    simulatedRollRate
  );

  printAxis(
    "PITCH",
    pitchController,
    pitchSetpoint,
    simulatedPitchRate
  );

  printAxis(
    "YAW",
    yawController,
    yawSetpoint,
    simulatedYawRate
  );

  Serial.println();
}