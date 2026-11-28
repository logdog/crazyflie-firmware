#include <math.h>
#include <string.h>

#include "math3d.h"
#include "controller_lqr.h"
#include "physicalConstants.h"
#include "power_distribution.h"
#include "platform_defaults.h"

#include "debug.h"
#include "config.h"

// extern const unsigned int fh_lqr_max_index;
// extern const float u0[];
// extern const float k0[];
// extern const float x0[];
// extern const float K[];
// float get_u0(unsigned int sample_index, unsigned int state_index) { return u0[4*sample_index + state_index]; }
// float get_k0(unsigned int sample_index, unsigned int state_index) { return k0[4*sample_index + state_index]; }
// float get_x0(unsigned int sample_index, unsigned int state_index) { return x0[12*sample_index + state_index]; }
// float get_K(unsigned int sample_index, unsigned int row, unsigned int col) { return K[48*sample_index + 12*row + col]; }

#if defined(CONFIG_BATTERY_550)
static controllerLQR_t g_self = {
  // .k1 = {0.08737846f, 0.00518231f, 0.00000000f,
  //        -0.04022944f, 0.61655673f, -0.20388516f, 0.13644939f, 0.00831614f, -0.00000000f, -0.00721764f, 0.08684703f, -0.04707753f},

  // .k2 = {0.08737846f, -0.00518231f, 0.00000000f,
  //        0.04022944f, 0.61655673f, 0.20388516f, 0.13644939f, -0.00831614f, 0.00000000f, 0.00721764f, 0.08684703f, 0.04707753f},

  // .k3 = {-0.00000000f, -0.57855870f, 2.02812104f,
  //        3.63218699f, -0.00000000f, -0.08074192f, 0.00000000f, -0.87359421f, 2.26742355f, 0.39347115f, 0.00000000f, -0.01167539f},

  // .k4 = {0.00000000f, 0.57855870f, 2.02812104f,
  //        -3.63218699f, 0.00000000f, 0.08074192f, 0.00000000f, 0.87359421f, 2.26742355f, -0.39347115f, 0.00000000f, 0.01167539f},

  .k1 = {0.08737846f, -0.00518231f, 0.00000000f,
         0.04022944f, 0.61655673f, -0.20388516f, 0.13644939f, -0.00831614f, 0.00000000f, 0.00721764f, 0.08684703f, -0.04707753f},

  .k2 = {0.08737846f, 0.00518231f, 0.00000000f,
         -0.04022944f, 0.61655673f, 0.20388516f, 0.13644939f, 0.00831614f, -0.00000000f, -0.00721764f, 0.08684703f, 0.04707753f},

  .k3 = {0.00000000f, -0.57855870f, 2.02812104f,
         3.63218699f, 0.00000000f, 0.08074192f, 0.00000000f, -0.87359421f, 2.26742355f, 0.39347115f, 0.00000000f, 0.01167539f},

  .k4 = {-0.00000000f, 0.57855870f, 2.02812104f,
         -3.63218699f, -0.00000000f, -0.08074192f, 0.00000000f, 0.87359421f, 2.26742355f, -0.39347115f, 0.00000000f, -0.01167539f},

  .mass = 0.470f // kg
};
#else // CONFIG_BATTERY_1550

// 1. try the higher mass value (works)
// 2. tune the thrusters so that z error is minimal (did this)
// 3. add in the bessel function multiplier for flapping (it actually over-compensates a bit)
static controllerLQR_t g_self = {
// use for paper?
  .k1 = {0.09149180f, -0.00669075f, 0.00000000f,
         0.04788407f, 0.57753220f, -0.21134638f, 0.13835939f, -0.01048333f, 0.00000000f, 0.00727996f, 0.06230944f, -0.04034646f},

  .k2 = {0.09149180f, 0.00669075f, -0.00000000f,
         -0.04788407f, 0.57753220f, 0.21134638f, 0.13835939f, 0.01048333f, -0.00000000f, -0.00727996f, 0.06230944f, 0.04034646f},

  .k3 = {0.00000000f, -0.63608557f, 2.18637896f,
         3.89758520f, 0.00000000f, 0.10493207f, 0.00000000f, -0.95396899f, 1.34283501f, 0.39255041f, 0.00000000f, 0.01327680f},

  .k4 = {-0.00000000f, 0.63608557f, 2.18637896f,
         -3.89758520f, -0.00000000f, -0.10493207f, -0.00000000f, 0.95396899f, 1.34283501f, -0.39255041f, -0.00000000f, -0.01327680f},
    // .mass = 0.593f
  .mass = 0.60610744f
};

#endif

static inline struct vec vclampscl(struct vec value, float min, float max) {
  return mkvec(
    clamp(value.x, min, max),
    clamp(value.y, min, max),
    clamp(value.z, min, max));
}

void controllerLQRReset(controllerLQR_t* self)
{
}

void controllerLQRInit(controllerLQR_t* self)
{
  // copy default values (bindings), or NOP (firmware)
  *self = g_self;

  controllerLQRReset(self);
}

bool controllerLQRTest(controllerLQR_t* self)
{
  return true;
}

// flapping parameters
struct flappingConfig_s {
    enum flappingMode_s {
      disabled = 0,
      enabled = 1,
    } state;
    float hz;
    float amplitudeDeg;
    float hz2;
    float amplitudeDeg2;
    float hz3;
    float amplitudeDeg3;
    uint8_t usePhi;
    float Phi;
};

// this is only used for creating table 3, 
// where we need to transition between amplitudes
// during one continuous flapping motion
struct flappingConfig_s flappingConfig1 = {
  .state = disabled,
  .hz = 0,
  .amplitudeDeg = 0,
  .hz2 = 0,
  .amplitudeDeg2 = 0,
  .hz3 = 0,
  .amplitudeDeg3 = 0,
  .usePhi = 0,
  .Phi = 0
};

struct flappingConfig_s flappingConfig2 = {
  .state = disabled,
  .hz = 5,
  .amplitudeDeg = 15,
  .hz2 = 0,
  .amplitudeDeg2 = 0,
  .hz3 = 0,
  .amplitudeDeg3 = 0,
  .usePhi = 0,
  .Phi = 0
};


// logging variables
static float px, py, pz;
static float vx, vy, vz;
static float roll, pitch, yaw;
static float wx, wy, wz;
static float leftMotor;
static float rightMotor;
static float leftServo;
static float rightServo;
static float flappingOffset;
static float Phi;

static uint8_t pitchMode;
static uint8_t rollMode;
static uint8_t zMode;
static float sXPos, sYPos, sZPos;
static float sXVel, sYVel, sZVel;
static float sRoll, sPitch, sYaw;

static uint32_t lastTick;

#define RAMP_TIME_MS (1000)

static inline float safeInterpolate(float startValue, float endValue, float duration, float time) {
  if (time < 0) return startValue;
  if (time >= duration) return endValue;
  return startValue + (endValue-startValue)*time/duration;
}

static inline bool isClose(float a, float b) {
  return fabs(a-b) < 0.1;
}

// static float PhiLUT(float w_hz, float a_deg) {
//   float z_offset = 0.0f; // z offset
//   float multiplier = g_self.k3[2]/(g_self.mass * 9.81f * 0.5);

//   if (isClose(w_hz, 2.0f) && isClose(a_deg, 5.0f)) {
//     z_offset = 0.0133f;
//   }
//   else if (isClose(w_hz, 2.0f) && isClose(a_deg, 10.0f)) {
//     z_offset = 0.0168f;
//   }
//   else if (isClose(w_hz, 2.0f) && isClose(a_deg, 15.0f)) {
//     z_offset = 0.0369f;
//   }

//   else if (isClose(w_hz, 3.0f) && isClose(a_deg, 5.0f)) {
//     z_offset = 0.0094f;
//   }
//   else if (isClose(w_hz, 3.0f) && isClose(a_deg, 10.0f)) {
//     z_offset = 0.0153f;
//   }
//   else if (isClose(w_hz, 3.0f) && isClose(a_deg, 15.0f)) {
//     z_offset = 0.0377f;
//   }

//   else if (isClose(w_hz, 4.0f) && isClose(a_deg, 5.0f)) {
//     z_offset = 0.0164f;
//   }
//   else if (isClose(w_hz, 4.0f) && isClose(a_deg, 10.0f)) {
//     z_offset = 0.0290f;
//   }
//   else if (isClose(w_hz, 4.0f) && isClose(a_deg, 15.0f)) {
//     z_offset = 0.0879f;
//   }

//   else if (isClose(w_hz, 5.0f) && isClose(a_deg, 5.0f)) {
//     z_offset = 0.0217f;
//   }
//   else if (isClose(w_hz, 5.0f) && isClose(a_deg, 10.0f)) {
//     z_offset = 0.0674f;
//   }
//   else if (isClose(w_hz, 5.0f) && isClose(a_deg, 15.0f)) {
//     z_offset = 0.1116f;
//   } 

//   else if (isClose(w_hz, 10.0f) && isClose(a_deg, 5.0f)) {
//     z_offset = 0.0249f;
//   }
//   else if (isClose(w_hz, 10.0f) && isClose(a_deg, 10.0f)) {
//     z_offset = 0.0350f;
//   }
//   else if (isClose(w_hz, 10.0f) && isClose(a_deg, 15.0f)) {
//     z_offset = 0.0398f;
//   }

//   else if (isClose(w_hz, 15.0f) && isClose(a_deg, 5.0f)) {
//     z_offset = 0.0123f;
//   }
//   else if (isClose(w_hz, 15.0f) && isClose(a_deg, 10.0f)) {
//     z_offset = 0.0147f;
//   }
//   else if (isClose(w_hz, 15.0f) && isClose(a_deg, 15.0f)) {
//     z_offset = 0.0205f;
//   }

//   // Phi = -K_{3,3}*\bar{z} / (mg/2)
//   return z_offset * multiplier;
// }


// controller runs at 100 Hz (should only be called every 10 ms)
void controlHelper(controllerLQR_t* self, control_t *control, const setpoint_t *setpoint,
                                         const sensorData_t *sensors,
                                         const state_t *state,
                                         const uint32_t tick,
                                         const struct flappingConfig_s *flapConfig,
                                         float *flappingAngleOffsetDeg,
                                         float *thrustOffsetN)
{
  // forcing function produces flappingAngleOffsetDeg and thrustOffsetN.
  // thrustOffsetN will be mg/(2J(a)) where a is the amplitude of the servo command signal, which
  // varies based the flappingConfig.hz and the flappingConfig.amplitudeDeg. We use a lookup table
  // to determine what the value of a based on flappingConfig.hz and flappingConfig.amplitudeDeg.
  *flappingAngleOffsetDeg = 0.0f;
  *thrustOffsetN = self->mass * 9.81f / 2.0f;
  float u_delta_left = 0.0f;
  float u_delta_right = 0.0f;
  
  if (flapConfig->state == enabled) {

    u_delta_left = flapConfig->amplitudeDeg * sinf(2*(float)M_PI*flapConfig->hz*tick/1000.0f) +
                             flapConfig->amplitudeDeg2 * sinf(2*(float)M_PI*flapConfig->hz2*tick/1000.0f) + 
                             flapConfig->amplitudeDeg3 * sinf(2*(float)M_PI*flapConfig->hz3*tick/1000.0f);

    // normal
    u_delta_right = u_delta_left;

    // 180 degree offset
    // u_delta_right = -u_delta_left;
    // *thrustOffsetN = (1.0 + 0.0534 * g_self.k3[2]/(g_self.mass * 9.81f * 0.5)) * self->mass * 9.81f / 2.0f;


    // 90 degree offset
    // u_delta_right = flapConfig->amplitudeDeg * cos(2*(float)M_PI*flapConfig->hz*tick/1000.0f) +
    //                          flapConfig->amplitudeDeg2 * cos(2*(float)M_PI*flapConfig->hz2*tick/1000.0f) + 
    //                          flapConfig->amplitudeDeg3 * cos(2*(float)M_PI*flapConfig->hz3*tick/1000.0f);
    // *thrustOffsetN = (1.0 + 0.0662 * g_self.k3[2]/(g_self.mass * 9.81f * 0.5)) * self->mass * 9.81f / 2.0f;

    // double the frequency on the right
    // u_delta_right = flapConfig->amplitudeDeg * sinf(2*2*(float)M_PI*flapConfig->hz*tick/1000.0f) +
    //                          flapConfig->amplitudeDeg2 * sinf(2*2*(float)M_PI*flapConfig->hz2*tick/1000.0f) + 
    //                          flapConfig->amplitudeDeg3 * sinf(2*2*(float)M_PI*flapConfig->hz3*tick/1000.0f);
    // *thrustOffsetN = (1.0 + 0.0646 * g_self.k3[2]/(g_self.mass * 9.81f * 0.5)) * self->mass * 9.81f / 2.0f;

    // 

    // *flappingAngleOffsetDeg = flapConfig->amplitudeDeg * sinf(2*(float)M_PI*flapConfig->hz*tick/1000.0f) +
    //                          flapConfig->amplitudeDeg2 * sinf(2*(float)M_PI*flapConfig->hz2*tick/1000.0f) + 
    //                          flapConfig->amplitudeDeg3 * sinf(2*(float)M_PI*flapConfig->hz3*tick/1000.0f);
    
    // only if we are using Phi...
    if (flapConfig->usePhi) {
      *thrustOffsetN = (1.0f + flapConfig->Phi) * self->mass * 9.81f / 2.0f;
    }
  }

  

                  

  // current state
  float x[12] = {state->position.x, state->position.y, state->position.z,
                 radians(state->attitude.roll), -radians(state->attitude.pitch), radians(state->attitude.yaw),
                 state->velocity.x, state->velocity.y, state->velocity.z,
                 radians(sensors->gyro.x), radians(sensors->gyro.y), radians(sensors->gyro.z)};
  
  // desired state (by default, set only the desired position)
  float xd[12] = {0};
  xd[0] = setpoint->position.x;
  xd[1] = setpoint->position.y;
  xd[2] = setpoint->position.z;


  // Velocity control mode using the XBox 360 controller
  // althold flight mode. Values set with commander.send_setpoint()
  // if (setpoint->mode.roll == modeAbs && setpoint->mode.pitch == modeAbs && setpoint->mode.z == modeVelocity) {
  //   // althold flight mode. Values set with commander.send_setpoint()
  //   xd[0] = x[0];  // x
  //   xd[1] = x[1];  // y
  //   xd[2] = x[2];  // z
  //   xd[3] = radians(setpoint->attitude.roll);
  //   xd[4] = -radians(setpoint->attitude.pitch);
  //   xd[5] = 0.0f;  // yaw
  //   xd[6] = x[6];  // x velocity
  //   xd[7] = x[7];  // y velocity
  //   xd[8] = setpoint->velocity.z;
  // }

  // implement the LQR control law (with flapping, if enabled)
  // u = -K(x - x_desired) + ue + u_delta[k]
  float tmp = 0;
  for (int i = 0; i < 12; i++) {
    tmp += -self->k1[i] * (x[i] - xd[i]);
  }
  control->servoLeft_deg = degrees(tmp) + u_delta_left;

  tmp = 0;
  for (int i = 0; i < 12; i++) {
    tmp += -self->k2[i] * (x[i] - xd[i]);
  }
  control->servoRight_deg = degrees(tmp) + u_delta_right;

  tmp = 0;
  for (int i = 0; i < 12; i++) {
    tmp += -self->k3[i] * (x[i] - xd[i]);
  }
  control->motorLeft_N = tmp + *thrustOffsetN;
  
  tmp = 0;
  for (int i = 0; i < 12; i++) {
    tmp += -self->k4[i] * (x[i] - xd[i]);
  }
  control->motorRight_N = tmp + *thrustOffsetN;
}

uint32_t startTick = 0;
enum LQRControllerState_t {
  hovering = 0,
  waiting,
  flapping
} lqrControllerState;

// TODO: check if uncommenting TABLE3 results in the bicopter flying properly
// #define TABLE3

void controllerLQR(controllerLQR_t* self, control_t *control, const setpoint_t *setpoint,
                                         const sensorData_t *sensors,
                                         const state_t *state,
                                         const uint32_t tick)
{
  // runs at 1 kHz
  // updateAveragingFilter(sensors, state, tick);

  if (!RATE_DO_EXECUTE(RATE_100_HZ, tick)) {
    return;
  }

  // controller runs at two different frequencies
  control->controlMode = controlModeLQR;

  // switch from waiting to flapping at whole second increments
  if (lqrControllerState == waiting && tick % 1000 == 0) {
    lqrControllerState = flapping;
    startTick = tick;
  }
  // how much time as passed since we entered the flapping state
  uint32_t elapsedTime = tick - startTick;

  // whichever flapping controller we use must report flappingAngleOffetDeg
  float flappingAngleOffsetDeg = 0.0f;
  float flappingAngleOffsetDeg1 = 0.0f;
  float flappingAngleOffsetDeg2 = 0.0f;
  float thrustOffsetN = 0.0f;
  float thrustOffsetN1 = 0.0f;
  float thrustOffsetN2 = 0.0f;

// this is the standard controller
#ifndef TABLE3
  if (lqrControllerState == hovering || lqrControllerState == waiting) {
      flappingConfig1.state = disabled;
      flappingConfig2.state = disabled;
      controlHelper(self, control, setpoint, sensors, state, tick, &flappingConfig1, &flappingAngleOffsetDeg, &thrustOffsetN);
  } else {
    // flapping
    flappingConfig1.state = disabled;
    flappingConfig2.state = enabled;

    // u1 is hovering control, u2 is flapping control
    control_t u1, u2; 
    controlHelper(self, &u1, setpoint, sensors, state, elapsedTime, &flappingConfig1, &flappingAngleOffsetDeg1, &thrustOffsetN1);
    controlHelper(self, &u2, setpoint, sensors, state, elapsedTime, &flappingConfig2, &flappingAngleOffsetDeg2, &thrustOffsetN2);

    // as time increases, switch from u1 control (hovering) to u2 control (flapping)
    float lambda = safeInterpolate(0.0f, 1.0f, (float) RAMP_TIME_MS, (float) elapsedTime);
    control->servoLeft_deg = (1-lambda) * u1.servoLeft_deg + lambda * u2.servoLeft_deg;
    control->servoRight_deg = (1-lambda) * u1.servoRight_deg + lambda * u2.servoRight_deg;
    control->motorLeft_N = (1-lambda) * u1.motorLeft_N + lambda * u2.motorLeft_N;
    control->motorRight_N = (1-lambda) * u1.motorRight_N + lambda * u2.motorRight_N;

    flappingAngleOffsetDeg = (1-lambda) * flappingAngleOffsetDeg1 + lambda * flappingAngleOffsetDeg2;
    thrustOffsetN = (1-lambda) * thrustOffsetN1 + lambda * thrustOffsetN2;
  }
#endif

// force the firmware to do a pre-planned flapping pattern for table 3
#ifdef TABLE3
  if (lqrControllerState == hovering || lqrControllerState == waiting) {
    flappingConfig1.state = disabled;
    flappingConfig2.state = disabled;
    controlHelper(self, control, setpoint, sensors, state, tick, &flappingConfig1, &flappingAngleOffsetDeg, &thrustOffsetN);
  } else {
    // flapping
    float lambda = 0.5f;
    if (elapsedTime < 5000) {
      // transition
      flappingConfig1.state = disabled;

      flappingConfig2.state = enabled;
      flappingConfig2.hz = 5.0f;
      flappingConfig2.amplitudeDeg = 5.0f;

      lambda = safeInterpolate(0.0f, 1.0f, (float) RAMP_TIME_MS, (float) elapsedTime);
    }
    else if (elapsedTime < 10000) {
      // 5 Hz, 10 deg
      flappingConfig1.state = enabled;
      flappingConfig1.hz = 5.0f;
      flappingConfig1.amplitudeDeg = 5.0f;

      flappingConfig2.state = enabled;
      flappingConfig2.hz = 5.0f;
      flappingConfig2.amplitudeDeg = 10.0f;

      lambda = safeInterpolate(0.0f, 1.0f, (float) RAMP_TIME_MS, (float) elapsedTime - 5000);
    }
    else if (elapsedTime < 15000) {
      // 5 Hz, 15 deg
      flappingConfig1.state = enabled;
      flappingConfig1.hz = 5.0f;
      flappingConfig1.amplitudeDeg = 10.0f;

      flappingConfig2.state = enabled;
      flappingConfig2.hz = 5.0f;
      flappingConfig2.amplitudeDeg = 15.0f;

      lambda = safeInterpolate(0.0f, 1.0f, (float) RAMP_TIME_MS, (float) elapsedTime - 10000);
    }
    else if (elapsedTime < 20000){
      // stop flapping
      flappingConfig1.state = disabled;
      flappingConfig2.state = disabled;
    }
    /*else if (elapsedTime < 25000) {
      // 10 Hz, 5 deg
      flappingConfig1.state = disabled;

      flappingConfig2.state = enabled;
      flappingConfig2.hz = 10.0f;
      flappingConfig2.amplitudeDeg = 5.0f;

      lambda = safeInterpolate(0.0f, 1.0f, (float) RAMP_TIME_MS, (float) elapsedTime - 20000);
    }
    else if (elapsedTime < 30000) {
      // 10 Hz, 10 deg
      flappingConfig1.state = enabled;
      flappingConfig1.hz = 10.0f;
      flappingConfig1.amplitudeDeg = 5.0f;

      flappingConfig2.state = enabled;
      flappingConfig2.hz = 10.0f;
      flappingConfig2.amplitudeDeg = 10.0f;

      lambda = safeInterpolate(0.0f, 1.0f, (float) RAMP_TIME_MS, (float) elapsedTime - 25000);
    }
    else if (elapsedTime < 35000) {
      // 10 Hz, 15 deg
      flappingConfig1.state = enabled;
      flappingConfig1.hz = 10.0f;
      flappingConfig1.amplitudeDeg = 10.0f;

      flappingConfig2.state = enabled;
      flappingConfig2.hz = 10.0f;
      flappingConfig2.amplitudeDeg = 15.0f;

      lambda = safeInterpolate(0.0f, 1.0f, (float) RAMP_TIME_MS, (float) elapsedTime - 30000);
    }
    else if (elapsedTime < 40000) {
      // stop flapping
      flappingConfig1.state = disabled;
      flappingConfig2.state = disabled;
    }
    else if (elapsedTime < 45000) {
      // 15 Hz, 5 deg
      flappingConfig1.state = disabled;

      flappingConfig2.state = enabled;
      flappingConfig2.hz = 15.0f;
      flappingConfig2.amplitudeDeg = 5.0f;

      lambda = safeInterpolate(0.0f, 1.0f, (float) RAMP_TIME_MS, (float) elapsedTime - 40000);
    }
    else if (elapsedTime < 50000) {
      // 15 Hz, 10 deg
      flappingConfig1.state = enabled;
      flappingConfig1.hz = 15.0f;
      flappingConfig1.amplitudeDeg = 5.0f;

      flappingConfig2.state = enabled;
      flappingConfig2.hz = 15.0f;
      flappingConfig2.amplitudeDeg = 10.0f;

      lambda = safeInterpolate(0.0f, 1.0f, (float) RAMP_TIME_MS, (float) elapsedTime - 45000);
    }
    else if (elapsedTime < 55000) {
      // 15 Hz, 15 deg
      flappingConfig1.state = enabled;
      flappingConfig1.hz = 15.0f;
      flappingConfig1.amplitudeDeg = 10.0f;

      flappingConfig2.state = enabled;
      flappingConfig2.hz = 15.0f;
      flappingConfig2.amplitudeDeg = 15.0f;

      lambda = safeInterpolate(0.0f, 1.0f, (float) RAMP_TIME_MS, (float) elapsedTime - 50000);
    }
      */
    else {
      // stop flapping
      flappingConfig1.state = disabled;
      flappingConfig2.state = disabled;
      lqrControllerState = hovering; // will take effect next time through function
    }

    control_t u1, u2; 
    controlHelper(self, &u1, setpoint, sensors, state, elapsedTime, &flappingConfig1, &flappingAngleOffsetDeg1, &thrustOffsetN1);
    controlHelper(self, &u2, setpoint, sensors, state, elapsedTime, &flappingConfig2, &flappingAngleOffsetDeg2, &thrustOffsetN2);

    // as time increases, switch from u1 control (hovering) to u2 control (flapping)
    control->servoLeft_deg = (1-lambda) * u1.servoLeft_deg + lambda * u2.servoLeft_deg;
    control->servoRight_deg = (1-lambda) * u1.servoRight_deg + lambda * u2.servoRight_deg;
    control->motorLeft_N = (1-lambda) * u1.motorLeft_N + lambda * u2.motorLeft_N;
    control->motorRight_N = (1-lambda) * u1.motorRight_N + lambda * u2.motorRight_N;

    flappingAngleOffsetDeg = (1-lambda) * flappingAngleOffsetDeg1 + lambda * flappingAngleOffsetDeg2;
    thrustOffsetN = (1-lambda) * thrustOffsetN1 + lambda * thrustOffsetN2;
  }
#endif // TABLE3

  // logging
  leftServo = control->servoLeft_deg;
  rightServo = control->servoRight_deg;
  leftMotor = control->motorLeft_N;
  rightMotor = control->motorRight_N;
  flappingOffset = flappingAngleOffsetDeg;
  Phi = thrustOffsetN * 2.0f / (self->mass * 9.81f) - 1.0f;

  px = state->position.x;
  py = state->position.y;
  pz = state->position.z;

  roll = state->attitude.roll;
  pitch = -state->attitude.pitch;
  yaw = state->attitude.yaw;

  vx = state->velocity.x;
  vy = state->velocity.y;
  vz = state->velocity.z;

  wx = sensors->gyro.x;
  wy = sensors->gyro.y;
  wz = sensors->gyro.z;

  lastTick = tick;
}

void controllerLQRFirmwareInit(void)
{
  controllerLQRInit(&g_self);
}

bool controllerLQRFirmwareTest(void)
{
  return true;
}

void controllerLQRFirmware(control_t *control, const setpoint_t *setpoint,
                                         const sensorData_t *sensors,
                                         const state_t *state,
                                         const uint32_t tick)
{
  controllerLQR(&g_self, control, setpoint, sensors, state, tick);
}

#include "log.h"
#include "param.h"
LOG_GROUP_START(ctrlLQR)

// log the full state (12 states)
LOG_ADD(LOG_FLOAT, px, &px)
LOG_ADD(LOG_FLOAT, py, &py)
LOG_ADD(LOG_FLOAT, pz, &pz)
LOG_ADD(LOG_FLOAT, vx, &vx)
LOG_ADD(LOG_FLOAT, vy, &vy)
LOG_ADD(LOG_FLOAT, vz, &vz)
LOG_ADD(LOG_FLOAT, wx, &wx)
LOG_ADD(LOG_FLOAT, wy, &wy)
LOG_ADD(LOG_FLOAT, wz, &wz)
LOG_ADD(LOG_FLOAT, roll, &roll)
LOG_ADD(LOG_FLOAT, pitch, &pitch)
LOG_ADD(LOG_FLOAT, yaw, &yaw)

// log the filtered states
// LOG_ADD(LOG_FLOAT, avgPitch, &averagingFilter.avgPitch)
// LOG_ADD(LOG_FLOAT, avgWy, &averagingFilter.avgWy)
// LOG_ADD(LOG_FLOAT, avgX, &averagingFilter.avgX)
// LOG_ADD(LOG_FLOAT, avgVx, &averagingFilter.avgVx)

// log the motor outputs
LOG_ADD(LOG_FLOAT, leftMotor, &leftMotor)
LOG_ADD(LOG_FLOAT, rightMotor, &rightMotor)
LOG_ADD(LOG_FLOAT, leftServo, &leftServo)
LOG_ADD(LOG_FLOAT, rightServo, &rightServo)

// log the flapping
LOG_ADD(LOG_FLOAT, offset, &flappingOffset)

// log the setpoints
LOG_ADD(LOG_FLOAT, sRoll, &sRoll)
LOG_ADD(LOG_FLOAT, sPitch, &sPitch)
LOG_ADD(LOG_FLOAT, sYaw, &sYaw)

LOG_ADD(LOG_FLOAT, sXPos, &sXPos)
LOG_ADD(LOG_FLOAT, sYPos, &sYPos)
LOG_ADD(LOG_FLOAT, sZPos, &sZPos)

LOG_ADD(LOG_FLOAT, sXVel, &sXVel)
LOG_ADD(LOG_FLOAT, sYVel, &sYVel)
LOG_ADD(LOG_FLOAT, sZVel, &sZVel)

LOG_ADD(LOG_FLOAT, Phi, &Phi)

// log the modes
LOG_ADD(LOG_UINT8, rollMode, &rollMode)
LOG_ADD(LOG_UINT8, pitchMode, &pitchMode)
LOG_ADD(LOG_UINT8, zMode, &zMode)

LOG_ADD(LOG_UINT8, flap_mode, &lqrControllerState)
LOG_ADD(LOG_UINT8, flap_mode1, &flappingConfig1.state)
LOG_ADD(LOG_UINT8, flap_mode2, &flappingConfig2.state)
LOG_ADD(LOG_UINT32, tick, &lastTick)

LOG_GROUP_STOP(ctrlLQR)

PARAM_GROUP_START(ctrlLQR)
PARAM_ADD(PARAM_UINT8, flap_mode, &lqrControllerState)
PARAM_ADD(PARAM_FLOAT, flap_hz, &flappingConfig2.hz)
PARAM_ADD(PARAM_FLOAT, flap_hz2, &flappingConfig2.hz2)
PARAM_ADD(PARAM_FLOAT, flap_hz3, &flappingConfig2.hz3)
PARAM_ADD(PARAM_FLOAT, flap_a, &flappingConfig2.amplitudeDeg)
PARAM_ADD(PARAM_FLOAT, flap_a2, &flappingConfig2.amplitudeDeg2)
PARAM_ADD(PARAM_FLOAT, flap_a3, &flappingConfig2.amplitudeDeg3)
PARAM_ADD(PARAM_UINT8, flap_usePhi, &flappingConfig2.usePhi)
PARAM_ADD(PARAM_FLOAT, flap_Phi, &flappingConfig2.Phi)

PARAM_GROUP_STOP(ctrlLQR)