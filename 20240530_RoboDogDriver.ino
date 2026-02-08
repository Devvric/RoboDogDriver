#define F_CPU 16000000L // Clock Speed 16 Mhz
//#include <Servo.h>

#include <math.h>
#include "libs/IK/geometry.h"
#include "libs/IK/leg.h"
#include "def.h"
#include "config.h"
#include "config_small.h"
#include "libs/IK/IK_simple.h"  // TODO this is for small dog only!!!
#include "libs/planner/planner.h"
#include "libs/balance/balance.h"
#include "libs/gait/gait.h"
#include "libs/HAL_body/HAL_body.h"





unsigned long currentTime;
unsigned long previousTime;
unsigned long loopTime;

unsigned long serviceCurrentTime;

unsigned long servicePreviousTime;
unsigned long serviceLoopTime;

unsigned long serviceFastPreviousTime;
unsigned long serviceFastLoopTime;

bool HALEnabled = true;

// Gait
uint16_t ticksPerGaitItem    = 0;
uint16_t ticksToNextGaitItem = 0;
uint8_t  currentGait         = 0;
uint8_t  nextGait            = 0;
double   gaitItemProgress    = 0;
double   gaitProgress[]      = {0, 0, 0, 0};

transition bodyTransition;
transitionParameters bodyTransitionParams = {{0,0,0}, {0,0,0}, 0};

//Move
moveVector vector = {
  {0, 0, 0},
  {0, 0, 0}
};

//Failsafe
bool FS_FAIL = false;
uint8_t FS_WS_count = 0;

// HAL
figure body = {
  {  0,  0,  0},
  {  0,  0,  0}
};

IK ikLegLF(legs[LEGLF], body);
IK ikLegRF(legs[LEGRF], body);
IK ikLegLH(legs[LEGLH], body);
IK ikLegRH(legs[LEGRH], body);

/* We need predict future position of legs/body */
planner walkPlanner(
  vector,
  body,
  legs[LEGLF],
  legs[LEGRF],
  legs[LEGLH],
  legs[LEGRH]
);

/* and balance it someway */
balance bodyBalance(
  balanceOffset,
  body,
  legs[LEGLF],
  legs[LEGRF],
  legs[LEGLH],
  legs[LEGRH]
);

HAL_body bodyUpdate(vector, body, legs);

void setup()
{
  Serial.begin(9600);
  delay(100);

  initSettings();
  delay(100);
  
  initHAL();
  delay(100);
  
  initGait();
  delay(100);
  
  

  mainLoopReady = true;
}

void loop()
{
  currentTime = micros();
  if (mainLoopReady && serviceLoopReady && currentTime - previousTime >= LOOP_TIME) {
    previousTime = currentTime;

    updateFailsafe();
    updateGait();
    updateHAL();
    doHAL();

    //updateWiFi();
    

    FS_WS_count++;

    loopTime = micros() - currentTime;
    if (loopTime > LOOP_TIME) {
      Serial.print("WARNING! Increase LOOP_TIME: ");
      Serial.println(loopTime);
    }
  }
}

  


