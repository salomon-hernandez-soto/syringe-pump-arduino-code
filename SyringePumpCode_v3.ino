#include <AccelStepper.h>

/* ---------------------------------------------------------
   USER-CONFIGURABLE GLOBAL VARIABLES
--------------------------------------------------------- */

// Syringe geometry (CHANGE THESE for your own hardware)
float syringeDiameter_mm = 19.2;         // inside diameter of syringe barrel (mm) (15 for 10 mL syringe, 19.2 for 20 mL syringe)
float leadScrewPitch_mm = 2.0;           // linear motion per full revolution of screw
float microstepSetting = 4.0;           // 1/4 microstepping used
float stepsPerRev = 200.0;               // standard NEMA17 = 200 full steps/rev

// Flow rate variable (updated from potentiometer)
float commandedFlow_mL_min = 0.0;

// Pins
const int stepPin = 2;
const int dirPin  = 3;

const int buttonPin = 4;       // latching on/off button
const int limitPin  = 5;       // limit switch

const int ledR = 6;
const int ledG = 7;
const int ledB = 8;

const int manualFwdPin = 9;    // manual forward jog
const int manualRevPin = 10;   // manual reverse jog

const int potPin = A0;         // potentiometer input

// System state
bool pumpRunning = false;
bool syringeEmpty = false;

// Timing for serial print throttling
unsigned long lastSerialTime = 0;
unsigned long serialInterval = 500; // print 2 times/second max

// Stepper driver configuration
AccelStepper stepper(AccelStepper::DRIVER, stepPin, dirPin);

// Precomputed constants
float mmPerStep = 0.0;
float mL_per_mm = 0.0;

/* ---------------------------------------------------------
   SETUP
--------------------------------------------------------- */
void setup() {
  Serial.begin(9600);

  pinMode(buttonPin, INPUT_PULLUP);
  pinMode(limitPin, INPUT_PULLUP);

  pinMode(manualFwdPin, INPUT_PULLUP);
  pinMode(manualRevPin, INPUT_PULLUP);

  pinMode(ledR, OUTPUT);
  pinMode(ledG, OUTPUT);
  pinMode(ledB, OUTPUT);

  stepper.setMaxSpeed(1000);

  // Precompute syringe geometry
  float radius_mm = syringeDiameter_mm / 2.0;
  float area_mm2 = 3.14159265 * radius_mm * radius_mm;

  mL_per_mm = area_mm2 / 1000.0;

  float stepsPerMM = (stepsPerRev * microstepSetting) / leadScrewPitch_mm;
  mmPerStep = 1.0 / stepsPerMM;
}

/* ---------------------------------------------------------
   UPDATE SYSTEM STATE LIGHTS
--------------------------------------------------------- */
void updateLEDs() {
  if (syringeEmpty) {
    // Syringe is empty = RED
    digitalWrite(ledR, HIGH);
    digitalWrite(ledG, LOW);
    digitalWrite(ledB, LOW);
  }
  else if (pumpRunning) {
    // Pump is running = GREEN
    digitalWrite(ledR, LOW);
    digitalWrite(ledG, HIGH);
    digitalWrite(ledB, LOW);
  }
  else {
    // Paused = YELLOW
    digitalWrite(ledR, HIGH);
    digitalWrite(ledG, HIGH);
    digitalWrite(ledB, LOW);
  }
}

/* ---------------------------------------------------------
   LOOP
--------------------------------------------------------- */
void loop() {
  bool limitPressed = (digitalRead(limitPin) == LOW);
  /* ----------------------------------------
     EMPTY SYRINGE CHECK AND RESET OPERATION
  -------------------------------------------*/

  if (syringeEmpty) {
  pumpRunning = false;
  bool paused = (digitalRead(buttonPin) == HIGH);

  // Ensure latching button is in paused position (not latched)
  if (paused) {
    // Only allow manual BACKWARD motion
    bool jogRev = (digitalRead(manualRevPin) == LOW);

    if (jogRev) {
      stepper.setSpeed(-1000);   // safe retract speed
      stepper.runSpeed();
    } else {
      stepper.setSpeed(0);
      stepper.runSpeed();
    }

    // Check if limit switch has been released
    if (!limitPressed) {
      syringeEmpty = false;
    }
  }
  updateLEDs();
  
  // Skip the rest of loop while empty
  return;
  }

  /* -----------------------------
     LIMIT SWITCH CHECK
  ----------------------------- */

  // Limit switch is normally open (NO), so a LOW reading means switch is pressed, meaning empty syringe
  if (!syringeEmpty && limitPressed) {
  syringeEmpty = true;
  pumpRunning = false;
  }

  /* -----------------------------
     LATCHING BUTTON TOGGLE
  ----------------------------- */
  bool buttonState = digitalRead(buttonPin);

  // Start running the pump if the latching button is pressed and the syringe is not empty
  pumpRunning = (buttonState == LOW && !syringeEmpty);

  updateLEDs();

  /* -----------------------------
     READ POTENTIOMETER
  ----------------------------- */
  int potValue = analogRead(potPin);
  float flowMax = 5.0;
  float rawFlow = (potValue / 1023.0) * flowMax;
  commandedFlow_mL_min = round(round(rawFlow * 20) / 10.0)/2.0;

  /* ---------------------------------------------------------
     MANUAL JOG CONTROL (only when PAUSED, does NOT work when empty)
  --------------------------------------------------------- */
  if (!pumpRunning && !syringeEmpty) {
    bool jogFwd = (digitalRead(manualFwdPin) == LOW);
    bool jogRev = (digitalRead(manualRevPin) == LOW);

    if (jogFwd) {
      stepper.setSpeed(+1000);   // forward
      stepper.runSpeed();
      return;
    }
    else if (jogRev) {
        stepper.setSpeed(-1000); // reverse
        stepper.runSpeed();
        return;
    } else {
      stepper.setSpeed(0);
      stepper.runSpeed();
      return;
    }
  }

  /* ---------------------------------------------------------
     NORMAL AUTOMATIC PUMP OPERATION
  --------------------------------------------------------- */

  // If the pump is not running or the syringe is empty, don't run the motor
  if (!pumpRunning || syringeEmpty) {
    stepper.setSpeed(0);
    stepper.runSpeed();
    return;
  }

  // Finds steps per second needed for the motor to match the commanded flow rate
  float mmPerMin = commandedFlow_mL_min / mL_per_mm;
  float mmPerSec = mmPerMin / 60.0;
  float stepsPerSec = mmPerSec / mmPerStep;

  // Limits the steps per second to between 0 and 1000 (max speed)
  if (stepsPerSec > 1000) stepsPerSec = 1000;
  if (stepsPerSec < 0) stepsPerSec = 0;

  stepper.setSpeed(stepsPerSec);
  stepper.runSpeed();

  // Print flow rate every half-second
  if (millis() - lastSerialTime >= serialInterval) {
    Serial.print("Flow Rate (mL/min): ");
    Serial.println(commandedFlow_mL_min, 1);
    lastSerialTime = millis();
  }
}
