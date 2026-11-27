/*
 * ============================================================
 * UCAS Motion Controller v1.4
 * PAIRED Y-DRIVER MODE + Speed-set command + Solenoid valve
 * Arduino Due + TMC2209
 * ============================================================
 *
 * Changes from v1.3:
 *   1. <S X<speed> A<accel>>  — set per-axis max speed and acceleration
 *      at runtime from the Python GUI (Settings → Speed tab).
 *      Format matches what the GUI sends:
 *        <S X4000 A2000>  sets X max speed to 4000 steps/s, accel 2000.
 *        <S Y1500 A10000>, <S Z6000 A3000>, <S P6000 A3000>, etc.
 *      Replies <ok>.
 *
 *   2. <VALVE 1>  opens the solenoid valve (energizes relay at D4).
 *      <VALVE 0>  closes the solenoid valve (de-energizes relay).
 *      Replies <ok> with the new state echoed.
 *
 *      Hardware: relay module on digital pin D4.
 *      The relay is normally OPEN → solenoid normally de-energized
 *      → valve normally CLOSED (spring return).
 *      Pin HIGH → relay contacts close → current to solenoid → valve OPEN.
 *      Pin LOW  → relay de-energized          → valve CLOSED.
 *      If your relay module is active-LOW, change VALVE_OPEN_SIGNAL and
 *      VALVE_CLOSE_SIGNAL below.
 *
 * All other command grammar is unchanged from v1.3:
 *   <?>, <V>, <D>, <M X100 Y200 Z-50 P20>
 *
 * Motion is RELATIVE.
 * ============================================================
 */

#include <TMCStepper.h>
#include <AccelStepper.h>
#include <string.h>
#include <stdlib.h>


// ============================================================
// VERSION
// ============================================================

#define FIRMWARE_VERSION "UCAS_v1.4_PAIRED_Y_VALVE"


// ============================================================
// STEP / DIR PINS
// ============================================================

#define X_STEP_PIN 23
#define X_DIR_PIN  24

#define Y_STEP_PIN 27
#define Y_DIR_PIN  29

#define Z_STEP_PIN 32
#define Z_DIR_PIN  33

#define P_STEP_PIN 36
#define P_DIR_PIN  37


// ============================================================
// SOLENOID VALVE (via relay)
// ============================================================

#define VALVE_PIN 4

// Change these two if your relay module is active-LOW.
// Convention here: HIGH = relay energized = solenoid valve OPEN.
#define VALVE_OPEN_SIGNAL  HIGH
#define VALVE_CLOSE_SIGNAL LOW

bool valveIsOpen = false;   // tracked state, mirrored to Python


// ============================================================
// TMC SETTINGS
// ============================================================

#define R_SENSE 0.11f
#define DRIVER_BAUD 115200

#define DRIVER_SERIAL_Y Serial1
#define DRIVER_SERIAL_P Serial2


// ============================================================
// PAIRED Y ADDRESS
// ============================================================

#define Y_PAIR_ADDRESS 0b00
#define P_ADDRESS      0b00


// ============================================================
// TMC OBJECTS
// ============================================================

TMC2209Stepper driverYPair(
    &DRIVER_SERIAL_Y,
    R_SENSE,
    Y_PAIR_ADDRESS
);

TMC2209Stepper driverP(
    &DRIVER_SERIAL_P,
    R_SENSE,
    P_ADDRESS
);


// ============================================================
// STEPPERS
// ============================================================

AccelStepper stepperX(
    AccelStepper::DRIVER,
    X_STEP_PIN,
    X_DIR_PIN
);

AccelStepper stepperY(
    AccelStepper::DRIVER,
    Y_STEP_PIN,
    Y_DIR_PIN
);

AccelStepper stepperZ(
    AccelStepper::DRIVER,
    Z_STEP_PIN,
    Z_DIR_PIN
);

AccelStepper stepperP(
    AccelStepper::DRIVER,
    P_STEP_PIN,
    P_DIR_PIN
);


// ============================================================
// SPEED / ACCELERATION  (defaults — overridden by <S ...> at runtime)
// ============================================================

#define MAX_SPEED_X 600.0
#define ACCEL_X     500.0

#define MAX_SPEED_Y 1500.0
#define ACCEL_Y     10000.0

#define MAX_SPEED_Z 6000.0
#define ACCEL_Z     3000.0

#define MAX_SPEED_P 6000.0
#define ACCEL_P     3000.0


// ============================================================
// CURRENT / MICROSTEPS
// ============================================================

#define Y_CURRENT_MA 900
#define Y_MICROSTEPS 16

#define P_CURRENT_MA 500
#define P_MICROSTEPS 4


// ============================================================
// STARTUP
// ============================================================

#define TMC_POWER_DELAY_MS 3000

#define Y_CONFIG_PASSES 5
#define Y_CONFIG_PASS_DELAY_MS 500


// ============================================================
// COMMAND BUFFER
// ============================================================

const byte NUM_CHARS = 96;

char receivedChars[NUM_CHARS];
char tempChars[NUM_CHARS];

bool newData = false;


// ============================================================
// CONFIGURE PAIRED Y
// ============================================================

void configureYPair()
{
    driverYPair.begin();
    delay(50);

    driverYPair.toff(5);
    delay(30);

    driverYPair.blank_time(24);
    delay(30);

    driverYPair.mstep_reg_select(true);
    delay(30);

    driverYPair.rms_current(Y_CURRENT_MA);
    delay(30);

    driverYPair.microsteps(Y_MICROSTEPS);
    delay(30);

    driverYPair.intpol(true);
    delay(30);

    driverYPair.pwm_autoscale(true);
    delay(30);

    driverYPair.TCOOLTHRS(0xFFFFF);
    delay(30);

    driverYPair.en_spreadCycle(true);
    delay(100);
}


void initializeYPair()
{
    Serial.println("<Y_PAIR_INIT_BEGIN>");

    for (int pass = 1; pass <= Y_CONFIG_PASSES; pass++)
    {
        Serial.print("<Y_PAIR_CONFIG_PASS=");
        Serial.print(pass);
        Serial.println(">");

        configureYPair();

        Serial.println("<Y_PAIR_WRITE_DONE>");
        delay(Y_CONFIG_PASS_DELAY_MS);
    }

    Serial.println("<Y_PAIR_INIT_COMPLETE>");
}


void configureP()
{
    driverP.begin();
    delay(50);
    driverP.toff(5);
    delay(20);
    driverP.blank_time(24);
    delay(20);
    driverP.mstep_reg_select(true);
    delay(20);
    driverP.rms_current(P_CURRENT_MA);
    delay(20);
    driverP.microsteps(P_MICROSTEPS);
    delay(20);
    driverP.intpol(true);
    delay(20);
    driverP.pwm_autoscale(true);
    delay(20);
    driverP.en_spreadCycle(true);
    delay(100);
}


// ============================================================
// STEPPER SETUP
// ============================================================

void setupStepper(
    AccelStepper &stepper,
    float maxSpeed,
    float acceleration,
    bool invertDirection
)
{
    stepper.setMaxSpeed(maxSpeed);
    stepper.setAcceleration(acceleration);
    stepper.setMinPulseWidth(20);
    stepper.setPinsInverted(invertDirection, false, false);
}


// ============================================================
// SOLENOID VALVE
// ============================================================

void valveSetOpen(bool open)
{
    if (open)
    {
        digitalWrite(VALVE_PIN, VALVE_OPEN_SIGNAL);
        valveIsOpen = true;
    }
    else
    {
        digitalWrite(VALVE_PIN, VALVE_CLOSE_SIGNAL);
        valveIsOpen = false;
    }
}


// ============================================================
// VERSION
// ============================================================

void printVersion()
{
    Serial.print("<");
    Serial.print(FIRMWARE_VERSION);
    Serial.println(">");

    Serial.println("<Y_MODE=PAIRED>");
    Serial.println("<Y1_Y2_UART_ADDRESS=0>");
    Serial.println("<Y1_Y2_UART_BUS=Serial1>");

    Serial.print("<Y_TARGET_MICROSTEPS=");
    Serial.print(Y_MICROSTEPS);
    Serial.println(">");

    Serial.print("<Y_TARGET_CURRENT=");
    Serial.print(Y_CURRENT_MA);
    Serial.println("mA>");

    Serial.println("<Y_UART_READBACK=DISABLED>");

    Serial.print("<VALVE_PIN=");
    Serial.print(VALVE_PIN);
    Serial.println(">");

    Serial.print("<VALVE_STATE=");
    Serial.print(valveIsOpen ? "OPEN" : "CLOSED");
    Serial.println(">");

    Serial.println("<ready>");
}


// ============================================================
// DIAGNOSTIC
// ============================================================

void printDiagnostics()
{
    Serial.println("<Y_DIAG_BEGIN>");
    Serial.println("<Y_MODE=PAIRED>");
    Serial.println("<Y1_Y2_ADDRESS=0>");
    Serial.println("<Y1_Y2_MS1=GND>");
    Serial.println("<Y1_Y2_MS2=GND>");

    Serial.print("<Y_COMMAND_MICROSTEPS=");
    Serial.print(Y_MICROSTEPS);
    Serial.println(">");

    Serial.print("<Y_COMMAND_CURRENT=");
    Serial.print(Y_CURRENT_MA);
    Serial.println("mA>");

    Serial.println("<Y_UART_READBACK=NOT_USED>");

    Serial.print("<X_MAX_SPEED=");
    Serial.print(stepperX.maxSpeed());
    Serial.println(">");
    Serial.print("<Y_MAX_SPEED=");
    Serial.print(stepperY.maxSpeed());
    Serial.println(">");
    Serial.print("<Z_MAX_SPEED=");
    Serial.print(stepperZ.maxSpeed());
    Serial.println(">");
    Serial.print("<P_MAX_SPEED=");
    Serial.print(stepperP.maxSpeed());
    Serial.println(">");

    Serial.print("<VALVE_STATE=");
    Serial.print(valveIsOpen ? "OPEN" : "CLOSED");
    Serial.println(">");

    Serial.println("<Y_DIAG_END>");
}


// ============================================================
// RECEIVE COMMAND
// ============================================================

void receiveCommand()
{
    static bool receiving = false;
    static byte index = 0;

    const char START_MARKER = '<';
    const char END_MARKER = '>';

    while (Serial.available() > 0 && !newData)
    {
        char c = Serial.read();

        if (receiving)
        {
            if (c != END_MARKER)
            {
                receivedChars[index] = c;
                index++;

                if (index >= NUM_CHARS)
                {
                    index = NUM_CHARS - 1;
                }
            }
            else
            {
                receivedChars[index] = '\0';
                receiving = false;
                index = 0;
                newData = true;
            }
        }
        else if (c == START_MARKER)
        {
            receiving = true;
        }
    }
}


// ============================================================
// HELPERS
// ============================================================

AccelStepper* axisToStepper(char axis)
{
    switch (axis)
    {
        case 'X': return &stepperX;
        case 'Y': return &stepperY;
        case 'Z': return &stepperZ;
        case 'P': return &stepperP;
        default : return NULL;
    }
}


// ============================================================
// SPEED COMMAND:  <S X<speed> Y<speed> Z<speed> P<speed> A<accel>>
// Any combination of axis letters is allowed. A<accel> (if present)
// applies to all axes named in the same command.
// ============================================================

void handleSpeedCommand()
{
    // At entry, strtok has already consumed the leading "S" token.
    // Parse remaining tokens.
    char axes[4];
    long speeds[4];
    int  nAxes = 0;
    long accel = -1;

    char *token = strtok(NULL, " ");

    while (token != NULL)
    {
        char c = token[0];
        long v = atol(token + 1);

        if (c == 'X' || c == 'Y' || c == 'Z' || c == 'P')
        {
            if (nAxes < 4)
            {
                axes[nAxes]   = c;
                speeds[nAxes] = v;
                nAxes++;
            }
        }
        else if (c == 'A')
        {
            accel = v;
        }

        token = strtok(NULL, " ");
    }

    for (int i = 0; i < nAxes; i++)
    {
        AccelStepper *s = axisToStepper(axes[i]);
        if (s == NULL) continue;

        if (speeds[i] > 0)
        {
            s->setMaxSpeed((float)speeds[i]);
        }
        if (accel > 0)
        {
            s->setAcceleration((float)accel);
        }
    }

    Serial.println("<ok>");
}


// ============================================================
// VALVE COMMAND:  <VALVE 0>  or  <VALVE 1>
// ============================================================

void handleValveCommand()
{
    char *token = strtok(NULL, " ");

    if (token == NULL)
    {
        Serial.println("<err valve_needs_arg>");
        return;
    }

    long v = atol(token);

    if (v != 0 && v != 1)
    {
        Serial.println("<err valve_bad_arg>");
        return;
    }

    valveSetOpen(v == 1);

    Serial.print("<VALVE_STATE=");
    Serial.print(valveIsOpen ? "OPEN" : "CLOSED");
    Serial.println(">");

    Serial.println("<ok>");
}


// ============================================================
// MOTION COMMAND:  <M X100 Y200 Z-50 P20>
// ============================================================

void handleMotionCommand()
{
    long dx = 0, dy = 0, dz = 0, dp = 0;
    bool moveRequested = false;

    char *token = strtok(NULL, " ");

    while (token != NULL)
    {
        char axis  = token[0];
        long value = atol(token + 1);

        switch (axis)
        {
            case 'X': dx = value; moveRequested = true; break;
            case 'Y': dy = value; moveRequested = true; break;
            case 'Z': dz = value; moveRequested = true; break;
            case 'P': dp = value; moveRequested = true; break;
            default:
                Serial.println("<err bad_axis>");
                return;
        }

        token = strtok(NULL, " ");
    }

    if (!moveRequested)
    {
        Serial.println("<ok>");
        return;
    }

    stepperX.move(dx);
    stepperY.move(dy);
    stepperZ.move(dz);
    stepperP.move(dp);

    while (
        stepperX.distanceToGo() != 0 ||
        stepperY.distanceToGo() != 0 ||
        stepperZ.distanceToGo() != 0 ||
        stepperP.distanceToGo() != 0
    )
    {
        stepperX.run();
        stepperY.run();
        stepperZ.run();
        stepperP.run();
    }

    Serial.println("<ok>");
}


// ============================================================
// PROCESS COMMAND
// ============================================================

void processCommand()
{
    strcpy(tempChars, receivedChars);

    // ---- Full-match simple commands ----
    if (strcmp(tempChars, "?") == 0) { Serial.println("<ready>"); return; }
    if (strcmp(tempChars, "V") == 0) { printVersion();      return; }
    if (strcmp(tempChars, "D") == 0) { printDiagnostics();  return; }

    // ---- Multi-token commands: dispatch on first word ----
    char *token = strtok(tempChars, " ");
    if (token == NULL)
    {
        Serial.println("<err empty>");
        return;
    }

    if (strcmp(token, "VALVE") == 0) { handleValveCommand();  return; }
    if (strcmp(token, "S")     == 0) { handleSpeedCommand();  return; }
    if (strcmp(token, "M")     == 0) { handleMotionCommand(); return; }

    Serial.println("<err unknown_cmd>");
}


// ============================================================
// SETUP
// ============================================================

void setup()
{
    // USB serial
    Serial.begin(115200);
    unsigned long start = millis();
    while (!Serial && millis() - start < 3000) {}

    Serial.println();
    Serial.println("<UCAS_START_v1.4>");

    // Solenoid valve: start CLOSED (safe default)
    pinMode(VALVE_PIN, OUTPUT);
    digitalWrite(VALVE_PIN, VALVE_CLOSE_SIGNAL);
    valveIsOpen = false;
    Serial.println("<VALVE_INIT=CLOSED>");

    // Steppers
    setupStepper(stepperX, MAX_SPEED_X, ACCEL_X, false);
    setupStepper(stepperY, MAX_SPEED_Y, ACCEL_Y, false);
    setupStepper(stepperZ, MAX_SPEED_Z, ACCEL_Z, false);
    setupStepper(stepperP, MAX_SPEED_P, ACCEL_P, true);

    // UART to drivers
    DRIVER_SERIAL_Y.begin(DRIVER_BAUD);
    DRIVER_SERIAL_P.begin(DRIVER_BAUD);
    Serial.println("<UART_STARTED>");

    Serial.println("<TMC_POWER_STABILIZE>");
    delay(TMC_POWER_DELAY_MS);

    // Paired Y init
    initializeYPair();

    // P is left on STEP/DIR by default — uncomment to configure UART:
    // configureP();

    Serial.println("<ready>");
}


// ============================================================
// LOOP
// ============================================================

void loop()
{
    receiveCommand();

    if (newData)
    {
        processCommand();
        newData = false;
    }
}
