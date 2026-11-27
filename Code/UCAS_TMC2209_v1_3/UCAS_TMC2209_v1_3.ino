/*
 * ============================================================
 * UCAS Motion Controller v1.3
 * PAIRED Y-DRIVER MODE
 * Arduino Due + TMC2209
 * ============================================================
 *
 * Y1 and Y2:
 *
 *   STEP = D27 shared
 *   DIR  = D29 shared
 *   UART = Serial1 shared
 *   UART address = 0 for BOTH
 *   MS1 = GND for BOTH
 *   MS2 = GND for BOTH
 *
 * IMPORTANT:
 *
 * Y1 and Y2 are treated as ONE logical driver.
 *
 * UART writes are sent to both simultaneously.
 * UART READBACK IS NOT USED because both drivers have
 * the same address and would answer simultaneously.
 *
 * X and Z UART must be disconnected from Serial1.
 * X/Z still operate normally through STEP/DIR.
 *
 * P keeps Serial2.
 *
 * Commands:
 *
 *   <?>
 *   <V>
 *   <D>
 *
 *   <M X100>
 *   <M Y100>
 *   <M Z100>
 *   <M P100>
 *
 *   <M X100 Y200 Z-50 P20>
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

#define FIRMWARE_VERSION "UCAS_v1.3_PAIRED_Y"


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
// TMC SETTINGS
// ============================================================

#define R_SENSE 0.11f
#define DRIVER_BAUD 115200

#define DRIVER_SERIAL_Y Serial1
#define DRIVER_SERIAL_P Serial2


// ============================================================
// PAIRED Y ADDRESS
//
// BOTH Y1 and Y2:
// MS1 = GND
// MS2 = GND
// address = 0
// ============================================================

#define Y_PAIR_ADDRESS 0b00

#define P_ADDRESS 0b00


// ============================================================
// TMC OBJECTS
//
// driverYPair represents BOTH Y1 and Y2.
//
// Any UART write sent through this object is received
// by both Y drivers.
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
// SPEED / ACCELERATION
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

// Send complete Y configuration several times.
// Since there is no readback, this gives both drivers
// several opportunities to receive the same configuration.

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
    /*
     * IMPORTANT:
     *
     * There are physically TWO TMC2209 drivers listening
     * to address 0.
     *
     * We only WRITE.
     *
     * Do not call:
     *
     *   test_connection()
     *   IOIN()
     *   CHOPCONF()
     *
     * because both devices could answer simultaneously.
     */

    driverYPair.begin();
    delay(50);

    driverYPair.toff(5);
    delay(30);

    driverYPair.blank_time(24);
    delay(30);

    // Select UART-controlled microstep resolution.
    driverYPair.mstep_reg_select(true);
    delay(30);

    // Same current for both Y motors.
    driverYPair.rms_current(Y_CURRENT_MA);
    delay(30);

    // Same microstep resolution.
    driverYPair.microsteps(Y_MICROSTEPS);
    delay(30);

    driverYPair.intpol(true);
    delay(30);

    driverYPair.pwm_autoscale(true);
    delay(30);

    driverYPair.TCOOLTHRS(0xFFFFF);
    delay(30);

    // SpreadCycle
    driverYPair.en_spreadCycle(true);
    delay(100);
}


// ============================================================
// MULTIPLE Y CONFIGURATION PASSES
// ============================================================

void initializeYPair()
{
    Serial.println("<Y_PAIR_INIT_BEGIN>");


    for (
        int pass = 1;
        pass <= Y_CONFIG_PASSES;
        pass++
    )
    {
        Serial.print("<Y_PAIR_CONFIG_PASS=");
        Serial.print(pass);
        Serial.println(">");


        configureYPair();


        Serial.println("<Y_PAIR_WRITE_DONE>");


        delay(
            Y_CONFIG_PASS_DELAY_MS
        );
    }


    Serial.println("<Y_PAIR_INIT_COMPLETE>");
}


// ============================================================
// OPTIONAL P CONFIGURATION
//
// For now P UART initialization is kept separate.
//
// If P was previously operating satisfactorily through
// STEP/DIR, this function can remain unused.
// ============================================================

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

    stepper.setPinsInverted(
        invertDirection,
        false,
        false
    );
}


// ============================================================
// VERSION
// ============================================================

void printVersion()
{
    Serial.print("<");
    Serial.print(FIRMWARE_VERSION);
    Serial.println(">");

    Serial.println(
        "<Y_MODE=PAIRED>"
    );

    Serial.println(
        "<Y1_Y2_UART_ADDRESS=0>"
    );

    Serial.println(
        "<Y1_Y2_UART_BUS=Serial1>"
    );

    Serial.print(
        "<Y_TARGET_MICROSTEPS="
    );

    Serial.print(
        Y_MICROSTEPS
    );

    Serial.println(">");

    Serial.print(
        "<Y_TARGET_CURRENT="
    );

    Serial.print(
        Y_CURRENT_MA
    );

    Serial.println("mA>");

    Serial.println(
        "<Y_UART_READBACK=DISABLED>"
    );

    Serial.println(
        "<ready>"
    );
}


// ============================================================
// DIAGNOSTIC
// ============================================================

void printDiagnostics()
{
    /*
     * We deliberately DO NOT read the TMC2209 registers.
     *
     * Both Y drivers now have the same address.
     */

    Serial.println(
        "<Y_DIAG_BEGIN>"
    );

    Serial.println(
        "<Y_MODE=PAIRED>"
    );

    Serial.println(
        "<Y1_Y2_ADDRESS=0>"
    );

    Serial.println(
        "<Y1_Y2_MS1=GND>"
    );

    Serial.println(
        "<Y1_Y2_MS2=GND>"
    );

    Serial.print(
        "<Y_COMMAND_MICROSTEPS="
    );

    Serial.print(
        Y_MICROSTEPS
    );

    Serial.println(">");

    Serial.print(
        "<Y_COMMAND_CURRENT="
    );

    Serial.print(
        Y_CURRENT_MA
    );

    Serial.println("mA>");

    Serial.println(
        "<Y_UART_READBACK=NOT_USED>"
    );

    Serial.println(
        "<Y_DIAG_END>"
    );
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


    while (
        Serial.available() > 0 &&
        !newData
    )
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
// MOTION
// ============================================================

void runMotion(
    long dx,
    long dy,
    long dz,
    long dp
)
{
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
}


// ============================================================
// PROCESS COMMAND
// ============================================================

void processCommand()
{
    strcpy(
        tempChars,
        receivedChars
    );


    // --------------------------------------------------------
    // PING
    // --------------------------------------------------------

    if (
        strcmp(
            tempChars,
            "?"
        ) == 0
    )
    {
        Serial.println("<ready>");

        return;
    }


    // --------------------------------------------------------
    // VERSION
    // --------------------------------------------------------

    if (
        strcmp(
            tempChars,
            "V"
        ) == 0
    )
    {
        printVersion();

        return;
    }


    // --------------------------------------------------------
    // DIAGNOSTIC
    // --------------------------------------------------------

    if (
        strcmp(
            tempChars,
            "D"
        ) == 0
    )
    {
        printDiagnostics();

        return;
    }


    // --------------------------------------------------------
    // MOTION
    // --------------------------------------------------------

    long dx = 0;
    long dy = 0;
    long dz = 0;
    long dp = 0;

    bool moveRequested = false;


    char *token =
        strtok(
            tempChars,
            " "
        );


    if (
        token == NULL ||
        strcmp(
            token,
            "M"
        ) != 0
    )
    {
        Serial.println(
            "<err unknown_cmd>"
        );

        return;
    }


    token =
        strtok(
            NULL,
            " "
        );


    while (token != NULL)
    {
        char axis = token[0];

        long value =
            atol(token + 1);


        switch (axis)
        {
            case 'X':

                dx = value;

                moveRequested = true;

                break;


            case 'Y':

                dy = value;

                moveRequested = true;

                break;


            case 'Z':

                dz = value;

                moveRequested = true;

                break;


            case 'P':

                dp = value;

                moveRequested = true;

                break;


            default:

                Serial.println(
                    "<err bad_axis>"
                );

                return;
        }


        token =
            strtok(
                NULL,
                " "
        );
    }


    if (!moveRequested)
    {
        Serial.println("<ok>");

        return;
    }


    /*
     * Pure STEP/DIR motion.
     *
     * NO UART ACCESS DURING MOTION.
     */

    runMotion(
        dx,
        dy,
        dz,
        dp
    );


    Serial.println("<ok>");
}


// ============================================================
// SETUP
// ============================================================

void setup()
{
    // --------------------------------------------------------
    // USB SERIAL
    // --------------------------------------------------------

    Serial.begin(115200);


    unsigned long start =
        millis();


    while (
        !Serial &&
        millis() - start < 3000
    )
    {
    }


    Serial.println();

    Serial.println(
        "<UCAS_START_v1.3>"
    );


    // --------------------------------------------------------
    // STEPPERS
    // --------------------------------------------------------

    setupStepper(
        stepperX,
        MAX_SPEED_X,
        ACCEL_X,
        false
    );


    setupStepper(
        stepperY,
        MAX_SPEED_Y,
        ACCEL_Y,
        false
    );


    setupStepper(
        stepperZ,
        MAX_SPEED_Z,
        ACCEL_Z,
        false
    );


    setupStepper(
        stepperP,
        MAX_SPEED_P,
        ACCEL_P,
        true
    );


    // --------------------------------------------------------
    // UART
    // --------------------------------------------------------

    DRIVER_SERIAL_Y.begin(
        DRIVER_BAUD
    );


    DRIVER_SERIAL_P.begin(
        DRIVER_BAUD
    );


    Serial.println(
        "<UART_STARTED>"
    );


    // --------------------------------------------------------
    // WAIT FOR TMC POWER
    // --------------------------------------------------------

    Serial.println(
        "<TMC_POWER_STABILIZE>"
    );


    delay(
        TMC_POWER_DELAY_MS
    );


    // --------------------------------------------------------
    // PAIRED Y INITIALIZATION
    // --------------------------------------------------------

    initializeYPair();


    // --------------------------------------------------------
    // P
    //
    // Leave this disabled initially.
    // P continues operating through STEP/DIR.
    // --------------------------------------------------------

    // configureP();


    // --------------------------------------------------------
    // READY
    // --------------------------------------------------------

    Serial.println(
        "<ready>"
    );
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