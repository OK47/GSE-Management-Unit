#ifndef KJO_GPIO_H
#define KJO_GPIO_H

//
//    Ken Overton
//    GPIO subsystem  --  expansion I/O and relay driver
//
//    Pin assignments for the Adafruit MCP23X17 16-bit GPIO expander (I2C),
//    and the Relay class that wraps an expander output pin to drive
//    buzzer and relay loads with optional timed operation.
//

#include <Arduino.h>
#include <Adafruit_MCP23X17.h>

// --- MCP23X17 expansion GPIO pin assignments ----------------------------------
// Port A pins (0-7)
constexpr uint8_t BUTTON_A_EIO =  3;   // Port A, pin A3  --  display button A
constexpr uint8_t BUTTON_B_EIO =  4;   // Port A, pin A4  --  display button B
constexpr uint8_t BUTTON_C_EIO =  5;   // Port A, pin A5  --  display button C
// A6 free -- was BUZZER_EIO. GSEMU has no buzzer: it lives in a closed case,
// making any buzzer both hard to hear at a distance and easily confused with
// EMU's buzzer, the system's only audible alarm. Removed 2026-08-26.

// Port B pins (8-15)
constexpr uint8_t AUX_IO_1_EIO =  8;   // Port B, pin B0  --  AUX connector 1, I/O 1
constexpr uint8_t AUX_IO_2_EIO =  9;   // Port B, pin B1  --  AUX connector 1, I/O 2
constexpr uint8_t AUX_IO_3_EIO = 10;   // Port B, pin B2  --  AUX connector 2, I/O 3
constexpr uint8_t AUX_IO_4_EIO = 11;   // Port B, pin B3  --  AUX connector 2, I/O 4
constexpr uint8_t AUX_IO_5_EIO = 12;   // Port B, pin B4  --  AUX connector 3, I/O 5
constexpr uint8_t AUX_IO_6_EIO = 13;   // Port B, pin B5  --  AUX connector 3, I/O 6

// --- AUX 1: GSEMU<->EMU link-disconnect sense --------------------------------
// The wired Fill-valve command/status handshake once carried on these two
// pins has been retired in favor of CAN-orchestrated fill control (see
// docs/superpowers/plans/2026-07-11-gsemu-can-integration.md). AUX_IO_1 is
// repurposed as a link-disconnect sense line, using the same ground-reference
// technique the retired RELEASE_STATE_EIO used to use: wired to EMU chassis
// GND, so a physical disconnect is detected instantly and independently of
// any CAN bus traffic or timeout logic.
//
// I/O 1 — GSEMU<->EMU link sense (GSEMU INPUT_PULLUP <- EMU GND):
//   LOW  = umbilical connector is physically connected.
//   HIGH = umbilical connector has separated (INPUT_PULLUP floats HIGH).
constexpr uint8_t GSEMU_LINK_SENSE_EIO  = AUX_IO_1_EIO;

// AUX_IO_2 (formerly FILL_VALVE_STATUS_EIO) is currently unused.

// --- AUX 2: Umbilical quick-release sense (GSEMU ← EMU) ----------------------
//
// The QR release command has moved to CAN (CAN_QR_RELEASE, fire-and-forget --
// see KJO_QR_Slave.h); AUX connector 2's former CMD pin (I/O 3) is repurposed
// as GSEMU's own local QR connection-sense line, mirroring EMU's QR_SENSE_EIO.
// Kept as a dedicated wire (not CAN) so it works even without a live CAN link.
//
// I/O 3 — QR sense (GSEMU INPUT_PULLUP ← EMU chassis GND connection):
//   GSEMU reads this as INPUT_PULLUP; it is wired to EMU chassis GND.
//   LOW  = umbilical connector is physically connected (EMU GND holds it LOW).
//   HIGH = umbilical connector has separated (INPUT_PULLUP floats HIGH).
constexpr uint8_t QR_SENSE_EIO         = AUX_IO_3_EIO;

// I/O 4 (formerly RELEASE_STATE_EIO) is retired -- the sense function it used
// to serve has consolidated onto QR_SENSE_EIO above. Free for future use.

// --- QR servo hardware configuration -----------------------------------------
// Confirmed against the physical harness 2026-08-01: umbilical release servo
// ("Servo B") is wired to PCA9685 channel 5, not channel 0 -- channel 0 never
// matched the actual wiring, which is why CAN_QR_RELEASE never moved anything.
constexpr uint8_t  QR_SERVO_PWM_CHANNEL = 5;       // PCA9685 channel 5 ("Servo B")
constexpr int      QR_SERVO_PWM_HOLD    = 2900;    // 12-bit PWM count, latch engaged (not released); set 2026-12-17 on the Servo Tuner
constexpr int      QR_SERVO_PWM_OPEN    = 3400;    // 12-bit PWM count, latch released; set 2026-12-17 on the Servo Tuner
constexpr uint16_t QR_SERVO_MOVE_MS     = 1500;    // ms — servo stroke time (was 1000; 500-count stroke, 2026-12-17)

// --- Relay class --------------------------------------------------------------
//
// Wraps a single MCP23X17 output pin to drive a relay (or any digital load).
// Supports momentary (timed) or continuous on/off operation.
// Call update() regularly from the main loop to support timed-off operation.
//
class Relay
{
    public:
        Relay( Adafruit_MCP23X17 *E_GPIO_ptr, short pin );
        void begin();

        // Continuous control
        void close();                   // Energise the relay (close contacts)
        void on();                      // Alias for close()
        void open();                    // De-energise the relay (open contacts)
        void off();                     // Alias for open()

        // Timed control  --  relay opens automatically after 'duration' ms
        void close( long duration );
        void on( long duration );       // Alias for close(duration)

        // Configuration
        void  setControlPin( short pin );
        short getControlPin();

        // State queries
        bool  isOn();
        long  getOnTime();

        // Must be called from loop() to support timed-off operation
        void update();

    private:
        bool                _on_timer    = false;
        short               _control_pin = -1;
        long                _open_time   = 0;
        Adafruit_MCP23X17  *_E_GPIO_ptr;
};

#endif // KJO_GPIO_H
