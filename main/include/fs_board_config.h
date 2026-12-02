#ifndef FS_BOARD_CONFIG_H_
#define FS_BOARD_CONFIG_H_

#include <cstdint>

namespace avionics {

// =============================================================================
// Provisional Mode Guard
// =============================================================================
// When FS_PROVISIONAL_MAP is defined, the valve-function map and eReg PT
// assignments are provisional placeholders. In this mode:
// - ereg-pwr-en pins are NEVER driven high (servo stays unpowered)
// - Boot banner prints "PROVISIONAL MAP - NOT FOR STAND USE"
// - Health packet flags bit 0 is set
//
// To leave provisional mode, Joss must assign the real valve functions and
// PT mappings, then remove this define.
#define FS_PROVISIONAL_MAP

// =============================================================================
// FsPower GPIO Assignments (U13) - from board-map.md
// =============================================================================

// Valve enable outputs (active HIGH enables gate driver)
constexpr int kValve1Pin = 37;   // IO37 - valve-en1
constexpr int kValve2Pin = 36;   // IO36 - valve-en2
constexpr int kValve3Pin = 14;   // IO14 - valve-en3
constexpr int kValve4Pin = 21;   // IO21 - valve-en4
constexpr int kValve5Pin = 47;   // IO47 - valve-en5
constexpr int kValve6Pin = 48;   // IO48 - valve-en6
constexpr int kValve7Pin = 35;   // IO35 - valve-en7
constexpr int kValve8Pin = 13;   // IO13 - valve-en8
constexpr int kValve9Pin = 12;   // IO12 - valve-en9
constexpr int kValve10Pin = 11;  // IO11 - valve-en10
constexpr int kValve11Pin = 10;  // IO10 - valve-en11
constexpr int kValve12Pin = 9;   // IO9  - valve-en12

constexpr int kAllValvePins[] = {
    kValve1Pin, kValve2Pin, kValve3Pin, kValve4Pin,
    kValve5Pin, kValve6Pin, kValve7Pin, kValve8Pin,
    kValve9Pin, kValve10Pin, kValve11Pin, kValve12Pin
};
constexpr int kNumValves = 12;

// eReg power enable outputs (TPS259827 high-side switches)
constexpr int kEregPwrEn1Pin = 39;  // IO39 - ereg-pwr-en1
constexpr int kEregPwrEn2Pin = 38;  // IO38 - ereg-pwr-en2

// eReg PGOOD inputs (TPS259827 PG outputs)
constexpr int kEregPgood1Pin = 18;  // IO18 - ereg-pgood1
constexpr int kEregPgood2Pin = 8;   // IO8  - ereg-pgood2

// Continuity mux (CD74HC4067) select pins
constexpr int kContMuxS0Pin = 44;  // IO44 - cont-mux-S0
constexpr int kContMuxS1Pin = 42;  // IO42 - cont-mux-S1
constexpr int kContMuxS2Pin = 41;  // IO41 - cont-mux-S2
constexpr int kContMuxS3Pin = 40;  // IO40 - cont-mux-S3

// Continuity mux common output (ADC input)
constexpr int kContMuxCommonPin = 4;  // IO4 - valve-cont (ADC1_CH3)

// Continuity mux channel mapping (mux channel -> valve channel)
// Mux order is NOT sequential per board-map.md
constexpr int kContMuxToValve[] = {
    3,   // I0  -> VALVE_3
    4,   // I1  -> VALVE_4
    5,   // I2  -> VALVE_5
    8,   // I3  -> VALVE_8
    9,   // I4  -> VALVE_9
    10,  // I5  -> VALVE_10
    11,  // I6  -> VALVE_11
    12,  // I7  -> VALVE_12
    6,   // I8  -> VALVE_6
    7,   // I9  -> VALVE_7
    1,   // I10 -> VALVE_1
    2,   // I11 -> VALVE_2
    -1,  // I12 -> ereg-imon1 (not a valve)
    -2,  // I13 -> ereg-imon2 (not a valve)
    0,   // I14 -> NC
    0,   // I15 -> NC
};

// Mux settling times (ms) per board-map.md
constexpr int kContMuxSettleMs = 8;    // Continuity channels
constexpr int kImonMuxSettleMs = 11;   // IMON channels

// INA237 I2C
constexpr int kIna237SclPin = 1;   // IO1 - ina237-scl
constexpr int kIna237SdaPin = 2;   // IO2 - ina237-sda
constexpr uint8_t kIna237Address = 0x40;  // A0=A1=GND
constexpr float kIna237ShuntOhms = 0.002f;  // 2 mOhm shunt

// FsPower UART pins
constexpr int kPiUartRxPin = 15;   // IO15 - uart-f-rpi (UART2)
constexpr int kPiUartTxPin = 7;    // IO7  - uart-t-rpi
constexpr int kAnalogUartRxPin = 16;  // IO16 - uart-f-anlg-esp (UART1)
constexpr int kAnalogUartTxPin = 17;  // IO17 - uart-t-anlg-esp

// =============================================================================
// FsAnalog GPIO Assignments (U12) - from board-map.md
// =============================================================================

// eReg servo PWM outputs
constexpr int kEregPwm1Pin = 42;  // IO42 - ereg-pwm1 (kServoPin for DevEregControl)
constexpr int kEregPwm2Pin = 41;  // IO41 - ereg-pwm2 (unused)

// PT ADC (ADS131M08 x2) SPI pins - SPI2/FSPI
constexpr int kPtMosiPin = 36;    // IO36 - pt-mosi
constexpr int kPtMisoPin = 37;    // IO37 - pt-miso
constexpr int kPtSclkPin = 38;    // IO38 - pt-sclk
constexpr int kPtCsPrimPin = 47;  // IO47 - pt-cs-prim (PT1-8)
constexpr int kPtCsBckPin = 40;   // IO40 - pt-cs-bck (PT9-16)
constexpr int kPtDrdyPrimPin = 48;  // IO48 - pt-drdy-prim
constexpr int kPtDrdyBckPin = 39;   // IO39 - pt-drdy-bck
constexpr int kPtSyncResetPin = 21; // IO21 - pt-sync (shared)
constexpr int kPtClkOutPin = 35;    // IO35 - esp-clkout (LEDC -> CLKIN)

// PT ADC clock and OSR configuration
// CLKIN = 80 MHz / kPtClkDiv, fDATA = CLKIN / (2 * OSR)
// At div=10: CLKIN=8MHz
//   OSR 2048: fDATA = 1953 SPS (best noise, default)
//   OSR 1024: fDATA = 3906 SPS
//   OSR  512: fDATA = 7812 SPS (high-speed mode)
//   OSR  256: fDATA = 15625 SPS (maximum rate)
constexpr int kPtClkDiv = 10;  // 8 MHz CLKIN

// OSR setting - controls sample rate vs noise tradeoff
// ADS131M08 OSR enum: 128=0, 256=1, 512=2, 1024=3, 2048=4, 4096=5, 8192=6, 16384=7
// At 8MHz CLKIN: OSR 512 -> 7812 SPS, OSR 2048 -> 1953 SPS
// Note: kPtOsrValue is used with static_cast<ADS131_OSR_t> in pt_acquisition.h
constexpr int kPtOsrValue = 2;  // ADS131_OSR_512 -> 7812 SPS at 8MHz CLKIN

// PT front-end divider ratio: 4.99k / (20k + 4.99k) = 0.19968
constexpr float kPtDividerRatio = 0.19968f;

// TC ADC (ADS124S08) SPI pins - SPI3/HSPI
constexpr int kTcMosiPin = 11;  // IO11 - tc-mosi
constexpr int kTcMisoPin = 9;   // IO9  - tc-miso
constexpr int kTcSclkPin = 10;  // IO10 - tc-sclk
constexpr int kTcCsPin = 12;    // IO12 - tc-cs

// CJC temperature sensor (MCP9700)
constexpr int kCjcPin = 4;  // IO4 - tc-cjc-temp (ADC1_CH3)
// MCP9700: Vout = 500mV + 10mV/C -> T = (Vout_mV - 500) / 10
constexpr float kCjcOffsetMv = 500.0f;
constexpr float kCjcMvPerC = 10.0f;
constexpr float kCjcOffsetC = 0.0f;  // One-point calibration offset (Joss fills in)

// Rail PGOOD ADC pins
constexpr int k24vPgoodPin = 5;       // IO5 - 24V-pwr-pgood (ADC1_CH4)
constexpr int k12vPgoodPin = 6;       // IO6 - 12V-pwr-pgood (ADC1_CH5)
constexpr int k12vDigitalPgoodPin = 7; // IO7 - 12V-digital-pgood (ADC1_CH6)

// FsAnalog UART pins
constexpr int kPowerUartRxPin = 44;   // IO44 - uart-to-anlg-esp (UART0)
constexpr int kPowerUartTxPin = 43;   // IO43 - uart-from-anlg-esp
constexpr int kCapfillUartRxPin = 16; // IO16 - uart1-f-esp (UART1)
constexpr int kCapfillUartTxPin = 17; // IO17 - uart1-t-esp
constexpr int kAuxUartRxPin = 18;     // IO18 - uart2-f-esp (UART2)
constexpr int kAuxUartTxPin = 8;      // IO8  - uart2-t-esp

// UART baud rates
constexpr unsigned long kPiUartBaud = 2000000;
constexpr unsigned long kInterEspBaud = 2000000;
constexpr unsigned long kRs422Baud = 921600;

// =============================================================================
// PT Channel Configuration
// =============================================================================

struct PtChannelConfig {
    const char* name;      // e.g., "PT1", "oxtank_1"
    int adc;               // 0 = primary, 1 = backup
    int ain;               // AIN channel (0-7)
    float psi_per_volt;    // Conversion factor (0 = unassigned)
    float gain_cal;        // Per-channel gain calibration (default 1.0)
    float offset_cal;      // Per-channel offset calibration (default 0.0)
};

// PT channel assignments - Joss fills in psi_per_volt when known
// Until assigned, psi_per_volt = 0 and FS_PROVISIONAL_MAP is defined
constexpr PtChannelConfig kPtChannels[16] = {
    // Primary ADC (PT1-8)
    {"PT1",  0, 0, 0.0f, 1.0f, 0.0f},
    {"PT2",  0, 1, 0.0f, 1.0f, 0.0f},
    {"PT3",  0, 2, 0.0f, 1.0f, 0.0f},
    {"PT4",  0, 3, 0.0f, 1.0f, 0.0f},
    {"PT5",  0, 4, 0.0f, 1.0f, 0.0f},
    {"PT6",  0, 5, 0.0f, 1.0f, 0.0f},
    {"PT7",  0, 6, 0.0f, 1.0f, 0.0f},
    {"PT8",  0, 7, 0.0f, 1.0f, 0.0f},
    // Backup ADC (PT9-16)
    {"PT9",  1, 0, 0.0f, 1.0f, 0.0f},
    {"PT10", 1, 1, 0.0f, 1.0f, 0.0f},
    {"PT11", 1, 2, 0.0f, 1.0f, 0.0f},
    {"PT12", 1, 3, 0.0f, 1.0f, 0.0f},
    {"PT13", 1, 4, 0.0f, 1.0f, 0.0f},
    {"PT14", 1, 5, 0.0f, 1.0f, 0.0f},
    {"PT15", 1, 6, 0.0f, 1.0f, 0.0f},
    {"PT16", 1, 7, 0.0f, 1.0f, 0.0f},
};

// eReg feedback PT channel indices (-1 = unassigned -> provisional mode)
constexpr int kEregUpperPt = -1;  // Joss assigns: index into kPtChannels for upper pressure
constexpr int kEregLowerPt = -1;  // Joss assigns: index into kPtChannels for lower pressure

// =============================================================================
// TC Channel Configuration
// =============================================================================

struct TcChannelConfig {
    const char* name;
    int ain_pos;  // AIN+ channel (even: 0, 2, 4, 6, 8, 10)
    int ain_neg;  // AIN- channel (odd: 1, 3, 5, 7, 9, 11)
};

// TC channel assignments per board-map.md: TCn = AIN(2n-2)/AIN(2n-1)
constexpr TcChannelConfig kTcChannels[6] = {
    {"TC1", 0, 1},
    {"TC2", 2, 3},
    {"TC3", 4, 5},
    {"TC4", 6, 7},
    {"TC5", 8, 9},
    {"TC6", 10, 11},
};

// =============================================================================
// Provisional Valve Function Map
// =============================================================================
// Until Joss assigns the real valve functions, use this identity map.
// VALVE_1-9 are assigned to the 9 relay functions; VALVE_10-12 held LOW.

#ifdef FS_PROVISIONAL_MAP
// Provisional: RelayPin values map to VALVE_1 through VALVE_9 in order
// GN2_DRAIN=VALVE_1, GN2_FILL=VALVE_2, DEPRESS=VALVE_3, PRESS_PILOT=VALVE_4,
// RUN=VALVE_5, LOX_FILL=VALVE_6, LOX_DISCONNECT=VALVE_7, IGNITER=VALVE_8,
// IGNITER_BACKUP=VALVE_9. VALVE_10-12 unused.
constexpr int kGn2DrainValve = 1;
constexpr int kGn2FillValve = 2;
constexpr int kDepressValve = 3;
constexpr int kPressPilotValve = 4;
constexpr int kRunValve = 5;
constexpr int kLoxFillValve = 6;
constexpr int kLoxDisconnectValve = 7;
constexpr int kIgniterValve = 8;
constexpr int kIgniterBackupValve = 9;
#endif

}  // namespace avionics

#endif  // FS_BOARD_CONFIG_H_
