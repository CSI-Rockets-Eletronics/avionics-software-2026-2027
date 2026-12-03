#ifndef PACKETS_H_
#define PACKETS_H_

namespace avionics {

#pragma pack(push, 1)

// NOTE: packet sizes must be unique within ground packets and avionics packets

// ===== GROUND PACKETS =====

enum class FsCommand : uint8_t {
    STATE_CUSTOM = 0,
    STATE_ABORT = 1,
    STATE_STANDBY = 2,
    STATE_GN2_STANDBY = 3,
    STATE_GN2_FILL = 10,
    STATE_GN2_PULSE_FILL_A = 11,
    STATE_GN2_PULSE_FILL_B = 12,
    STATE_GN2_PULSE_FILL_C = 13,
    STATE_ENGINE_PRIME = 19,
    STATE_FIRE = 20,
    STATE_FIRE_MANUAL_PRESS_PILOT = 21,
    STATE_FIRE_MANUAL_DOME_PILOT_CLOSE = 22,
    STATE_FIRE_MANUAL_IGNITER = 23,
    STATE_FIRE_MANUAL_RUN = 24,
    EREG_CLOSED = 30,
    EREG_STAGE_1 = 31,
    EREG_STAGE_2 = 32,
    RECALIBRATE_TRANSDUCERS = 100,
    RESTART = 110,
};

// size: 10 bytes
struct FsCommandPacket {
    FsCommand command;  // 1 byte

    // the solenoid state fields below are only used if command is CUSTOM
    bool gn2_drain;          // 1 byte
    bool gn2_fill;           // 1 byte
    bool depress;            // 1 byte
    bool press_pilot;        // 1 byte
    bool run;                // 1 byte
    bool lox_fill;           // 1 byte
    bool lox_disconnect;     // 1 byte
    bool igniter;            // 1 byte
    bool igniter_backup;     // 1 byte
};

#define FROM_FS_COMMAND(COMMAND) COMMAND = (uint8_t)FsCommand::STATE_##COMMAND

// a subset of FsCommand values are state values
enum class FsState : uint8_t {
    // expands to:
    // CUSTOM = (uint8_t)FsCommand::STATE_CUSTOM,
    FROM_FS_COMMAND(CUSTOM),
    FROM_FS_COMMAND(ABORT),
    FROM_FS_COMMAND(STANDBY),
    FROM_FS_COMMAND(GN2_STANDBY),
    FROM_FS_COMMAND(GN2_FILL),
    FROM_FS_COMMAND(GN2_PULSE_FILL_A),
    FROM_FS_COMMAND(GN2_PULSE_FILL_B),
    FROM_FS_COMMAND(GN2_PULSE_FILL_C),
    FROM_FS_COMMAND(ENGINE_PRIME),
    FROM_FS_COMMAND(FIRE),
    FROM_FS_COMMAND(FIRE_MANUAL_PRESS_PILOT),
    FROM_FS_COMMAND(FIRE_MANUAL_DOME_PILOT_CLOSE),
    FROM_FS_COMMAND(FIRE_MANUAL_IGNITER),
    FROM_FS_COMMAND(FIRE_MANUAL_RUN),
};

// size: 14 bytes
struct FsStatePacket {
    uint32_t ms_since_boot;  // 4 bytes
    FsState state;           // 1 byte
    bool gn2_drain;          // 1 byte
    bool gn2_fill;           // 1 byte
    bool depress;         // 1 byte
    bool press_pilot;    // 1 byte
    bool run;                // 1 byte
    bool lox_fill;           // 1 byte
    bool lox_disconnect;     // 1 byte
    bool igniter;            // 1 byte
    bool igniter_backup;     // 1 byte
};

// size: 51 bytes - Combined PT readings + eReg state
struct FsPressureTransducersPacket {
    uint64_t ts;           // 8 bytes
    float pt[6];           // 24 bytes - PT channels (assignment in fs_board_config.h)
    bool ereg_closed;      // 1 byte
    bool ereg_stage_1;     // 1 byte
    bool ereg_stage_2;     // 1 byte
    float current_angle;   // 4 bytes
    float p_cont;          // 4 bytes
    float i_cont;          // 4 bytes
    float d_cont;          // 4 bytes
};
static_assert(sizeof(FsPressureTransducersPacket) == 51, "FsPressureTransducersPacket size mismatch");

// size: 25 bytes - 4 TC channels (legacy format, see FsTcsPacket for 6-channel version)
struct FsThermocouplesPacket {
    uint64_t ts;        // 8 bytes
    float tc_c[4];      // 16 bytes - TC1-TC4 temperatures in Celsius
    uint8_t dummy;      // 1 byte (for unique packet size)
};
static_assert(sizeof(FsThermocouplesPacket) == 25, "FsThermocouplesPacket size mismatch");

// size: 17 bytes
struct CapFillPacket {
    uint64_t ts;            // 8 bytes
    float cap_fill_base;    // 4 bytes
    float cap_fill_actual;  // 4 bytes
    int8_t board_temp;      // 1 byte
};

// ===== NEW PACKETS FOR FW2026 (Plan Section 3.3) =====
//
// IMPORTANT: Pi frontend uses SIZE-BASED packet detection (not type IDs).
// All packet sizes MUST remain unique. The PacketType enum below is for
// internal ESP routing only - do NOT require it on the Pi link.
//
// Packet sizes: 8, 10, 14, 17, 25, 27, 37, 51, 72, 89, 100, 200, 252 bytes

// Internal packet type identifiers (optional - for ESP-side routing)
enum class PacketType : uint8_t {
    FsState = 0x01,
    FsPts = 0x02,
    FsTcs = 0x03,
    FsEreg = 0x04,
    CapFill = 0x05,
    FsPowerHealth = 0x06,
    FsAnalogHealth = 0x07,
    FsCommandAck = 0x08,
    FsPtsRaw = 0x09,
    FsPtCal = 0x0A,
    FsCommand = 0x80,  // Pi -> ESP command
};

// size: 72 bytes - All 16 PT channels as PSI values
// Sent at 50 Hz for live dashboard
struct FsPtsPacket {
    uint64_t ts;        // 8 bytes - timestamp in microseconds
    float psi[16];      // 64 bytes - PSI values for PT1-PT16
};
static_assert(sizeof(FsPtsPacket) == 72, "FsPtsPacket size mismatch");

// size: 37 bytes - All 6 TC channels plus CJC
// Sent at >= 10 Hz
struct FsTcsPacket {
    uint64_t ts;        // 8 bytes - timestamp in microseconds
    float tc_c[6];      // 24 bytes - TC1-TC6 temperatures in Celsius
    float cjc_c;        // 4 bytes - Cold junction temperature in Celsius
    uint8_t open_mask;  // 1 byte - Bit N = 1 if TC N is open/disconnected
};
static_assert(sizeof(FsTcsPacket) == 37, "FsTcsPacket size mismatch");

// size: 27 bytes - eReg state from DevEregControl
// Sent at 50 Hz
struct FsEregPacket {
    uint64_t ts;         // 8 bytes - timestamp in microseconds
    bool ereg_closed;    // 1 byte
    bool ereg_stage_1;   // 1 byte
    bool ereg_stage_2;   // 1 byte
    float current_angle; // 4 bytes - servo angle
    float p_cont;        // 4 bytes - P contribution
    float i_cont;        // 4 bytes - I contribution
    float d_cont;        // 4 bytes - D contribution
};
static_assert(sizeof(FsEregPacket) == 27, "FsEregPacket size mismatch");

// size: 252 bytes - Raw PT ADC codes for high-speed logging
// Sent at 390.6 frames/s (every 5 samples at 1953 SPS)
// Contains 5 consecutive samples x 16 channels of raw 24-bit codes
struct FsPtsRawPacket {
    uint64_t ts_us_first;           // 8 bytes - timestamp of first sample
    uint32_t first_sample_index;    // 4 bytes - sample counter (increments by 5)
    uint8_t code[5][16][3];         // 240 bytes - 5 samples x 16 ch x 3 bytes (24-bit LE)
};
static_assert(sizeof(FsPtsRawPacket) == 252, "FsPtsRawPacket size mismatch");

// size: 200 bytes - PT calibration data
// Sent at 1 Hz and immediately after RECALIBRATE command
struct FsPtCalPacket {
    uint64_t ts;                 // 8 bytes - timestamp
    float zero_volts[16];        // 64 bytes - zero offset per channel
    float volts_per_code[16];    // 64 bytes - conversion factor per channel
    float psi_per_volt[16];      // 64 bytes - PSI scaling per channel
};
static_assert(sizeof(FsPtCalPacket) == 200, "FsPtCalPacket size mismatch");

// size: 8 bytes - Command acknowledgment
// Sent after each command from Pi
struct FsCommandAckPacket {
    uint16_t cmd_seq;        // 2 bytes - sequence number of acknowledged command
    uint8_t command;         // 1 byte - FsCommand value
    uint8_t result;          // 1 byte - 0 = accepted, 1 = rejected
    uint32_t ms_since_boot;  // 4 bytes - ESP uptime
};
static_assert(sizeof(FsCommandAckPacket) == 8, "FsCommandAckPacket size mismatch");

// ===== HEALTH PACKETS (Plan Section 3.5) =====

// Link statistics per port
struct LinkStats {
    uint32_t rx_frames;      // 4 bytes
    uint16_t crc_err;        // 2 bytes
    uint16_t framing_err;    // 2 bytes
    uint16_t tx_drop;        // 2 bytes
    uint16_t seq_gaps;       // 2 bytes
    uint16_t ms_since_rx;    // 2 bytes
};
static_assert(sizeof(LinkStats) == 14, "LinkStats size mismatch");

// size: 100 bytes - FsPower health (INA237, continuity, eReg PGOOD)
// Sent at 1 Hz + on fault edges (≤10 Hz)
struct FsPowerHealthPacket {
    uint64_t ts;                 // 8 bytes
    uint8_t flags;               // 1 byte - bit0 = provisional build
    // INA237 readings
    uint16_t vbus_mv;            // 2 bytes - bus voltage
    int32_t ibus_ma;             // 4 bytes - bus current (signed)
    uint32_t power_mw;           // 4 bytes - power
    int16_t die_temp_c10;        // 2 bytes - die temp × 10
    uint16_t diag_alrt;          // 2 bytes - raw DIAG_ALRT register
    // Continuity (12 channels via mux)
    uint16_t valve_cont_mv[12];  // 24 bytes - raw continuity mV
    uint16_t valve_cont_ok;      // 2 bytes - bit N = valve N continuity OK
    uint16_t valve_en_readback;  // 2 bytes - bit N = valve N enable pin state
    // eReg monitoring
    int16_t ereg_imon_ma[2];     // 4 bytes - eReg current × 2
    uint8_t ereg_pwr_en;         // 1 byte - bits 0-1 = pwr enable states
    uint8_t ereg_pgood;          // 1 byte - bits 0-1 = PGOOD states
    uint8_t ereg_pgood_falls[2]; // 2 bytes - falling edge counters (saturating)
    // System
    uint8_t reset_reason;        // 1 byte
    uint32_t uptime_ms;          // 4 bytes
    uint32_t min_free_heap;      // 4 bytes
    // Link stats (PI, ANALOG ports)
    LinkStats link_pi;           // 14 bytes
    LinkStats link_analog;       // 14 bytes
    uint16_t cmds_ok;            // 2 bytes
    uint16_t cmds_rejected;      // 2 bytes
};
static_assert(sizeof(FsPowerHealthPacket) == 100, "FsPowerHealthPacket size mismatch");

// size: 89 bytes - FsAnalog health (rails, ADC status)
// Sent at 1 Hz + on fault edges (≤10 Hz)
struct FsAnalogHealthPacket {
    uint64_t ts;                 // 8 bytes
    uint8_t flags;               // 1 byte - bit0 = provisional build
    // Rail monitoring (IO5/6/7)
    uint16_t rail_pin_mv[3];     // 6 bytes - raw ADC readings
    uint16_t rail_est_mv[3];     // 6 bytes - estimated bus voltage (0 if not divider)
    uint8_t rail_good;           // 1 byte - bits 0-2 = rail OK
    uint8_t rail_falls[3];       // 3 bytes - falling edge counters (saturating)
    // PT ADC status
    uint16_t pt_present_mask;    // 2 bytes - bit N = PT N in valid range
    uint16_t ads131_status[2];   // 4 bytes - status words
    uint16_t ads131_spi_crc_err[2]; // 4 bytes
    uint32_t pt_samples_total;   // 4 bytes
    uint16_t pt_drdy_overrun;    // 2 bytes
    uint16_t pt_raw_tx_drop;     // 2 bytes
    // TC ADC status
    uint8_t ads124_status;       // 1 byte
    uint8_t tc_open_mask;        // 1 byte - bit N = TC N open
    // Temperatures
    int16_t cjc_c10;             // 2 bytes - CJC temp × 10
    int16_t ads124_temp_c10;     // 2 bytes - ADS124S08 internal temp × 10
    int16_t esp_temp_c10;        // 2 bytes - ESP internal temp × 10
    // System
    uint8_t reset_reason;        // 1 byte
    uint32_t uptime_ms;          // 4 bytes
    uint32_t min_free_heap;      // 4 bytes
    // Link stats (POWER, CAPFILL, AUX ports)
    LinkStats link_power;        // 14 bytes
    LinkStats link_capfill;      // 14 bytes
    uint8_t padding;             // 1 byte for unique size
};
static_assert(sizeof(FsAnalogHealthPacket) == 89, "FsAnalogHealthPacket size mismatch");

#pragma pack(pop)

}  // namespace avionics

#endif  // PACKETS_H_
