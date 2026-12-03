// EREG (Electronic Regulator) Control Device
// PID-based pressure regulation system with servo control

#include <Arduino.h>
#include <ESP32Servo.h>

#include "avionics.h"
#include "packets.h"
#include "utils.h"
#include "dev_fs_pressure_transducers.h"

using namespace avionics;

// State machine for EREG operation
enum EregState
{
    EREG_CLOSED,   // Servo at closed position (initial/safe state) - always takes precedence
    EREG_STAGE_1,  // PID control, angle clamped 0-22 degrees
    EREG_STAGE_2   // PID control, angle clamped 0-90 degrees
};

class DevEregControl : public Device {
   public:
    void Setup() override {
        g_servo_.attach(kServoPin, kPulseMinUs, kPulseMaxUs);

        // Get reference to transducers device
        auto maybe_device = Node::FindDevice(DeviceType::DevFsPressureTransducers);
        if (!maybe_device) {
            Die("EREG: Cannot find transducers device!");
        }
        transducers_ = static_cast<DevFsPressureTransducers*>(&maybe_device.value().get());
    }

    void Loop() override {
        // EREG_CLOSED takes absolute precedence: always enforce it first
        // before processing any new commands, so a CLOSED command received
        // last loop iteration is never overridden by stale state.
        ParseCommand();

        // If divergence was latched, stay CLOSED until an explicit command clears it
        if (divergence_latched_) {
            current_angle_ = 0.0f;
            g_servo_.writeMicroseconds(kCenterUs);
            SendStateToTransducers();
            return;
        }

        // FW2026: Read PT channels via accessors configured in fs_board_config.h
        // kEregUpperPt and kEregLowerPt define which PT channels are used
        float upper_1_psi = transducers_->GetEregUpperChannel().GetLatestPsi();
        float lower_2_psi = transducers_->GetEregLowerChannel().GetLatestPsi();

        // NaN check: if any active transducer returns NaN, close immediately
        /*
        if (isnan(upper_1_psi) || isnan(lower_2_psi)) {
            Serial.print("EREG: NaN transducer reading! upper1=");
            Serial.print(upper_1_psi);
            Serial.print(" lower2=");
            Serial.println(lower_2_psi);
            SetState(EREG_CLOSED);
            current_angle_ = 0.0f;
            g_servo_.writeMicroseconds(kCenterUs);
            SendStateToTransducers();
            return;
        }
        */
    

        // Transducer divergence check: if corresponding transducers disagree
        // beyond threshold, a sensor has likely failed — close immediately
        /*
        if (fabsf(upper_1_psi - upper_2_psi) > kMaxTransducerDivergencePsi) {
            Serial.println("EREG: Upper transducer divergence! Closing (latched).");
            divergence_latched_ = true;
            SetState(EREG_CLOSED);
            current_angle_ = 0.0f;
            g_servo_.writeMicroseconds(kCenterUs);
            SendStateToTransducers();
            return;
        }
        */
        
        /*
        if (fabsf(lower_1_psi - lower_2_psi) > kMaxTransducerDivergencePsi) {
            Serial.println("EREG: Lower transducer divergence! Closing (latched).");
            divergence_latched_ = true;
            SetState(EREG_CLOSED);
            current_angle_ = 0.0f;
            g_servo_.writeMicroseconds(kCenterUs);
            SendStateToTransducers();
            return;
        }
        */

        // Average redundant transducer pairs
        //ereg_upper_psi_ = (upper_1_psi + upper_2_psi) / 2.0f;
        ereg_upper_psi_ = upper_1_psi;
        ereg_lower_psi_ = lower_2_psi;
        //ereg_lower_psi_ = (lower_1_psi + lower_2_psi) / 2.0f;

        // Safety check: automatically close EREG if lower pressure exceeds safety limit
        // if (ereg_lower_psi_ >= kMaxSafePressurePsi) {
        //     Serial.print("EREG: Overpressure! lower_psi=");
        //     Serial.print(ereg_lower_psi_);
        //     Serial.print(" >= limit=");
        //     Serial.println(kMaxSafePressurePsi);
        //     SetState(EREG_CLOSED);
        // }

        unsigned long now = millis();

        if (current_state_ == EREG_CLOSED)
        {
            unsigned long elapsed = now - closed_entry_ms_;

            // CLOSED state: hold servo at closed position
            // Resets angle so PID starts fresh if a stage is later commanded
            if (elapsed < 500UL) {
                current_angle_ = 0.0f;
            } else{
                current_angle_ = 2.0f; 
            }

            //convert degrees to Ms - PWM formula 
            float pw_f = (float)kPulseMinUs + ((current_angle_ + 90.0f) * (float)(kPulseMaxUs - kPulseMinUs) / 180.0f);
            int pw = (int)(pw_f + 0.5f);

            g_servo_.writeMicroseconds(pw);
        }
        else if (current_state_ == EREG_STAGE_1)
        {
            // STAGE 1: PID control, angle clamped between 0 and 22 degrees
            RunPidLoop(now, kStage1MaxAngle);
        }
        else if (current_state_ == EREG_STAGE_2)
        {
            // STAGE 2: PID control, angle clamped between 0 and 90 degrees
            RunPidLoop(now, kStage2MaxAngle);
        }

        // Rate-limit state broadcasts to prevent queue overflow
        // 100 Hz is sufficient for telemetry without flooding the queue
        if (now - last_state_broadcast_ms_ >= kStateBroadcastPeriodMs) {
            last_state_broadcast_ms_ = now;
            SendStateToTransducers();
        }
    }

   private:
    // ===== State Transition =====

    // All state changes go through here to enforce CLOSED precedence.
    // EREG_CLOSED can always be entered from any state.
    // EREG_STAGE_1 / EREG_STAGE_2 can only be entered if not currently CLOSED
    // by an active hold -- but per requirements, any explicit command is honored;
    // CLOSED simply overrides everything when commanded.
    void SetState(EregState new_state) {
        if (new_state == EREG_CLOSED) {
            // CLOSED takes absolute precedence -- unconditionally enter it
            current_state_ = EREG_CLOSED;
            closed_entry_ms_ = millis();
            Serial.println("EREG: CLOSED (overrides all other states)");
        } else if (current_state_ == EREG_CLOSED && new_state != EREG_CLOSED) {
            // Leaving CLOSED: only allowed when an explicit stage command arrives
            current_state_ = new_state;
            Serial.println(new_state == EREG_STAGE_1
                ? "EREG: STAGE_1 (PID active, 0-22 deg)"
                : "EREG: STAGE_2 (PID active, 0-90 deg)");
        } else {
            // Transitioning between STAGE_1 and STAGE_2: allowed freely
            current_state_ = new_state;
            Serial.println(new_state == EREG_STAGE_1
                ? "EREG: STAGE_1 (PID active, 0-22 deg)"
                : "EREG: STAGE_2 (PID active, 0-90 deg)");
        }
    }

    void ParseCommand() {
        FsCommandPacket command_packet;

        if (Receive(&command_packet) != 0) {
            return;
        }

        switch (command_packet.command) {
            case FsCommand::STATE_ABORT:
                // ABORT: Immediately close e-reg
                divergence_latched_ = false;
                SetState(EREG_CLOSED);
                Serial.println("EREG: ABORT command received - closing e-reg");
                break;
            case FsCommand::STATE_ENGINE_PRIME:
                // ENGINE_PRIME: Transition to EREG_STAGE_1
                divergence_latched_ = false;
                SetState(EREG_STAGE_1);
                BumplessResetPID();
                Serial.println("EREG: ENGINE_PRIME command received - entering STAGE_1");
                break;
            case FsCommand::STATE_FIRE:
                // FIRE: Transition to EREG_STAGE_2
                divergence_latched_ = false;
                SetState(EREG_STAGE_2);
                Serial.println("EREG: FIRE command received - entering STAGE_2");
                break;
            case FsCommand::EREG_CLOSED:
                divergence_latched_ = false;
                SetState(EREG_CLOSED);
                break;
            case FsCommand::EREG_STAGE_1:
                divergence_latched_ = false;
                SetState(EREG_STAGE_1);
                // Bumpless transfer: seed error history to current error
                // so P and D terms don't spike on entry
                BumplessResetPID();
                break;
            case FsCommand::EREG_STAGE_2:
                divergence_latched_ = false;
                SetState(EREG_STAGE_2);
                // Bumpless transfer: seed error history to current error
                // got rid of it since PID is continous, we don't reset from stage 1 to 2
                //BumplessResetPID();
                break;
            case FsCommand::RESTART:
                Die("Restarting by command");
                break;
            default:
                // ignore commands we don't handle
                break;
        }
    }

    void SendStateToTransducers() {
        // Uses the shared EregStateData struct defined in dev_fs_lox_gn2_transducers.h
        EregStateData ereg_state_data{
            .ereg_closed  = (current_state_ == EREG_CLOSED),
            .ereg_stage_1 = (current_state_ == EREG_STAGE_1),
            .ereg_stage_2 = (current_state_ == EREG_STAGE_2),
            .current_angle = current_angle_,
            .p_cont = p_cont_,
            .i_cont = i_cont_,
            .d_cont = d_cont_,
        };

        Send(DeviceType::DevFsPressureTransducers, ereg_state_data);
    }

    // ===== PID Execution =====

    // Shared PID loop called by both STAGE_1 and STAGE_2.
    // max_angle_deg is the only difference between the two stages.
    void RunPidLoop(unsigned long now, float max_angle_deg) {
        if (now - last_pid_ms_ < kPidPeriodMs) {
            return;
        }
        last_pid_ms_ = now;

        // Update dynamic gains based on current upper transducer pressure
        UpdateDynamicGains(ereg_upper_psi_);

        double measurement = static_cast<double>(ereg_lower_psi_);
        double dAngle = PidControl(setpoint_, measurement);

        current_angle_ += static_cast<float>(dAngle);

        // Clamp to stage-specific range
        if (current_angle_ > max_angle_deg)
            current_angle_ = max_angle_deg;
        if (current_angle_ < 0.0f)
            current_angle_ = 0.0f;

        current_angle_ = ApplyBacklashComp(current_angle_);

        // Pressure safety clamp: if lower pressure exceeds 500 PSI, physically close
        // the servo but allow PID to continue calculating in the background.
        // This ensures seamless transition back to normal control when pressure drops.
        if (ereg_lower_psi_ > kMaxSafePressurePsi) {
            g_servo_.writeMicroseconds(kCenterUs);
        } else {
            // Normal operation: map PID angle to servo microseconds
            // Float-precision PWM mapping (avoids integer rounding loss)
            float pw_f = (float)kPulseMinUs +
                         ((current_angle_ + 90.0f) * (float)(kPulseMaxUs - kPulseMinUs) / 180.0f);
            int pw = (int)(pw_f + 0.5f);
            g_servo_.writeMicroseconds(pw);
        }
    }

    // ===== PID Algorithm =====

    double PidControl(double setpoint, double measurement) {
        // Incremental / velocity-form PID.
        // Returns delta-angle each cycle; caller does: current_angle_ += dAngle.

        const double error = setpoint - measurement;

        // First difference of error
        const double de = error - prev_error_;

        // Second difference of error
        const double d2e = error - 2.0 * prev_error_ + prev2_error_;

        // Compute PID components in double precision, then store float
        // copies for telemetry. Summing the float copies would round each
        // term before summing and degrade control precision.
        const double p = kp_ * de;
        const double i = ki_ * error * kDt;
        const double d = kd_ * (d2e / kDt);


        p_cont_ = static_cast<float>(p);
        i_cont_ = static_cast<float>(i);
        d_cont_ = static_cast<float>(d);

        // Δu = Kp*Δe + Ki*e*dt + Kd*(Δ²e/dt)
        const double output = p + i + d;

        // Shift error history
        prev2_error_ = prev_error_;
        prev_error_  = error;

        return output;
    }

    // Hard reset -- zeros all error history
    void ResetPID() {
        integral_    = 0.0;
        prev_error_  = 0.0;
        prev2_error_ = 0.0;
    }

    // Bumpless transfer -- seeds error history to current error so
    // P and D terms start at zero instead of spiking on state entry
    void BumplessResetPID() {
        integral_ = 0.0;
        double e0    = setpoint_ - static_cast<double>(ereg_lower_psi_);
        prev_error_  = e0;
        prev2_error_ = e0;
    }

    // ===== Dynamic Gain Scaling =====

    // Called once per PID cycle. Implements the MATLAB dynamic gain logic exactly:
    // alpha = (P_hi - P_COPV) / (P_hi - P_lo), clamped to [0, 1]
    // gain_scale = 1.0 + gain_boost_max * alpha
    // gains = base_gains * gain_scale
    void UpdateDynamicGains(float upper_psi) {
        constexpr double P_hi = 4500.0;
        constexpr double P_lo = 418.0;
        constexpr double gain_boost_max = 1.0;

        double alpha = (P_hi - static_cast<double>(upper_psi)) / (P_hi - P_lo);

        if (alpha < 0.0) alpha = 0.0;
        if (alpha > 1.0) alpha = 1.0;

        const double gain_scale = 1.0 + gain_boost_max * alpha;

        kp_ = kp_base_ * gain_scale;
        ki_ = ki_base_ * gain_scale;
        kd_ = kd_base_ * gain_scale;
    }

    // ===== Hardware Helpers =====

    float ApplyBacklashComp(float cmd_angle) {
        int new_dir = (cmd_angle > last_cmd_angle_) ? 1
                    : (cmd_angle < last_cmd_angle_) ? -1
                    : 0;

        if (last_cmd_dir_ != 0 && new_dir != 0 && new_dir != last_cmd_dir_)
        {
            cmd_angle += (new_dir > 0) ? 5.0f : -5.0f;
        }

        cmd_angle = constrain(cmd_angle, -90.0f, 90.0f);

        if (new_dir != 0)
            last_cmd_dir_ = new_dir;

        last_cmd_angle_ = cmd_angle;
        return cmd_angle;
    }

    // ===== Configuration Constants =====

    static constexpr int kServoPin    = 9;
    static constexpr int kPulseMinUs  = 500;   // pulse at -90°
    static constexpr int kPulseMaxUs  = 2500;  // pulse at +90°
    static constexpr int kCenterUs    = (kPulseMinUs + kPulseMaxUs) / 2;

    // Stage angle limits
    static constexpr float kStage1MaxAngle = 19.0f;  // degrees
    static constexpr float kStage2MaxAngle = 80.0f;  // degrees

    // Safety limits
    static constexpr float kMaxSafePressurePsi = 500.0f; // Auto-close if ereg_lower exceeds this

    // Transducer divergence threshold -- if corresponding transducers disagree
    // by more than this value, a sensor failure is assumed and EREG closes.
    // TODO: Set this to an appropriate value based on transducer accuracy/noise
    static constexpr float kMaxTransducerDivergencePsi = 40.0f;  // PLACEHOLDER — tune this

    // PID timing
    static constexpr double kPidPeriodMs = 6.0;
    static constexpr double kDt          = 0.006;
    //static constexpr double kDerivAlpha = 0.25;  // τ ≈ 30 ms at dt = 6 ms; first-order low-pass on D term

    // State broadcast timing (rate-limited to prevent queue overflow)
    static constexpr unsigned long kStateBroadcastPeriodMs = 10;  // 100 Hz

    // ===== Member Variables =====

    // Servo
    Servo g_servo_;

    // Pointer to transducers device for reading pressure data
    DevFsPressureTransducers* transducers_ = nullptr;

    // State
    EregState current_state_ = EREG_CLOSED;
    bool divergence_latched_  = false;  // Latches CLOSED on transducer divergence until explicit command
    float current_angle_     = 0.0f;
    float ereg_upper_psi_    = 0.0f;
    float ereg_lower_psi_    = 0.0f;

    // PID error history
    double integral_    = 0.0;  // unused by velocity-form but retained for symmetry
    double prev_error_  = 0.0;
    double prev2_error_ = 0.0;
    //double d_filt_      = 0.0;  // low-pass-filtered D-term state

    // PID component values (for telemetry)
    float p_cont_ = 0.0f;
    float i_cont_ = 0.0f;
    float d_cont_ = 0.0f;

    // PID gains -- base values define the unscaled setpoint
    // Active gains (kp_, ki_, kd_) are updated each cycle by UpdateDynamicGains()
    double setpoint_ = 450.0;

    double kp_base_ = 0.2;
    double ki_base_ = 0.36;
    double kd_base_ = 0.00034375;

    double kp_ = kp_base_;
    double ki_ = ki_base_;
    double kd_ = kd_base_;

    // Timing
    unsigned long last_pid_ms_ = 0;
    unsigned long last_state_broadcast_ms_ = 0;
    unsigned long closed_entry_ms_ = 0;  


    // Backlash compensation
    float last_cmd_angle_ = 0.0f;
    int   last_cmd_dir_   = 0;
};

REGISTER_AVIONICS_DEVICE(DevEregControl);
