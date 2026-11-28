#pragma once

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>

#include "main.h"

#include "current_guard.h"
#include "motor_tuning.h"

#include <voltbro/devices/inverter.hpp>
#include <voltbro/encoders/hall_sensor/hall_sensor.h>
#include <voltbro/math/regulators/pid.hpp>
#include <voltbro/motors/bldc/bldc.h>

/*
 * Backend-independent face of the wheel-drive control loop. Exactly one
 * implementation is compiled in, selected by VB_MOTOR_IMPL in CMakeLists.txt:
 *
 *   sixstep      (default) libvoltbro SixStepController + external velocity PID
 *   simplefoc    vendored Arduino-FOC (SimpleFOC) BLDCMotor over our bridge
 *   voltbro-foc  libvoltbro FOC (CORDIC, current control, internal velocity loop)
 *
 * Speed is wheel angular velocity (rad/s) on this interface and everywhere
 * past it. The wheel geometry lives OUTSIDE the module: the cart knows the
 * wheel radius, computes in linear speed and converts to wheel rad/s right
 * before it commands a module, so no backend, config id or command topic ever
 * sees a radius. Travel is the same story: the module reports the accumulated
 * wheel angle in radians and the cart turns it into metres.
 */
enum class MotorFault: uint8_t {
    NONE,
    INVALID_HALL,
    INVALID_SUPPLY,
    INVALID_COMMAND,
    STALLED,
    OVERCURRENT,
    // The gate driver's own FAULT output is asserted: it has switched the
    // bridge off by itself. Latched until the driver is re-armed (the reset
    // command: serial `Z`, the CAN module command).
    DRIVER_FAULT,
};

// Loop internals for the serial diagnostics line (`V1`): one snapshot per
// telemetry tick. Everything is in the loop's own units so the numbers can
// be compared against the set-points the operator sent.
struct MotorDiagnostics {
    float speed_target_rad_s = 0.0f;   // ramped speed set-point, wheel rad/s
    float q_current_setpoint_a = 0.0f; // velocity PID output (q-current demand)
    float q_current_a = 0.0f;          // filtered q (torque) current
    float d_current_a = 0.0f;          // filtered d current (should stay ~0)
    // Filtered phase-current magnitude. This is the input of the overcurrent
    // and stall guards; it shows a current the d/q split hides, e.g. a locked
    // rotor parking its current on the d axis.
    float phase_current_a = 0.0f;
    float q_voltage_v = 0.0f;          // q voltage the current loop applies
    float d_voltage_v = 0.0f;
    float bus_voltage_v = 0.0f;        // inverter bus reading, V
    int32_t hall_counts = 0;           // absolute rotor count since boot
};

class MotorBackend {
public:
    MotorBackend() = default;
    virtual ~MotorBackend() = default;

    virtual const char* name() const = 0;

    virtual HAL_StatusTypeDef init() = 0;
    virtual HAL_StatusTypeDef start() = 0;
    virtual HAL_StatusTypeDef stop() = 0;

    // Zero both set-points and re-arm the bridge. There is no enable command:
    // the module runs enabled from boot and only a fault parks the bridge. The
    // gate driver's latched fault clears solely through its enable pulse,
    // which stop() + start() replays (the old E0->E1 sequence). True when the
    // re-arm completed.
    bool reset_driver() {
        set_speed_target(0.0f);
        set_voltage_point(0.0f);
        return stop() == HAL_OK && start() == HAL_OK;
    }

    virtual void update() = 0;

    // Target wheel speed, wheel rad/s — the unit every command source uses
    // (serial `T`, Cyphal 4000, the cart runtime). The façade ramps the value
    // it actually applies towards this one (see apply_speed_ramp), so a step
    // command cannot ask for an acceleration the drive cannot deliver; the
    // six-step stall watchdog reads such a jump as a stalled start. A stop
    // (zero) also parks the open-loop voltage channel: a stopped wheel is the
    // one state nothing else may disturb. Non-finite commands are stops.
    void set_speed_target(float wheel_rad_s) {
        if (!std::isfinite(wheel_rad_s)) {
            wheel_rad_s = 0.0f;
        }
        apply_target(wheel_rad_s);
    }

    // Ramp rate of the applied set-point, wheel rad/s² (config id 13).
    void set_speed_ramp(float rad_s2) {
        assert(rad_s2 > 0.0f);
        speed_ramp_rad_s2 = rad_s2;
    }

    // Advance the applied set-point by at most `speed_ramp_rad_s2 * dt_s`
    // towards the commanded one. Call once per speed-loop period, before
    // run_speed_loop.
    //
    // The commanded value is clamped to the ceiling the backend reports
    // (get_speed_ceiling): past it the current loops have no voltage
    // authority and the phase current is set by the back-EMF instead, which
    // is how a high target used to end at the gate driver's own fault. The
    // speed limit itself is the cart's business — it converts its own linear
    // limit to wheel rad/s before sending. A clamped target is visible
    // through is_target_clamped().
    void apply_speed_ramp(float dt_s) {
        if (!(dt_s > 0.0f)) return;
        const float target = std::clamp(speed_target_rad_s, -speed_ceiling_rad_s, speed_ceiling_rad_s);
        target_clamped = std::abs(target - speed_target_rad_s) > 1.0e-6f;
        const float step = speed_ramp_rad_s2 * dt_s;
        float applied = speed_applied_rad_s;
        if (applied < target) applied = std::min(target, applied + step);
        else if (applied > target) applied = std::max(target, applied - step);
        if (applied == speed_applied_rad_s) return;
        speed_applied_rad_s = applied;
        set_wheel_speed_target(applied);
    }

    // Set-point the drive is actually regulating right now, wheel rad/s.
    float get_applied_speed_target() const {
        return speed_applied_rad_s;
    }

    // Set-point the caller last commanded, wheel rad/s (before the ceiling
    // clamp).
    float get_speed_target() const {
        return speed_target_rad_s;
    }

    // Largest wheel speed the backend can still regulate, wheel rad/s. The
    // backend derives it from the live modulation ceiling and the drive's EMF
    // constant and reports it here (SimpleFOC does it on every pass);
    // infinite on a backend with no such model.
    float get_speed_ceiling() const {
        return speed_ceiling_rad_s;
    }

    // True while the commanded target is being held at that ceiling.
    bool is_target_clamped() const {
        return target_clamped;
    }

    // Open-loop phase voltage, V — the debug/bench channel (serial `Q`,
    // Cyphal 4050). NOT a control path: production code must not drive a
    // wheel with it, only the tuner and the bench scripts may. It takes the
    // bridge from the speed loop — the latched speed target is cleared here,
    // so the 200 Hz ramp cannot switch the drive back into speed mode a
    // period later (which is what used to kill a `Q` within 5 ms of issuing
    // it while a speed target was latched). A later speed command hands the
    // bridge back through release_voltage().
    void set_voltage_point(float volts) {
        speed_target_rad_s = 0.0f;
        speed_applied_rad_s = 0.0f;
        voltage_active = std::isfinite(volts) && volts != 0.0f;
        apply_voltage_point(volts);
    }

    virtual void run_speed_loop(float dt_s) = 0;
    virtual void set_velocity_pid(const PIDConfig& config) = 0;

    // Measured-velocity low-pass that the velocity PID closes over, s
    // (SimpleFOC's LPF_velocity). It is part of the loop: a time constant that
    // is long against the acceleration the drive delivers shows up as a
    // set-point error while ramping and as overshoot when the ramp ends. Bench
    // knob (serial `L`); false when the backend has no such filter.
    virtual bool set_velocity_lpf(float tf_s) {
        (void)tf_s;
        return false;
    }

    // Slew of the velocity loop's output (the q-current set-point), A/s: the
    // soft start that keeps a PID step from slamming the bridge. Config id 14;
    // false when the backend's speed loop has no output ramp.
    virtual bool set_torque_ramp(float a_s) {
        (void)a_s;
        return false;
    }

    // Braking-current ceiling, A: the largest torque the speed loop may demand
    // against the measured rotation. That torque is regenerative — it pumps
    // energy back into the rail — so on a supply that cannot sink it this
    // stays far under the drive's current limit, and 0 leaves a moving wheel
    // to coast. Config id 15; false when the backend does not clamp by motion.
    virtual bool set_brake_current(float a) {
        (void)a;
        return false;
    }

    // One-shot bench calibration over the serial `A` command: characterise the
    // motor's R/L from the live phase currents and re-tune the current
    // regulators from them (SimpleFOC's characteriseMotor/tuneCurrentController).
    // False when the backend cannot (no current sense) or will not (driver
    // disabled) run it; the measured values arrive as serial debug lines. It
    // blocks for seconds with the bridge energised — bench use, wheel lifted.
    virtual bool auto_calibrate() { return false; }

    // Wheel angular velocity, rad/s.
    virtual float get_velocity() const = 0;

    // Wheel (output shaft) angle, rad — accumulated since boot, signed. The
    // odometry input: the cart differences it per wheel and scales with its
    // own wheel radius.
    virtual float get_wheel_angle() const = 0;

    // Open-loop voltage the backend is applying right now, V (magnitude; 0 on a
    // backend without the channel, and 0 while the speed loop owns the bridge).
    virtual float get_voltage_point() const { return 0.0f; }

    virtual MotorFault get_fault() const { return MotorFault::NONE; }
    virtual uint8_t get_recovery_attempts() const { return 0; }

    // Measured q-axis (torque) current, A, for bench telemetry. NAN when the
    // backend has no current measurement (six-step); the serial `S` line
    // appends an ` i=<A>` field only when this returns a finite value.
    // Non-const because a backend may sample hardware on the call; the
    // SimpleFOC implementation returns a value cached by update().
    virtual float get_torque_current() { return NAN; }

    // Bench diagnostics of the drive loop (serial `V1` mode). They separate a
    // velocity-loop limit cycle — set-point and measured q-current swinging
    // together — from a current-loop or angle fault, where the measured
    // current stops following its set-point or a large d-axis current appears.
    // False when the backend cannot provide them.
    virtual bool get_diagnostics(MotorDiagnostics& diagnostics) {
        (void)diagnostics;
        return false;
    }

    // Runtime overcurrent/stall protection parameters (CAN config topic /
    // serial `C`, EEPROM-backed). Backends feed the guard from their current
    // measurement in update(); a backend without one leaves it inert.
    virtual void set_current_guard(const current_guard::Config& config) {
        guard.configure(config);
    }

protected:
    // Overcurrent / stall protection, shared by the backends that measure
    // phase current (SimpleFOC's current sense, the six-step Inverter front
    // end). Defaults come from motor_tuning.h; set_current_guard() overrides.
    current_guard::Guard guard{
        current_guard::Config{
            .lpf_tf_s = motor_tuning::simplefoc_guard_lpf_tf_s,
            .peak_a = motor_tuning::simplefoc_oc_peak_a,
            .peak_ms = motor_tuning::simplefoc_oc_peak_ms,
            .sustain_a = motor_tuning::simplefoc_oc_sustain_a,
            .sustain_ms = motor_tuning::simplefoc_oc_sustain_ms,
            .stall_current_a = motor_tuning::simplefoc_stall_current_a,
            .stall_velocity_rad_s = motor_tuning::simplefoc_stall_velocity_rad_s,
            .stall_ms = motor_tuning::simplefoc_stall_ms,
        }
    };

    // Backends report the largest wheel speed they can regulate here, wheel
    // rad/s (SimpleFOC: motor_limits::reachable_wheel_rate of the live
    // modulation ceiling). A non-finite or non-positive report stops the
    // drive: every target clamps to it.
    void set_speed_ceiling(float rad_s) {
        speed_ceiling_rad_s = (std::isfinite(rad_s) && rad_s > 0.0f) ? rad_s : 0.0f;
    }

    // Wheel angular velocity set-point, rad/s, produced by the speed ramp.
    virtual void set_wheel_speed_target(float wheel_rad_s) = 0;
    // Clear the regulator state of the running speed loop, if any.
    virtual void reset_speed_regulator() = 0;

    // Drive the phases open-loop at `volts` (see set_voltage_point; debug and
    // bench only). Zero volts coasts through the backend's own gentle-stop
    // path. A non-finite value is reported by the backend (fault), not
    // silently rounded.
    virtual void apply_voltage_point(float volts) = 0;

    // Park the open-loop voltage channel: called when a speed command takes
    // the bridge back, and when a zero speed command stops the drive while a
    // voltage is active. The default stops the channel the same way a
    // `Q0`/`X` does, so the handoff inherits the operator-stop semantics
    // (coast through the current loop on SimpleFOC, never an instant 0 V).
    virtual void release_voltage() {
        apply_voltage_point(0.0f);
    }

private:
    // Single place every speed command goes through, so the immediate-stop
    // and channel-exclusivity rules cannot be bypassed.
    void apply_target(float wheel_rad_s) {
        speed_target_rad_s = wheel_rad_s;
        if (wheel_rad_s != 0.0f) {
            if (voltage_active) {
                // A speed command takes the bridge back from the open-loop
                // channel; the ramp then re-enters speed mode from zero.
                voltage_active = false;
                release_voltage();
            }
            return;
        }
        // A stop must not wait for the ramp. The regulator is cleared too:
        // the loop is positional (its output is the voltage set-point), so
        // an integral wound up while driving would push the wheel forward
        // against the brake and the wheel would coast for seconds. A stop
        // outranks the open-loop channel as well, so it parks an active
        // voltage too — and once everything is already stopped it is a
        // no-op, so an idle zero stream from a command source cannot reset
        // a regulator that has nothing left to reset.
        if (voltage_active) {
            voltage_active = false;
            release_voltage();
        }
        if (speed_applied_rad_s == 0.0f) {
            return;
        }
        speed_applied_rad_s = 0.0f;
        set_wheel_speed_target(0.0f);
        reset_speed_regulator();
    }

    float speed_target_rad_s = 0.0f;  // commanded set-point, wheel rad/s
    float speed_applied_rad_s = 0.0f; // ramped set-point handed to the backend
    // True while the open-loop voltage channel owns the bridge: set by
    // set_voltage_point, cleared by a speed command or a stop.
    bool voltage_active = false;
    // Ceiling the backend reports (see get_speed_ceiling); the routed target is
    // clamped to it. Infinite until a backend says otherwise.
    float speed_ceiling_rad_s = std::numeric_limits<float>::infinity();
    bool target_clamped = false;
    // The slope is a compromise: the six-step watchdog needs Hall progress
    // within NO_PROGRESS_MS (500 ms) of a command and a friction-bound wheel
    // does not move at all from a 1 V step, while a steeper ramp lurches the
    // cart. 5 rad/s² still asks for 2.5 rad/s of set-point at that deadline,
    // which saturates the demand on a stalled wheel.
    float speed_ramp_rad_s2 = motor_tuning::default_speed_ramp_rad_s2;
};

std::unique_ptr<MotorBackend> make_motor_backend(
    DriveRuntimeConfig& runtime_config,
    DriveInfo& drive_info,
    TIM_HandleTypeDef* htim,
    BaseInverter& inverter,
    HallSensor& hall,
    const PIDConfig& velocity_pid
);
