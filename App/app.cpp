#include "app.h"

#include <memory>
#include <cstdio>

#include "tim.h"
#include "i2c.h"
#include "adc.h"
#include "fdcan.h"

#include <cyphal/node/node_info_handler.h>
#include <cyphal/providers/G4CAN.h>

#include <uavcan/node/Mode_1_0.h>
#include <uavcan/node/Health_1_0.h>
#include <uavcan/si/unit/angle/Scalar_1_0.hpp>
#include <uavcan/primitive/scalar/Real32_1_0.hpp>
#include <uavcan/primitive/scalar/Integer32_1_0.hpp>
#include <uavcan/primitive/array/Integer32_1_0.hpp>
#include <uavcan/diagnostic/Record_1_1.hpp>

#include <voltbro/eeprom/eeprom.hpp>
#include <voltbro/encoders/hall_sensor/hall_sensor.h>
#include <voltbro/devices/inverter.hpp>

#include "config_ids.h"
#include "config_persist.h"
#include "heap_probe.h"
#include "loop_trace.h"
#include "motor_backend.h"
#include "motor_tuning.h"
#include "serial_line.h"


EEPROM eeprom(&hi2c4);

// Hall channels are wired ENC_1 -> pin_1, ENC_2 -> pin_2, ENC_3 -> pin_3, with
// the phase weights (B, C, A) below mapping the 3-bit Hall state onto the
// six-step commutation table. This order is hardware-dependent: if a motor
// coggs or refuses to drive, verify its Hall harness permutation first.
// CPR is one count per Hall state: six per electrical turn, so 6 * pole pairs.
HallSensor hall_sensor(
    24,
    false,
    ENC_1_GPIO_Port,
    ENC_1_Pin,
    ENC_2_GPIO_Port,
    ENC_2_Pin,
    ENC_3_GPIO_Port,
    ENC_3_Pin,
    {
        HallPhase::PHASE_B,
        HallPhase::PHASE_C,
        HallPhase::PHASE_A
    }
);

// Current-sense / bus-voltage front end. Every backend reads bus voltage from
// here to scale its PWM, so it must be constructed and handed to the motor
// (the backend's init() starts its ADC+DMA).
Inverter inverter(&hadc1);
DriveRuntimeConfig drive_runtime_config{};

DriveInfo drive_info {
    // Nm / A == V / (rad/s), and the firmware uses it as the back-EMF constant:
    // every voltage and speed budget derives from it (App/motor_limits.h).
    // MEASURED, not nameplate: hold steady speeds and fit the applied q-voltage
    // against the hall-derived shaft rate (the halls count the rotor, so no
    // gearbox or nameplate enters the measurement). On this module 2026-11-12,
    // with debug/bench_speed_sweep.txt: |u| = 6.34..6.41 V at 2.09..2.12 wheel
    // rad/s forward and 6.38 V at 2.09 reverse -> 0.0472..0.0482 V per rotor
    // rad/s over the whole range, i.e. 3.06 V per WHEEL rad/s.
    // The nameplate 0.069 was 44 % high, and because the speed ceiling is
    // (modulation limit - floor) / EMF it capped the drive at 0.1943 m/s where
    // the same 18.5 V rail and headroom reach 0.2795.
    .torque_const = 0.0478f,
    .max_current = 8,
    .max_torque = 1,
    .stall_current = 13,
    .stall_timeout = 3,
    .stall_tolerance = 0.2f,
    .calibration_voltage = 0.0f,
    .l_pins = std::array<GpioPin, 3>{
        GpioPin(INLA_GPIO_Port, INLA_Pin),
        GpioPin(INLB_GPIO_Port, INLB_Pin),
        GpioPin(INLC_GPIO_Port, INLC_Pin)
    },
    .en_pin = GpioPin(DRV_ENABLE_GPIO_Port, DRV_ENABLE_Pin),
    .common = {
        .ppairs = 4,
        .gear_ratio = 64
    }
};

std::unique_ptr<MotorBackend> motor;

/* ---- Runtime, CAN-tunable parameters (see ConfigSub / CONFIG_PORT below) ----
 * These have safe defaults so the node runs before any config message arrives;
 * the wheel master overwrites them at run time. Speeds on this node are wheel
 * rad/s — the wheel geometry lives in the cart, which converts its own linear
 * speeds to wheel rad/s before it commands a module. */

// Default velocity-PID gains (see motor_tuning.h for the per-implementation
// values). Overridden at run time by the config topic.
static PIDConfig make_default_pid_config() {
    return motor_tuning::default_velocity_pid_config();
}
static PIDConfig velocity_pid_config = make_default_pid_config();

// Integral anti-windup, in the backend's output unit (V on six-step, A on the
// libvoltbro FOC; SimpleFOC's PID clamps the integral together with its whole
// output and ignores this): the largest contribution the integral term may
// add. The regulator clamps the accumulated error (rad/s * s) instead, so the
// operator value is divided by Ki on every gain change.
static float pid_i_limit_v = velocity_pid_config.ki * velocity_pid_config.integral_error_lim;

// Live overcurrent / stall protection parameters behind ConfigId 5..11; the
// compiled defaults come from motor_tuning.h, the config topic and the
// EEPROM override them.
static current_guard::Config guard_config{
    .lpf_tf_s = motor_tuning::simplefoc_guard_lpf_tf_s,
    .peak_a = motor_tuning::simplefoc_oc_peak_a,
    .peak_ms = motor_tuning::simplefoc_oc_peak_ms,
    .sustain_a = motor_tuning::simplefoc_oc_sustain_a,
    .sustain_ms = motor_tuning::simplefoc_oc_sustain_ms,
    .stall_current_a = motor_tuning::simplefoc_stall_current_a,
    .stall_velocity_rad_s = motor_tuning::simplefoc_stall_velocity_rad_s,
    .stall_ms = motor_tuning::simplefoc_stall_ms,
};

static float integral_error_limit(float limit_v, float ki) {
    return ki > 0.0f ? limit_v / ki : 0.0f;
}

/* ---- Live config registry ---------------------------------------------------
 * One float per ConfigId: what apply_config_value last accepted, what the
 * serial `G` read-back reports and what the EEPROM record stores. Filled from
 * the compiled defaults at boot; the config topic, the serial channel and a
 * stored EEPROM record override it. */
static float config_values[CFG_ID_COUNT];

// Shadow of what the EEPROM record holds (see the persistence block below): an
// edit only marks the record dirty when it differs from this, so a GUI that
// keeps re-sending the values it read back never rewrites the cell. EEPROM
// endurance is the scarce resource here, not bandwidth.
static float stored_values[CFG_ID_COUNT];

static void init_config_defaults() {
    config_values[CFG_PID_KP] = velocity_pid_config.kp;
    config_values[CFG_PID_KI] = velocity_pid_config.ki;
    config_values[CFG_PID_KD] = velocity_pid_config.kd;
    config_values[CFG_PID_I_LIMIT] = pid_i_limit_v;
    config_values[CFG_OC_PEAK_A] = guard_config.peak_a;
    config_values[CFG_OC_PEAK_MS] = (float)guard_config.peak_ms;
    config_values[CFG_OC_SUSTAIN_A] = guard_config.sustain_a;
    config_values[CFG_OC_SUSTAIN_MS] = (float)guard_config.sustain_ms;
    config_values[CFG_STALL_CURRENT] = guard_config.stall_current_a;
    config_values[CFG_STALL_SPEED] = guard_config.stall_velocity_rad_s;
    config_values[CFG_STALL_MS] = (float)guard_config.stall_ms;
    config_values[CFG_VEL_LPF] = motor_tuning::simplefoc_velocity_lpf_tf;
    // Mirrors the MotorBackend façade's compiled speed-ramp default, rad/s².
    config_values[CFG_SPEED_RAMP] = motor_tuning::default_speed_ramp_rad_s2;
    config_values[CFG_TORQUE_RAMP] = motor_tuning::simplefoc_torque_ramp_a_s;
    config_values[CFG_BRAKE_CURRENT] = motor_tuning::simplefoc_brake_current_a;

    // Until a record says otherwise the compiled defaults are "what is stored":
    // the first edit that differs is what makes the record dirty.
    for (int32_t id = 0; id < CFG_ID_COUNT; ++id) {
        stored_values[id] = config_values[id];
    }
}

/* ---- Wheel parameters persisted in the on-board EEPROM ---------------------
 * The modules kept their runtime config in RAM only, so a power cycle reverted a
 * wheel to the compiled-in defaults. Writes are kept rare, because the EEPROM
 * cell endurance is what a tuning habit wears out:
 *  - only a value that differs from the stored record marks it dirty
 *    (mark_config_changed compares the registry with the shadow), so a GUI
 *    re-sending what it read back writes nothing;
 *  - edits are batched: a GUI session sends value after value and the record is
 *    written once, after CONFIG_SAVE_DEBOUNCE_MS of quiet;
 *  - the write waits for an idle drive (config_persist::drive_idle), because it
 *    stalls the loop ~14 ms and the bridge holds its last vector for that long.
 * A pending record is lost if the module loses power before it idles; the
 * values themselves are live in RAM from the moment they are accepted.
 *
 * The magic and the version reject an erased (0xFF) or foreign EEPROM.
 *
 * The record is the config-values registry below (one float per ConfigId), so
 * a new id only has to join the enum and the apply switch. The version rejects
 * a record written with a different CFG_ID_COUNT or layout: version 3 and
 * earlier kept named fields, version 4 lacks the normalized full-scale speed
 * and version 5 still carries the wheel diameter and the full-scale speed
 * (ids 0 and 16, retired with the rad/s command refactor), so all three are
 * rejected (the module falls back to its compiled defaults — the values are
 * re-tunable over the config topic). The value units follow the flashed
 * backend (V on six-step, A on the FOC builds), so a wheel moved between
 * backends needs its gains re-tuned, not re-read. */
struct StoredWheelConfig {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    float values[CFG_ID_COUNT];
};
static constexpr uint32_t WHEEL_CONFIG_MAGIC = 0x314E4C47u;  // "GLN1"
static constexpr uint16_t WHEEL_CONFIG_VERSION = 6;
static constexpr uint16_t WHEEL_CONFIG_ADDRESS = 0;
static constexpr millis_t CONFIG_SAVE_DEBOUNCE_MS = 1000;

// 0 = nothing pending; otherwise millis_32() of the last change.
static millis_t config_changed_at = 0;

static void load_stored_wheel_config();
static bool save_stored_wheel_config();

static void mark_config_changed() {
    bool differs = false;
    for (int32_t id = 0; id < CFG_ID_COUNT; ++id) {
        if (config_values[id] != stored_values[id]) {
            differs = true;
            break;
        }
    }
    if (!differs) {
        config_changed_at = 0;
        return;
    }
    const millis_t now = millis_32();
    config_changed_at = now ? now : 1;  // 0 is the "clean" sentinel
}

/// Write the pending config once the operator has stopped editing for a second
/// AND the drive is idle. A record write stalls the loop ~14 ms (K5 `persist`),
/// so it never happens under a running drive: the value is already live in RAM
/// and the record follows at the next idle moment.
static void service_config_persistence(millis_t now_ms) {
    if (!config_changed_at) return;
    if ((millis_t)(now_ms - config_changed_at) < CONFIG_SAVE_DEBOUNCE_MS) return;
    static bool deferred_logged = false;
    if (motor) {
        const config_persist::DriveState state{
            .speed_target_rad_s = motor->get_speed_target(),
            .applied_target_rad_s = motor->get_applied_speed_target(),
            .wheel_rate_rad_s = motor->get_velocity(),
            .open_loop_voltage_v = motor->get_voltage_point(),
        };
        if (!config_persist::drive_idle(state)) {
            if (!deferred_logged) {
                deferred_logged = true;
                serial_line_debug("eeprom: save deferred until the drive is idle");
            }
            return;
        }
    }
    if (save_stored_wheel_config()) {
        deferred_logged = false;
        config_changed_at = 0;
    }
    else {
        // The record stays pending: retry no faster than the debounce (a missing
        // or failing EEPROM must not turn into a write/log storm).
        config_changed_at = now_ms ? now_ms : 1;
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin == ENC_1_Pin || GPIO_Pin == ENC_2_Pin || GPIO_Pin == ENC_3_Pin) {
        hall_sensor.handle_hall_channel(GPIO_Pin);
    }
}

// Worst-case duration of each phase of the loop below, us (reported as `K5`).
// The drive's stutter is a periodic ~3 ms stall — measured at about one every
// 4..5 s — and knowing which phase absorbed it is the difference between a
// guess and a fix. Kept as a running maximum since boot: a stall is rare, so an
// average would hide it.
namespace {

enum LoopPhase: uint8_t { phase_pid, phase_update, phase_poll, phase_persist, phase_cyphal };

void loop_phase_timing(LoopPhase phase, micros_t& mark) {
    const micros_t now = micros_64();
    const int64_t elapsed = subtract_64(now, mark);
    mark = now;
    // A negative sample would pin the maximum forever, so drop it.
    if (elapsed < 0) {
        return;
    }
    const uint32_t elapsed_us = (uint32_t)elapsed;
    volatile loop_trace::Counters& counters = loop_trace::counters();
    volatile uint32_t* slot = nullptr;
    switch (phase) {
        case phase_pid: slot = &counters.phase_pid_max_us; break;
        case phase_update: slot = &counters.phase_update_max_us; break;
        case phase_poll: slot = &counters.phase_poll_max_us; break;
        case phase_persist: slot = &counters.phase_persist_max_us; break;
        case phase_cyphal: slot = &counters.phase_cyphal_max_us; break;
    }
    if (slot != nullptr && elapsed_us > *slot) {
        *slot = elapsed_us;
    }
}

}

[[noreturn]] void app() {
    start_timers();
    start_cyphal();

    // The config registry must hold the compiled defaults before any config
    // source (EEPROM record, CAN topic, serial `C`) overrides it.
    init_config_defaults();

    // The HallSensor ctor runs before GPIO clocks/inputs are initialized, so its
    // cached state is meaningless until we re-sample the pins here.
    hall_sensor.resync();

    // The EEPROM is probed for presence and, when it holds a stored wheel
    // config, that config is restored below; a missing or stuck EEPROM must not
    // block motor initialization forever.
    {
        const millis_t eeprom_wait_start = millis_32();
        while (!eeprom.is_connected() && (millis_32() - eeprom_wait_start) < 500) {
            HAL_Delay(2);
        }
    }

    motor = make_motor_backend(
        drive_runtime_config,
        drive_info,
        &htim1,
        inverter,
        hall_sensor,
        PIDConfig(velocity_pid_config)
    );

    serial_line_init();
    serial_line_debug("boot: motor init");
    HAL_IMPORTANT(motor->init())
    // The bridge comes up enabled: `motor.start()` pulses the driver's enable
    // line and leaves it asserted, and nothing disables it afterwards — a
    // latched gate-driver fault is cleared by the reset command (serial `Z`,
    // the CAN module command), which repeats this stop/start pulse. An enabled
    // wheel does not move on its own: the set-point is zero at boot and the
    // controller coasts while the target is zero.
    serial_line_debug("boot: bridge started");
    HAL_IMPORTANT(motor->start())

    // Last saved parameters win over the compiled-in defaults, so a wheel that
    // was tuned through the config GUI keeps its tuning across a power cycle.
    load_stored_wheel_config();

    serial_line_debug("boot: serial channel up");

    set_cyphal_mode(uavcan_node_Mode_1_0_OPERATIONAL);

    // Velocity PID is run at a fixed cadence so its dt is constant and stable.
    constexpr micros_t PID_PERIOD_US = 5000;  // 200 Hz
    static micros_t pid_time = 0;
    while(true) {
        // The control loop must not touch the free store: a newlib allocation
        // has no bounded cost, and losing a few milliseconds to it holds the
        // bridge on a stale voltage vector while the rotor turns through it.
        // Flagged here, counted by App/heap_probe.cpp (`K` reports it).
        heap_probe::hot(true);
        micros_t now = micros_64();
        micros_t phase_mark = now;

        EACH_N_MICROS(now, pid_time, PID_PERIOD_US, {
            const float dt = (float)PID_PERIOD_US * 1e-6f;
            motor->apply_speed_ramp(dt);
            motor->run_speed_loop(dt);
        })
        loop_phase_timing(phase_pid, phase_mark);

        motor->update();
        loop_phase_timing(phase_update, phase_mark);

        serial_line_poll(*motor);
        loop_phase_timing(phase_poll, phase_mark);

        const millis_t now_ms = millis_32();
        service_config_persistence(now_ms);
        loop_phase_timing(phase_persist, phase_mark);

        static millis_t fault_check_time = 0;
        if ((now_ms - fault_check_time) >= 50) {
            fault_check_time = now_ms;
            const bool driver_faulted =
                HAL_GPIO_ReadPin(DRV_FAULT_GPIO_Port, DRV_FAULT_Pin) == GPIO_PIN_RESET;
            const auto fault = motor->get_fault();
            set_cyphal_health(
                driver_faulted || fault != MotorFault::NONE ?
                    uavcan_node_Health_1_0_WARNING : uavcan_node_Health_1_0_NOMINAL
            );

            static auto reported_fault = MotorFault::NONE;
            if (fault != reported_fault) {
                const char* reason = "cleared";
                switch (fault) {
                    case MotorFault::NONE: break;
                    case MotorFault::INVALID_HALL: reason = "invalid Hall inputs (000/111)"; break;
                    case MotorFault::INVALID_SUPPLY: reason = "invalid bus voltage"; break;
                    case MotorFault::INVALID_COMMAND: reason = "non-finite voltage command"; break;
                    case MotorFault::STALLED: reason = "stalled; send zero to rearm"; break;
                    case MotorFault::OVERCURRENT: reason = "overcurrent; send zero to rearm"; break;
                    case MotorFault::DRIVER_FAULT: reason = "gate driver fault; reset to rearm"; break;
                }
                uavcan_diagnostic_Record_1_1 msg = {};
                msg.severity.value = fault == MotorFault::NONE ?
                    uavcan_diagnostic_Severity_1_0_INFO : uavcan_diagnostic_Severity_1_0_WARNING;
                char* text = reinterpret_cast<char*>(msg.text.elements);
                const size_t text_size = sizeof(msg.text.elements);
                const unsigned kicks = motor->get_recovery_attempts();
                if (kicks == 0) {
                    msg.text.count = std::snprintf(
                        text, text_size, "%s: %s", motor->name(), reason
                    );
                }
                else {
                    msg.text.count = std::snprintf(
                        text, text_size, "%s: %s; kicks=%u", motor->name(), reason, kicks
                    );
                }
                static CanardTransferID fault_transfer_id = 0;
                get_interface()->send_msg<uavcan_diagnostic_Record_1_1>(
                    &msg, uavcan_diagnostic_Record_1_1_FIXED_PORT_ID_, &fault_transfer_id
                );
                reported_fault = fault;
            }
        }

        cyphal_loop();
        loop_phase_timing(phase_cyphal, phase_mark);
        heap_probe::hot(false);
    }
}

// libcxxcanard no longer provides TYPE_ALIAS: subscriptions take the raw DSDL
// types directly (AbstractSubscription<uavcan_primitive_scalar_Real32_1_0>).
using Real32 = uavcan_primitive_scalar_Real32_1_0;
using Int32 = uavcan_primitive_scalar_Integer32_1_0;
using Int32Array = uavcan_primitive_array_Integer32_1_0;
using WheelAngle = uavcan_si_unit_angle_Scalar_1_0;
static constexpr CanardPortID WHEEL_ANGLE_PORT = 7100;  // accumulated wheel angle since boot, rad
static constexpr CanardPortID VELOCITY_PORT = 7200;     // wheel angular velocity, rad/s
static constexpr CanardPortID SPEED_CMD_PORT = 4000;    // wheel speed command, rad/s
static constexpr CanardPortID DIRECT_SPEED_CMD_PORT = 4050;  // open-loop voltage command, V (debug only)
static constexpr CanardPortID CONFIG_PORT = 4100;       // runtime config set / read request (see ConfigSub)
static constexpr CanardPortID CONFIG_REPLY_PORT = 4150; // current config value reply (see ConfigSub)
static constexpr CanardPortID COMMAND_PORT = 4200;      // module command (see CommandSub)
static constexpr CanardPortID COMMAND_REPLY_PORT = 4250; // module command reply (see CommandSub)

// Command codes for COMMAND_PORT, mirrored as MODULE_CMD_* in
// mods/config_defs.lua (tests/config_defs.lua checks the two stay in step).
static constexpr int32_t MODULE_CMD_CALIBRATE = 1;
static constexpr int32_t MODULE_CMD_RESET = 2;

// Apply a single decoded config value to the live parameters. Returns whether
// the value was accepted; the serial channel answers ERR on a rejection, the
// CAN handler just ignores it.
static bool apply_config_value(int32_t id, float value) {
    if (id < 0 || id >= CFG_ID_COUNT || !std::isfinite(value)) {
        return false;
    }

    if (id >= CFG_OC_PEAK_A && id <= CFG_STALL_MS) {
        // Protection parameters must be positive-domain and castable to their
        // fixed-point windows; a zero trip level would latch on the idle
        // offsets and a zero velocity ceiling would stall on any command, so
        // those are rejected as well.
        if (value < 0.0f || value > 1.0e6f) {
            return false;
        }
        current_guard::Config guard = guard_config;
        switch (id) {
            case CFG_OC_PEAK_A:     guard.peak_a = value; break;
            case CFG_OC_PEAK_MS:    guard.peak_ms = (uint32_t)value; break;
            case CFG_OC_SUSTAIN_A:  guard.sustain_a = value; break;
            case CFG_OC_SUSTAIN_MS: guard.sustain_ms = (uint32_t)value; break;
            case CFG_STALL_CURRENT: guard.stall_current_a = value; break;
            case CFG_STALL_SPEED:   guard.stall_velocity_rad_s = value; break;
            case CFG_STALL_MS:      guard.stall_ms = (uint32_t)value; break;
            default: return false;
        }
        if (guard.peak_a <= 0.0f || guard.sustain_a <= 0.0f ||
            guard.stall_current_a <= 0.0f || guard.stall_velocity_rad_s <= 0.0f) {
            return false;
        }
        guard_config = guard;
        if (motor) {
            motor->set_current_guard(guard);
        }
        config_values[id] = value;
        mark_config_changed();
        return true;
    }

    switch (id) {
        case CFG_PID_KP: {
            PIDConfig pid = velocity_pid_config;
            pid.kp = value;
            velocity_pid_config = pid;
            break;
        }
        case CFG_PID_KI: {
            PIDConfig pid = velocity_pid_config;
            pid.ki = value;
            velocity_pid_config = pid;
            break;
        }
        case CFG_PID_KD: {
            PIDConfig pid = velocity_pid_config;
            pid.kd = value;
            velocity_pid_config = pid;
            break;
        }
        case CFG_PID_I_LIMIT:
            if (value < 0.0f) return false;
            pid_i_limit_v = value;
            break;
        case CFG_VEL_LPF:
            if (!motor || !motor->set_velocity_lpf(value)) {
                return false;
            }
            break;
        case CFG_SPEED_RAMP:
            // The façade asserts a positive ramp, so the range is checked here.
            // Wheel rad/s².
            if (!(value > 0.0f) || value > 100.0f || !motor) {
                return false;
            }
            motor->set_speed_ramp(value);
            break;
        case CFG_TORQUE_RAMP:
            if (!motor || !motor->set_torque_ramp(value)) {
                return false;
            }
            break;
        case CFG_BRAKE_CURRENT:
            if (!motor || !motor->set_brake_current(value)) {
                return false;
            }
            break;
        default:
            return false;  // unknown or retired id: ignore
    }
    if (id >= CFG_PID_KP && id <= CFG_PID_I_LIMIT) {
        // Ki may have just changed, so the error-domain clamp is re-derived
        // from the output-domain one every time.
        velocity_pid_config.integral_error_lim =
            integral_error_limit(pid_i_limit_v, velocity_pid_config.ki);
        if (motor) {
            motor->set_velocity_pid(velocity_pid_config);
        }
    }
    config_values[id] = value;
    mark_config_changed();
    return true;
}

/// Restore the parameters the wheel ran with before the last power cycle.
static void load_stored_wheel_config() {
    if (!eeprom.is_connected()) {
        serial_line_debug("eeprom: absent, wheel config stays at defaults");
        return;
    }
    StoredWheelConfig stored{};
    if (eeprom.read<StoredWheelConfig>(&stored, WHEEL_CONFIG_ADDRESS) != HAL_OK) {
        serial_line_debug("eeprom: read failed, wheel config stays at defaults");
        return;
    }
    if (stored.magic != WHEEL_CONFIG_MAGIC || stored.version != WHEEL_CONFIG_VERSION) {
        serial_line_debug("eeprom: nothing stored, wheel config stays at defaults");
        return;
    }
    for (int32_t id = 0; id < CFG_ID_COUNT; ++id) {
        // A backend without a knob rejects its value and keeps the default.
        (void)apply_config_value(id, stored.values[id]);
    }
    config_changed_at = 0;  // restored, not an edit that needs writing back
    // The restored values are what the record holds; a value the backend
    // rejected keeps its default and is not rewritten at boot either.
    for (int32_t id = 0; id < CFG_ID_COUNT; ++id) {
        stored_values[id] = config_values[id];
    }
    serial_line_debug("eeprom: wheel config restored");
}

/// Persist the live wheel parameters. A failed write is logged, not fatal: the
/// drive keeps running on the values it already has, and the caller keeps the
/// record pending. Returns whether the record reached the EEPROM.
static bool save_stored_wheel_config() {
    if (!eeprom.is_connected()) {
        serial_line_debug("eeprom: absent, wheel config not saved");
        return false;
    }
    StoredWheelConfig stored{};
    stored.magic = WHEEL_CONFIG_MAGIC;
    stored.version = WHEEL_CONFIG_VERSION;
    stored.reserved = 0;
    for (int32_t id = 0; id < CFG_ID_COUNT; ++id) {
        stored.values[id] = config_values[id];
    }
    if (eeprom.write<StoredWheelConfig>(&stored, WHEEL_CONFIG_ADDRESS) != HAL_OK) {
        serial_line_debug("eeprom: write failed");
        return false;
    }
    for (int32_t id = 0; id < CFG_ID_COUNT; ++id) {
        stored_values[id] = config_values[id];
    }
    serial_line_debug("eeprom: wheel config saved");
    return true;
}

bool app_apply_config(int32_t id, float value) {
    return apply_config_value(id, value);
}

bool app_get_config(int32_t id, float& value) {
    if (id < 0 || id >= CFG_ID_COUNT) {
        return false;
    }
    value = config_values[id];
    return true;
}

void in_loop_reporting(millis_t current_t) {
    static millis_t report_time = 0;
    static const auto node_id = get_node_id();
    if ((current_t - report_time) >= (50)) {
        // Absolute wheel angle since boot, rad — the odometry input on the
        // Pi. The raw Hall count wraps per revolution and is useless as a
        // position; the cart differences this value and scales it with its
        // own wheel radius.
        WheelAngle angle_msg = {};
        angle_msg.radian = motor->get_wheel_angle();
        static CanardTransferID angle_transfer_id = 0;
        get_interface()->send_msg<WheelAngle>(
            &angle_msg, WHEEL_ANGLE_PORT + node_id, &angle_transfer_id
        );

        // Wheel angular velocity, rad/s: the unit every speed command and
        // every speed report on this node speaks.
        Real32 velocity_msg = {};
        velocity_msg.value = motor->get_velocity();
        static CanardTransferID velocity_transfer_id = 0;
        get_interface()->send_msg<Real32>(&velocity_msg, VELOCITY_PORT + node_id, &velocity_transfer_id);

        report_time = current_t;
    }
}

// Target wheel speed command, wheel rad/s. Enters closed-loop speed
// regulation; the backend resets its regulator when the mode changes so a
// stale integral from a previous set-point does not kick the motor.
class SpeedCommandSub: public AbstractSubscription<Real32> {
public:
    SpeedCommandSub(InterfacePtr interface, CanardPortID port_id): AbstractSubscription<Real32>(interface, port_id) {};
    void handler(const Real32& msg, CanardRxTransfer*) override {
        if (!motor) {
            return;
        }
        serial_line_debug("can speed_cmd", msg.value);
        motor->set_speed_target(msg.value);
    }
};

// Direct open-loop voltage command, V. Leaves speed regulation and feeds the
// voltage straight to the motor. DEBUG ONLY — for bring-up and tuning through
// the tuner/bench tools; no production drive path may use it.
class DirectSpeedCommandSub: public AbstractSubscription<Real32> {
public:
    DirectSpeedCommandSub(InterfacePtr interface, CanardPortID port_id): AbstractSubscription<Real32>(interface, port_id) {};
    void handler(const Real32& msg, CanardRxTransfer*) override {
        if (!motor) {
            return;
        }
        serial_line_debug("can direct_cmd", msg.value);
        motor->set_voltage_point(msg.value);
    }
};

// Encode a config value the same way the sender does (mods/rational.lua:
// 1e6 precision, reduced), so a reply is the same {id, num, den} triple the
// set command carries and the sender can round-trip it. Saturates instead of
// overflowing int32: no real config value is anywhere near the edge.
static void config_value_rational(float value, int32_t& num, int32_t& den) {
    const double scaled = (double)value * 1.0e6;
    double rounded = (scaled >= 0.0) ? std::floor(scaled + 0.5) : std::ceil(scaled - 0.5);
    const double int32_max = 2147483647.0;
    if (rounded > int32_max) rounded = int32_max;
    if (rounded < -int32_max - 1.0) rounded = -int32_max - 1.0;
    int64_t n = (int64_t)rounded;
    int64_t d = 1000000;
    int64_t a = n < 0 ? -n : n;
    int64_t b = d;
    while (b != 0) {
        const int64_t t = a % b;
        a = b;
        b = t;
    }
    if (a > 1) {
        n /= a;
        d /= a;
    }
    num = (int32_t)n;
    den = (int32_t)d;
}

// Runtime configuration: one { id, numerator, denominator } triple per
// message. A triple whose numerator is CFG_READ_REQUEST_NUM is a read request:
// the live value of `id` is answered on CONFIG_REPLY_PORT as the same triple
// shape, so the CAN tuner reads values back through the very command it uses
// to write them.
class ConfigSub: public AbstractSubscription<Int32Array> {
public:
    ConfigSub(InterfacePtr interface, CanardPortID port_id): AbstractSubscription<Int32Array>(interface, port_id) {};
    void handler(const Int32Array& msg, CanardRxTransfer*) override {
        if (msg.value.count < 3) {
            return;
        }
        const int32_t id          = msg.value.elements[0];
        const int32_t numerator   = msg.value.elements[1];
        const int32_t denominator = msg.value.elements[2];
        if (numerator == CFG_READ_REQUEST_NUM) {
            if (id < 0 || id >= CFG_ID_COUNT) {
                return;
            }
            Int32Array reply = {};
            int32_t num = 0;
            int32_t den = 1;
            config_value_rational(config_values[id], num, den);
            reply.value.elements[0] = id;
            reply.value.elements[1] = num;
            reply.value.elements[2] = den;
            reply.value.count = 3;
            static CanardTransferID reply_transfer_id = 0;
            get_interface()->send_msg<Int32Array>(
                &reply, CONFIG_REPLY_PORT + get_node_id(), &reply_transfer_id
            );
            return;
        }
        if (denominator == 0) {
            return;
        }
        apply_config_value(id, (float)numerator / (float)denominator);
    }
};

// Module commands that are more than a set-point: calibration and the driver
// reset. One Integer32 whose value is the command code; the reply repeats the
// code on COMMAND_REPLY_PORT, negated when the module refused (calibration
// while the bridge is fault-parked, a reset the backend could not complete),
// so the cart's tuner can surface the verdict. Unknown codes are dropped like
// any other malformed message.
class CommandSub: public AbstractSubscription<Int32> {
public:
    CommandSub(InterfacePtr interface, CanardPortID port_id): AbstractSubscription<Int32>(interface, port_id) {};
    void handler(const Int32& msg, CanardRxTransfer*) override {
        if (!motor) {
            return;
        }
        bool ok = false;
        switch (msg.value) {
            case MODULE_CMD_CALIBRATE:
                serial_line_debug("can module_cmd: calibrate");
                ok = motor->auto_calibrate();
                break;
            case MODULE_CMD_RESET:
                serial_line_debug("can module_cmd: reset");
                ok = motor->reset_driver();
                break;
            default:
                return;
        }
        Int32 reply = {};
        reply.value = ok ? msg.value : -msg.value;
        static CanardTransferID reply_transfer_id = 0;
        get_interface()->send_msg<Int32>(
            &reply, COMMAND_REPLY_PORT + get_node_id(), &reply_transfer_id
        );
    }
};

ReservedObject<NodeInfoReader> node_info_reader;
ReservedObject<SpeedCommandSub> speed_cmd_sub;
ReservedObject<DirectSpeedCommandSub> direct_speed_cmd_sub;
ReservedObject<ConfigSub> config_sub;
ReservedObject<CommandSub> command_sub;

void setup_subscriptions() {
    HAL_FDCAN_ConfigGlobalFilter(
        &hfdcan1,
        FDCAN_REJECT,
        FDCAN_REJECT,
        FDCAN_REJECT_REMOTE,
        FDCAN_REJECT_REMOTE
    );

    auto cyphal_interface = get_interface();
    const auto node_id = get_node_id();

    speed_cmd_sub.create(cyphal_interface, SPEED_CMD_PORT + node_id);
    direct_speed_cmd_sub.create(cyphal_interface, DIRECT_SPEED_CMD_PORT + node_id);
    config_sub.create(cyphal_interface, CONFIG_PORT + node_id);
    command_sub.create(cyphal_interface, COMMAND_PORT + node_id);

    node_info_reader.create(
        cyphal_interface,
        "org.voltbro.bldc_6step_example",
        uavcan_node_Version_1_0{1, 0},
        uavcan_node_Version_1_0{1, 0},
        uavcan_node_Version_1_0{1, 0},
        0
    );

    // One extended-ID acceptance filter per RX subscription. Cyphal uses
    // extended IDs and the global filter rejects everything unmatched, so a
    // missing slot = a silently dead topic. Publishers are TX-only and need no
    // filter. Keep this list <= hfdcan1.Init.ExtFiltersNbr (see fdcan.c; the
    // G4 hardware max is 8).
    const CanardFilter rx_filters[] = {
        node_info_reader->make_filter(node_id),
        direct_speed_cmd_sub->make_filter(node_id),
        speed_cmd_sub->make_filter(node_id),
        config_sub->make_filter(node_id),
        command_sub->make_filter(node_id),
    };
    static_assert(
        sizeof(rx_filters) / sizeof(rx_filters[0]) <= 8,
        "more RX subscriptions than FDCAN extended filter slots (max 8); "
        "raise hfdcan1.Init.ExtFiltersNbr or drop a subscription"
    );

    for (uint32_t i = 0; i < sizeof(rx_filters) / sizeof(rx_filters[0]); ++i) {
        HAL_IMPORTANT(apply_filter(i, &hfdcan1, rx_filters[i]))
    }
}
