// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#include "linear_encoder_module.h"

#include "Error.h"
#include "Event.h"
#include "Logging.h"
#include "Machine/Axes.h"
#include "Machine/MachineConfig.h"  // config
#include "MotionControl.h"          // mc_critical
#include "Protocol.h"               // protocol_execute_realtime, protocol_send_event
#include "Settings.h"               // ReportCommand, UserCommand, anyState
#include "State.h"                  // state_is
#include "Stepping.h"
#include "System.h"  // get_axis_steps, sys

#include <cstdlib>  // malloc
#include <cstring>

using Machine::Stepping;

namespace {
    const uint32_t CONTROL_PERIOD_US = 1000;  // the controller runs on every n-th sample
    const uint32_t FAULT_RETRY_STEPS = 20;    // send the event again if nobody has handled it

    // The instance that $Encoder/Read reads from
    LinearEncoders* instance           = nullptr;
    bool            command_registered = false;

    const char* axis_name(axis_t axis) {
        return Machine::Axes::axisName(axis);
    }

    // Pure report: runs while the machine is moving, does not wait for the planner
    Error read_encoders(const char* value, AuthenticationLevel auth_level, Channel& out) {
        if (instance) {
            instance->report(out);
        }
        return Error::Ok;
    }

    // Commanded position for the measurement; called by the sampler task
    int32_t read_axis_steps(int axis) {
        return get_axis_steps(axis_t(axis));
    }

    // $EB and $EE are UserCommands, so the planner is already drained here,
    // but a jog can still be executing its last segments
    void wait_for_jog_end() {
        while (state_is(State::Jog) && !sys.abort()) {
            protocol_execute_realtime();
        }
    }

    Error begin_command(const char* value, AuthenticationLevel auth_level, Channel& out) {
        if (instance) {
            wait_for_jog_end();
            instance->begin_measurement(out);
        }
        return Error::Ok;
    }

    Error end_command(const char* value, AuthenticationLevel auth_level, Channel& out) {
        if (instance) {
            wait_for_jog_end();
            instance->end_measurement(out);
        }
        return Error::Ok;
    }

    Error correction_command(const char* value, AuthenticationLevel auth_level, Channel& out) {
        if (instance) {
            instance->report_correction(out);
        }
        return Error::Ok;
    }

    // Sampler task
    void sample_hook() {
        if (instance) {
            instance->control();
        }
    }

    // Main task
    void on_encoder_fault() {
        if (instance) {
            instance->handle_faults();
        }
    }
    const NoArgEvent encoderFaultEvent { on_encoder_fault };

    Error graph_command(const char* value, AuthenticationLevel auth_level, Channel& out) {
        if (instance) {
            instance->print_graph(out);
        }
        return Error::Ok;
    }
}

void LinearEncoderAxis::group(Configuration::HandlerBase& handler) {
    // @config a_pin
    // @default NO_PIN
    // @pin_attributes input
    // Encoder channel A. Must be a native GPIO. Pin attributes are ignored here.
    handler.item("a_pin", _a_pin);

    // @config b_pin
    // @default NO_PIN
    // @pin_attributes input
    // Encoder channel B. Must be a native GPIO. Pin attributes are ignored here.
    handler.item("b_pin", _b_pin);

    // @config um_per_count
    // @default 1.0
    // Distance in micrometers of one count after x4 quadrature decoding.
    handler.item("um_per_count", _um_per_count, 0.001f, 1000.0f);

    // @config invert
    // @default false
    // Reverses the counting direction.
    handler.item("invert", _invert);

    // @config pullup
    // @default true
    // Internal pull-ups on A and B (input-only GPIOs have none).
    handler.item("pullup", _pullup);

    // @config glitch_ns
    // @default 100
    // Hardware glitch filter: shorter pulses are ignored. 0 disables it.
    handler.item("glitch_ns", _glitch_ns, 0, 12700);

    // Position correction: extra motor steps, or skipped ones, that keep the encoder
    // at the commanded position.  Works after homing, with Cartesian kinematics.

    // @config slow_correction
    // @default false
    // Removes slowly growing error, both in motion and at rest. Correction at rest needs
    // an I2S stepping engine and motors that stay enabled (stepping/idle_ms: 255).
    handler.item("slow_correction", _correction.slow_enable);

    // @config slow_gain
    // @default 5
    // Correction speed per error, 1/s.
    handler.item("slow_gain", _correction.slow_gain, 0.0f, 50.0f);

    // @config slow_deadband_um
    // @default 1
    // Error that is left alone.
    handler.item("slow_deadband_um", _correction.slow_deadband_um, 0.0f, 1000.0f);

    // @config slow_max_um_s
    // @default 300
    // Limit of the correction speed in um/s.
    handler.item("slow_max_um_s", _correction.slow_max_um_s, 1.0f, 100000.0f);

    // @config rest_min_um_s
    // @default 100
    // Slow correction at rest is not slower than this, so that backlash is crossed quickly.
    handler.item("rest_min_um_s", _correction.rest_min_um_s, 0.0f, 100000.0f);

    // @config rest_reversals
    // @default 3
    // Hunting guard: after this many changes of direction in one stop the axis at rest is
    // left alone until the next motion.
    handler.item("rest_reversals", _correction.rest_reversals, 0, 1000);

    // @config fast_correction
    // @default false
    // Removes error during motion. Can work together with slow_correction.
    handler.item("fast_correction", _correction.fast_enable);

    // @config fast_gain
    // @default 100
    // Correction speed per error, 1/s. Too much makes the axis oscillate.
    handler.item("fast_gain", _correction.fast_gain, 0.0f, 300.0f);

    // @config fast_deadband_um
    // @default 2
    // Error that is left alone.
    handler.item("fast_deadband_um", _correction.fast_deadband_um, 0.0f, 1000.0f);

    // @config fast_max_um_s
    // @default 1500
    // Limit of the correction speed in um/s.
    handler.item("fast_max_um_s", _correction.fast_max_um_s, 1.0f, 100000.0f);

    // @config reversal_um
    // @default 0
    // Used by fast_correction: distance to add at once when the axis reverses. Should
    // be less than the backlash. 0 disables it.
    handler.item("reversal_um", _correction.reversal_um, 0.0f, 1000.0f);

    // @config max_error_um
    // @default 500
    // With correction on, a bigger error stops the machine (alarm 19).
    handler.item("max_error_um", _correction.max_error_um, 10.0f, 100000.0f);

    // @config silence_um
    // @default 300
    // With correction on, the machine stops (alarm 19) if the motor has moved this far
    // and the encoder has hardly moved. Must be more than the backlash.
    handler.item("silence_um", _correction.silence_um, 10.0f, 100000.0f);

    // @config max_correction_um
    // @default 5000
    // A bigger sum of corrections since homing stops the machine (alarm 19).
    handler.item("max_correction_um", _correction.max_correction_um, 10.0f, 1000000.0f);
}

LinearEncoderAxis::~LinearEncoderAxis() {
    _encoder.end();  // the sampler must not write the graph any more
    resize_graph(0);
}

bool LinearEncoderAxis::resize_graph(uint32_t bytes) {
    if (bytes != _graph_bytes) {
        _graph.detach();
        free(_graph_mem);
        _graph_mem   = bytes ? malloc(bytes) : nullptr;
        _graph_bytes = _graph_mem ? bytes : 0;
        _graph.attach(_graph_mem, _graph_bytes);
    }
    return _graph_bytes == bytes;
}

void LinearEncoders::group(Configuration::HandlerBase& handler) {
    // @config sample_period_us
    // @default 500
    // How often the hardware counters are read, common to all axes.
    handler.item("sample_period_us", _sample_period_us, LE_MIN_PERIOD_US, 5000);

    // @config graph_kb
    // @default 16
    // RAM in KiB for the error graph ($EG), shared by the measured axes. It is
    // allocated by $EB. 0 disables the graph.
    handler.item("graph_kb", _graph_kb, 0, 48);

    for (axis_t axis = X_AXIS; axis < MAX_N_AXIS; ++axis) {
        handler.section(axis_name(axis), _axis[axis]);
    }
}

void LinearEncoders::init() {
    if (instance && instance != this) {
        log_config_error("Only one linear_encoders: section is allowed");
        return;
    }
    instance = this;
    if (!command_registered) {
        command_registered = true;
        new ReportCommand("ER", "Encoder/Read", read_encoders, anyState);
        new ReportCommand("EC", "Encoder/Correction", correction_command, anyState);
        new UserCommand("EB", "Encoder/Begin", begin_command, anyState);
        new UserCommand("EE", "Encoder/End", end_command, anyState);
        new UserCommand("EG", "Encoder/Graph", graph_command, anyState);
    }

    esp_err_t err = LinearEncoder::set_sample_period_us(_sample_period_us);
    if (err != ESP_OK) {
        log_config_error("Linear encoders: cannot set sample period, error " << int(err));
        return;
    }
    log_info("Linear encoders: sample period " << _sample_period_us << " us");
    _samples_per_step = _sample_period_us < CONTROL_PERIOD_US ? (CONTROL_PERIOD_US + _sample_period_us - 1) / _sample_period_us : 1;

    for (axis_t axis = X_AXIS; axis < MAX_N_AXIS; ++axis) {
        start_axis(axis);
    }
    LinearEncoder::set_sample_hook(sample_hook);
}

void LinearEncoders::start_axis(axis_t axis) {
    LinearEncoderAxis* a = _axis[axis];
    if (!a || a->_encoder.running()) {
        return;
    }
    if (a->_a_pin.undefined() && a->_b_pin.undefined()) {
        log_info("Linear encoder " << axis_name(axis) << ": no pins, disabled");
        return;
    }

    auto wanted = Pin::Capabilities::Input | Pin::Capabilities::Native;
    if (a->_a_pin.undefined() || a->_b_pin.undefined() || !a->_a_pin.capabilities().has(wanted) || !a->_b_pin.capabilities().has(wanted)) {
        log_config_error("Linear encoder " << axis_name(axis) << ": a_pin and b_pin must both be input GPIOs");
        return;
    }
    if (strchr(a->_a_pin.name(), ':') || strchr(a->_b_pin.name(), ':')) {
        log_warn("Linear encoder " << axis_name(axis) << ": pin attributes are ignored, use invert: and pullup:");
    }

    LinearEncoderConfig cfg;
    cfg.pin_a        = a->_a_pin.getNative(wanted);
    cfg.pin_b        = a->_b_pin.getNative(wanted);
    cfg.um_per_count = a->_um_per_count;
    cfg.invert       = a->_invert;
    cfg.pullup       = a->_pullup;
    cfg.glitch_ns    = a->_glitch_ns;

    esp_err_t err = a->_encoder.begin(cfg);
    if (err != ESP_OK) {
        log_config_error("Linear encoder " << axis_name(axis) << ": start failed, error " << int(err));
        return;
    }
    log_info("Linear encoder " << axis_name(axis) << " A:" << a->_a_pin.name() << " B:" << a->_b_pin.name()
                               << " um/count:" << a->_um_per_count << (a->_invert ? " inverted" : ""));
    if (!measurable(axis)) {
        return;
    }
    configure_loop(axis);
    a->_correctable = motor_moves_axis(axis);
    a->_homed_seen  = Stepping::homed_count[axis];
    a->_encoder.set_reference(read_axis_steps, int(axis));

    const LeCorrectionConfig& c = a->_correction;
    if (!c.enabled()) {
        return;
    }
    if (!a->_correctable) {
        log_config_error("Linear encoder " << axis_name(axis) << ": correction does not work with this kinematics");
        return;
    }
    log_info("Linear encoder " << axis_name(axis) << " correction:" << (c.slow_enable ? " slow" : "") << (c.fast_enable ? " fast" : "")
                               << ", starts after homing");
    if (c.slow_enable && (Stepping::_idleMsecs != 255 || strncmp("I2S", Stepping::_engine->name, 3))) {
        log_warn("Linear encoder " << axis_name(axis) << ": correction at rest needs an I2S engine and idle_ms: 255");
    }
}

void LinearEncoders::configure_loop(axis_t axis) {
    LinearEncoderAxis* a = _axis[axis];
    a->_loop.configure(1000.0f / Machine::Axes::_axis[axis]->_stepsPerMm, a->_um_per_count, _sample_period_us * _samples_per_step);
}

// The encoder is compared with the steps of the motor that has the same number,
// so that motor alone must move the axis.
bool LinearEncoders::motor_moves_axis(axis_t axis) const {
    float cartesian[MAX_N_AXIS] = {};
    float motors[MAX_N_AXIS]    = {};
    for (axis_t i = X_AXIS; i < MAX_N_AXIS; ++i) {
        cartesian[i] = float(1 << int(i));
    }
    return config->_kinematics && config->_kinematics->transform_cartesian_to_motors(motors, cartesian) && motors[axis] == cartesian[axis];
}

void LinearEncoders::stop_correction(axis_t axis) {
    Stepping::correction_mask         = Stepping::correction_mask & ~bitnum_to_mask(axis);
    Stepping::correction_target[axis] = Stepping::correction_done[axis];
    _axis[axis]->_correcting          = false;
}

void LinearEncoders::control() {
    if (++_sample_count < _samples_per_step) {
        return;
    }
    _sample_count = 0;

    bool faulted = false;
    for (axis_t axis = X_AXIS; axis < MAX_N_AXIS; ++axis) {
        if (measurable(axis)) {
            control_axis(axis);
            faulted = faulted || _axis[axis]->_faulted;
        }
    }
    if (!faulted) {
        _fault_wait = 0;
    } else if (_fault_wait) {
        _fault_wait--;
    } else {
        _fault_wait = FAULT_RETRY_STEPS;
        protocol_send_event(&encoderFaultEvent);
    }
}

void LinearEncoders::control_axis(axis_t axis) {
    LinearEncoderAxis*          a      = _axis[axis];
    const LinearEncoder::Sample s      = a->_encoder.sample();
    const bool                  moving = bitnum_is_true(Stepping::moving_mask, axis);

    LeCorrectionInput in;
    in.ref  = s.ref;
    in.pos  = s.pos;
    in.done = Stepping::correction_done[axis];
    in.t_us = s.t_us;
    in.dir  = !moving ? 0 : bitnum_is_true(Stepping::moving_dir_mask, axis) ? -1 : 1;

    const uint32_t homed = Stepping::homed_count[axis];
    if (homed != a->_homed_seen) {
        // Homing has just set the position.  This sample may have been taken before
        // that, with the old steps, so the origin is the next one.
        a->_homed_seen = homed;
        a->_sync_next  = true;
        a->_loop.unsync();
        stop_correction(axis);
        return;
    }
    if (a->_sync_next) {
        a->_sync_next = false;
        a->_added0    = Stepping::correction_added[axis];
        a->_skipped0  = Stepping::correction_skipped[axis];
        configure_loop(axis);
        a->_loop.sync(in);
    }

    bool allowed = false;
    switch (sys.state()) {
        case State::Idle:
        case State::Cycle:
        case State::Hold:
        case State::Held:
        case State::Jog:
            allowed = !Machine::Axes::disabled;
            break;
        case State::Alarm:
        case State::ConfigAlarm:
        case State::Critical:
            a->_loop.unsync();  // the position is not trusted until the next homing
            break;
        default:  // homing, check mode, door, sleep: only pause
            break;
    }
    allowed = allowed && a->_correction.enabled() && a->_loop.synced() && a->_loop.fault() == LeFault::None && a->_correctable;

    a->_loop.observe(in, a->_correction);
    if (!allowed) {
        if (a->_correcting) {
            stop_correction(axis);
        }
        return;
    }
    if (!a->_correcting) {
        a->_loop.resume(in);
        Stepping::correction_target[axis] = in.done;
        Stepping::correction_mask         = Stepping::correction_mask | bitnum_to_mask(axis);
        a->_correcting                    = true;
    }
    Stepping::correction_target[axis] = a->_loop.update(in, a->_correction);
    if (a->_loop.fault() != LeFault::None) {
        stop_correction(axis);
        a->_faulted = true;
    }
}

void LinearEncoders::handle_faults() {
    AxisMask faulted = 0;
    for (axis_t axis = X_AXIS; axis < MAX_N_AXIS; ++axis) {
        if (_axis[axis] && _axis[axis]->_faulted) {
            set_bitnum(faulted, axis);
        }
    }
    if (!faulted) {
        return;
    }
    mc_critical(ExecAlarm::EncoderFault);  // stops the motion first
    for (axis_t axis = X_AXIS; axis < MAX_N_AXIS; ++axis) {
        if (bitnum_is_true(faulted, axis)) {
            LinearEncoderAxis* a = _axis[axis];
            log_error("Linear encoder " << axis_name(axis) << ": correction stopped, reason: " << le_fault_name(a->_loop.fault())
                                        << ", error " << setprecision(1) << a->_loop.err_um() << " um. Reset, check the encoder, home again");
            a->_faulted = false;
        }
    }
}

void LinearEncoders::report_correction(Channel& out) {
    bool any = false;
    for (axis_t axis = X_AXIS; axis < MAX_N_AXIS; ++axis) {
        LinearEncoderAxis* a = _axis[axis];
        if (!a || !measurable(axis)) {
            continue;
        }
        any                             = true;
        const LeCorrectionConfig& c     = a->_correction;
        const LeFault             f     = a->_loop.fault();
        const char*               state = f != LeFault::None ? "fault" :
                                          !c.enabled()       ? "off" :
                                          !a->_loop.synced() ? "no_home" :
                                          a->_correcting     ? "active" :
                                                               "paused";
        log_stream(out,
                   "[ENC:" << axis_name(axis) << " corr=" << state << " slow=" << (c.slow_enable ? "on" : "off")
                           << " fast=" << (c.fast_enable ? "on" : "off") << " err_um=" << setprecision(1) << a->_loop.err_um()
                           << " added=" << Stepping::correction_added[axis] - a->_added0
                           << " skipped=" << Stepping::correction_skipped[axis] - a->_skipped0 << " total_um=" << setprecision(1)
                           << a->_loop.total_um(Stepping::correction_done[axis]) << " fault=" << le_fault_name(f));
    }
    if (!any) {
        log_stream(out, "[ENC:none");
    }
}

void LinearEncoders::report(Channel& out) {
    bool any = false;
    for (axis_t axis = X_AXIS; axis < MAX_N_AXIS; ++axis) {
        LinearEncoderAxis* a = _axis[axis];
        if (!a || (a->_a_pin.undefined() && a->_b_pin.undefined())) {
            continue;
        }
        any = true;
        if (!a->_encoder.running()) {
            log_stream(out, "[ENC:" << axis_name(axis) << " not running");
            continue;
        }
        // One reading for both fields, so they always agree
        const int32_t counts = a->_encoder.counts_now();
        // LogStream appends the closing ] itself
        log_stream(out, "[ENC:" << axis_name(axis) << " mm=" << setprecision(3) << a->_encoder.counts_to_mm(counts) << " counts=" << counts);
    }
    if (!any) {
        log_stream(out, "[ENC:none");
    }
}

bool LinearEncoders::measurable(axis_t axis) const {
    return _axis[axis] && _axis[axis]->_encoder.running() && axis < Machine::Axes::_numberAxis && Machine::Axes::_axis[axis];
}

void LinearEncoders::begin_measurement(Channel& out) {
    uint32_t count = 0;
    for (axis_t axis = X_AXIS; axis < MAX_N_AXIS; ++axis) {
        LeAccuracy discarded;
        if (_axis[axis]) {
            // Detach the sampler from the graph before its buffer may be replaced
            _axis[axis]->_encoder.stop_accuracy(discarded);
        }
        count += measurable(axis);
    }
    // Multiple of 4: the buffer starts with 32-bit positions
    const uint32_t graph_bytes = count ? (_graph_kb * 1024 / count) & ~3u : 0;

    bool any = false;
    for (axis_t axis = X_AXIS; axis < MAX_N_AXIS; ++axis) {
        LinearEncoderAxis* a = _axis[axis];
        if (!a || !a->_encoder.running()) {
            continue;
        }
        if (axis >= Machine::Axes::_numberAxis || !Machine::Axes::_axis[axis]) {
            log_stream(out, "[ENC:" << axis_name(axis) << " no such axis in axes:");
            continue;
        }
        const bool graph_ok       = a->resize_graph(graph_bytes);
        a->_measured_steps_per_mm = Machine::Axes::_axis[axis]->_stepsPerMm;
        esp_err_t err             = a->_encoder.start_accuracy(
            read_axis_steps, int(axis), 1000.0 / a->_measured_steps_per_mm, graph_bytes && graph_ok ? &a->_graph : nullptr);
        if (err != ESP_OK) {
            log_stream(out, "[ENC:" << axis_name(axis) << " start failed, error " << int(err));
            continue;
        }
        any = true;
        if (!graph_ok) {
            log_stream(out, "[ENC:" << axis_name(axis) << " measuring, no memory for graph");
        } else if (graph_bytes) {
            log_stream(out, "[ENC:" << axis_name(axis) << " measuring graph_points=" << a->_graph.capacity());
        } else {
            log_stream(out, "[ENC:" << axis_name(axis) << " measuring");
        }
    }
    if (!any) {
        log_stream(out, "[ENC:none");
    }
}

void LinearEncoders::end_measurement(Channel& out) {
    bool any = false;
    for (axis_t axis = X_AXIS; axis < MAX_N_AXIS; ++axis) {
        LinearEncoderAxis* a = _axis[axis];
        if (!a || !a->_encoder.running()) {
            continue;
        }
        any = true;
        LeAccuracy r;
        if (!a->_encoder.stop_accuracy(r)) {
            log_stream(out, "[ENC:" << axis_name(axis) << " not measuring");
            continue;
        }
        a->_graph.finish();
        const float spm     = a->_measured_steps_per_mm;
        const float at_mm   = float(r.ref_at_max) / spm;  // same frame as MPos
        const float cmd_mm  = float(r.ref_last - r.ref0) / spm;
        const float enc_mm  = a->_encoder.counts_to_mm(r.pos_last - r.pos0);
        const float seconds = float(r.time_us) * 1e-6f;
        log_stream(out,
                   "[ENC:" << axis_name(axis) << " max_um=" << setprecision(1) << r.max_err_um() << " avg_um=" << setprecision(1)
                           << r.avg_abs_um() << " at_mm=" << setprecision(3) << at_mm << " cmd_mm=" << setprecision(3) << cmd_mm
                           << " enc_mm=" << setprecision(3) << enc_mm << " samples=" << r.samples << " time_s=" << setprecision(1)
                           << seconds << " max_gap_us=" << r.max_gap_us);
    }
    if (!any) {
        log_stream(out, "[ENC:none");
    }
}

void LinearEncoders::print_graph(Channel& out) {
    bool any = false;
    for (axis_t axis = X_AXIS; axis < MAX_N_AXIS; ++axis) {
        LinearEncoderAxis* a = _axis[axis];
        if (!a || !a->_encoder.running()) {
            continue;
        }
        any = true;
        if (a->_encoder.accuracy_active()) {
            log_stream(out, "[ENC:" << axis_name(axis) << " measuring, send $EE first");
            continue;
        }
        const uint32_t points = a->_graph.size();
        if (!points) {
            log_stream(out, "[ENC:" << axis_name(axis) << " no graph");
            continue;
        }
        log_stream(out, "[ENC:" << axis_name(axis) << " graph points=" << points << " window_ms=" << a->_graph.window_us() / 1000);
        const float spm = a->_measured_steps_per_mm;
        for (uint32_t i = 0; i < points && !sys.abort(); i++) {
            // point number, commanded position (MPos frame) in mm, error in um
            log_stream(out,
                       "GR," << axis_name(axis) << "," << i << "," << setprecision(3) << float(a->_graph.ref(i)) / spm << ","
                             << a->_graph.err_um(i));
            if (i % 64 == 63) {
                protocol_execute_realtime();  // keep status reports and reset working
            }
        }
        log_stream(out, "[ENC:" << axis_name(axis) << " graph end");
    }
    if (!any) {
        log_stream(out, "[ENC:none");
    }
}

void LinearEncoders::deinit() {
    if (instance == this) {
        LinearEncoder::set_sample_hook(nullptr);
    }
    for (axis_t axis = X_AXIS; axis < MAX_N_AXIS; ++axis) {
        if (_axis[axis]) {
            if (_axis[axis]->_correcting) {
                stop_correction(axis);
            }
            _axis[axis]->_encoder.end();
        }
    }
}

LinearEncoders::~LinearEncoders() {
    deinit();
    for (axis_t axis = X_AXIS; axis < MAX_N_AXIS; ++axis) {
        delete _axis[axis];
    }
    if (instance == this) {
        instance = nullptr;
    }
}

// Configuration registration
namespace {
    ConfigurableModuleFactory::InstanceBuilder<LinearEncoders> registration("linear_encoders");
}
