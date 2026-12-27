// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#include "linear_encoder_module.h"

#include "Error.h"
#include "Logging.h"
#include "Machine/Axes.h"
#include "Protocol.h"  // protocol_execute_realtime
#include "Settings.h"  // ReportCommand, UserCommand, anyState
#include "State.h"     // state_is
#include "System.h"    // get_axis_steps, sys

#include <cstdlib>  // malloc
#include <cstring>

namespace {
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

    for (axis_t axis = X_AXIS; axis < MAX_N_AXIS; ++axis) {
        start_axis(axis);
    }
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
    for (axis_t axis = X_AXIS; axis < MAX_N_AXIS; ++axis) {
        if (_axis[axis]) {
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
