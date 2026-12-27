// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

// Linear encoder feedback inside FluidNC: position readout, accuracy measurement
// and, if enabled in the config file, position correction (closed loop).
// The object exists only if the config file has a linear_encoders: section,
// so without that section nothing is configured and no command is added.

#pragma once

#include "Config.h"
#include "Module.h"
#include "Channel.h"
#include "Pin.h"
#include "linear_encoder.h"
#include "linear_encoder_correction.h"

// One axis subsection, e.g. linear_encoders/x
class LinearEncoderAxis : public Configuration::Configurable {
public:
    Pin      _a_pin;
    Pin      _b_pin;
    float    _um_per_count = 1.0f;
    bool     _invert       = false;
    bool     _pullup       = true;
    uint32_t _glitch_ns    = 100;

    LinearEncoder _encoder;
    float         _measured_steps_per_mm = 0;  // steps_per_mm when the measurement began

    LeGraph  _graph;  // error graph of the last measurement
    void*    _graph_mem   = nullptr;
    uint32_t _graph_bytes = 0;

    // Position correction.  The config items can be changed at run time.  The
    // rest is used by the sampler task, except as noted.
    LeCorrectionConfig _correction;
    LeCorrection       _loop;
    uint32_t           _homed_seen  = 0;      // Stepping::homed_count at the last look
    bool               _sync_next   = false;  // take the next sample as the common origin
    uint32_t           _added0      = 0;      // Stepping::correction_added and _skipped at homing
    uint32_t           _skipped0    = 0;
    bool               _correctable = false;  // the kinematics allow it
    bool               _correcting  = false;  // the step ISR executes our target
    volatile bool      _faulted     = false;  // set by the sampler task, cleared by the main task

    LinearEncoderAxis() = default;
    ~LinearEncoderAxis();

    LinearEncoderAxis(const LinearEncoderAxis&)            = delete;
    LinearEncoderAxis& operator=(const LinearEncoderAxis&) = delete;

    // Call only while no measurement is writing the graph
    bool resize_graph(uint32_t bytes);

    void group(Configuration::HandlerBase& handler) override;
};

class LinearEncoders : public ConfigurableModule {
public:
    LinearEncoders(const char* name) : ConfigurableModule(name) {}

    LinearEncoders(const LinearEncoders&)            = delete;
    LinearEncoders& operator=(const LinearEncoders&) = delete;

    ~LinearEncoders();

    void group(Configuration::HandlerBase& handler) override;
    void init() override;
    void deinit() override;

    // Writes one line per configured axis
    void report(Channel& out);

    // Accuracy measurement: commanded position (axis steps) minus encoder, on every sample
    void begin_measurement(Channel& out);
    void end_measurement(Channel& out);

    // Writes the error graph of the last measurement as CSV rows
    void print_graph(Channel& out);

    // State of the position correction, one line per configured axis
    void report_correction(Channel& out);

    // One controller step for every axis; called by the sampler task on each sample
    void control();

    // Stops the machine if an axis has lost its encoder; called by the main task
    void handle_faults();

private:
    void control_axis(axis_t axis);
    void stop_correction(axis_t axis);
    void configure_loop(axis_t axis);
    bool motor_moves_axis(axis_t axis) const;

    void start_axis(axis_t axis);
    bool measurable(axis_t axis) const;

    LinearEncoderAxis* _axis[MAX_N_AXIS] = {};
    uint32_t           _sample_period_us = LE_SAMPLE_PERIOD_US;
    uint32_t           _graph_kb         = 16;  // shared by the measured axes
    uint32_t           _samples_per_step = 1;   // samples per controller step
    uint32_t           _sample_count     = 0;
    uint32_t           _fault_wait       = 0;
};
