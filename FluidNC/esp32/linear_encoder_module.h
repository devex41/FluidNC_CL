// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

// Read-only linear encoder feedback inside FluidNC.
// The object exists only if the config file has a linear_encoders: section,
// so without that section nothing is configured and no command is added.

#pragma once

#include "Config.h"
#include "Module.h"
#include "Channel.h"
#include "Pin.h"
#include "linear_encoder.h"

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

private:
    void start_axis(axis_t axis);
    bool measurable(axis_t axis) const;

    LinearEncoderAxis* _axis[MAX_N_AXIS] = {};
    uint32_t           _sample_period_us = LE_SAMPLE_PERIOD_US;
    uint32_t           _graph_kb         = 16;  // shared by the measured axes
};
