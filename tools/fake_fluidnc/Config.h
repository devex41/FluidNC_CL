#pragma once
/* Подмена заголовков FluidNC для tools/host_encoder_config_test.cpp. Только то, что использует модуль энкодера. */
enum axis_t { X_AXIS = 0, Y_AXIS, Z_AXIS, A_AXIS, B_AXIS, C_AXIS, MAX_N_AXIS };
inline axis_t& operator++(axis_t& a) { return a = static_cast<axis_t>(a + 1); }
