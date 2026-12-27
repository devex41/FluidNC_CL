#pragma once
struct fake_kinematics {
    bool core_xy = false;
    bool transform_cartesian_to_motors(float* motors, float* cartesian) {
        motors[0] = cartesian[0] + (core_xy ? cartesian[1] : 0);
        motors[1] = core_xy ? cartesian[0] - cartesian[1] : cartesian[1];
        motors[2] = cartesian[2];
        return true;
    }
};
struct fake_config {
    fake_kinematics* _kinematics;
};
inline fake_kinematics fake_kinematics_object;
inline fake_config     fake_config_object { &fake_kinematics_object };
#define config (&fake_config_object)
