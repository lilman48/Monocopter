// The vehicle state and setpoint, in the same order as the simulation.
#pragma once

namespace mono {

// x = [x, y, z, vx, vy, vz, roll, pitch, yaw, p, q, r, omega]
enum StateIndex { X, Y, Z, VX, VY, VZ, ROLL, PITCH, YAW, P, Q, R, OMEGA, N_STATE };

// u = [vane1, vane2, vane3, vane4 (rad), omega_cmd (rad/s)]
enum InputIndex { VANE1, VANE2, VANE3, VANE4, OMEGA_CMD, N_INPUT };

struct Setpoint {
  float x = 0, y = 0, z = 0, yaw = 0;
};

}  // namespace mono
