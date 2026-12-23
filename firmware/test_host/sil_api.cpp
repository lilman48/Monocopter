// C interface to the flight controller for software-in-the-loop tests:
// sim/tests/test_firmware_parity.py compiles this with the core library and
// drives it from Python, next to the Python controller.
#include "controller.h"

static mono::CascadedController g_ctrl;

extern "C" {

void sil_reset() { g_ctrl.reset(); }

void sil_step(const double* x, const double* sp, double dt, double* u) {
  float xf[mono::N_STATE];
  for (int i = 0; i < mono::N_STATE; ++i) xf[i] = static_cast<float>(x[i]);
  mono::Setpoint s;
  s.x = static_cast<float>(sp[0]);
  s.y = static_cast<float>(sp[1]);
  s.z = static_cast<float>(sp[2]);
  s.yaw = static_cast<float>(sp[3]);
  float uf[mono::N_INPUT];
  g_ctrl.step(xf, s, static_cast<float>(dt), uf);
  for (int i = 0; i < mono::N_INPUT; ++i) u[i] = uf[i];
}

}  // extern "C"
