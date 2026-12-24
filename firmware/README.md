# Firmware: the control laws on the flight controller

`controller/AC_CustomControl_Pegasus.cpp` and `.h` hold the attitude control laws as they run on the flight
controller (STM32H743, 400 Hz). One parameter, `CC3_LAW`, picks the law:

| `CC3_LAW` | Law |
|:---:|---|
| 0 | Adaptive geometric control on SO(3) with L₁ augmentation (its plain-C core is in [`../control/`](../control)) |
| 1 | Input-output feedback linearization on the Euler angles, as in the Milestone 2 Simulink model |
| 2 | The same feedback linearization in tracking form (with the target's rate and acceleration) |
| 3 | Sliding mode control |

Switching the custom controller off hands control back to the firmware's stock PID.

- `controller/register_pegasus_backend.patch` registers the controller with the firmware's custom-controller interface.

Licence: the files in `controller/` are under the GNU General Public License, version 3 or later, like the flight
firmware they are built into.
