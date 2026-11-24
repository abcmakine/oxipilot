<!-- SPDX-License-Identifier: BSD-3-Clause -->
# Crazyflie 2.1: the vehicle's own settings

Since 2026-11-24 the parameter defaults are PX4's where a parameter has a
PX4 counterpart of the same meaning (DL69). PX4's defaults are sized for a
vehicle of about a kilogram flown outdoors; the Crazyflie 2.1 is a 30 g
vehicle with brushed motors, flown indoors by the owner. These are the
values it is set to, written down as that vehicle's settings (set them
from the ground station and save them; the board keeps them across
reboots). Values from PX4's own Crazyflie 2.1 airframe
(`4901_crazyflie21`) are marked "PX4 airframe"; the others are the
defaults before DL69, which suit this vehicle.

| Parameter | Crazyflie | Default | Why |
|---|---|---|---|
| `THR_HOVER` | 0.7 | 0.5 | PX4 airframe: the brushed Crazyflie hovers near 70 % command. |
| `GYRO_LPF_HZ` | 100 | 40 | PX4 airframe: a small, stiff frame needs less filter lag; at 40 Hz the nano plant's height loop does not lift it (SITL). |
| `GYRO_DLPF_HZ` | 70 | 20 | PX4 airframe, for the same reason. |
| `ALLOC_AIRMODE` | 1 | 0 | PX4 airframe: roll and pitch keep authority at low thrust, and the props-off bench check moves the motors at low throttle. |
| `RATE_RP_P`, `RATE_RP_D` | 0.07, 0.002 | 0.15, 0.003 | PX4 airframe (see the book's first-flight tuning guide). |
| `MOT_IDLE` | 0.08 | 0.055 | Brushed coreless motors stall below a higher idle than ESC-driven ones (Betaflight's brushed idle is 7 %). |
| `DISARM_IDLE_T` | 5 s | 2 s | The ground-station take-off follows the arm by hand; 2 s disarms before the operator sends it. |
| `TKO_ALT_MAX` | 2 m | 2.5 m | The height a take-off without a height climbs to: indoors, under a ceiling of about 2.5 m. |
| `STAB_TILT_MAX` | 30 deg | 35 deg | A small room: less tilt is less speed to stop. |
| `ALT_VEL_UP` | 2.5 m/s | 3 m/s | Indoors, a slower stick climb leaves time before the ceiling. |
| `RTL_CLIMB_VEL` | 2.5 m/s | 3 m/s | The same for the Return's climb. |
| `RTL_LOITER_T` | 2 s | 0 s | Without GNSS the position over home settles before the descent starts. |
| `POS_VEL_MAX` | 5 m/s | 10 m/s | Indoors: the speed flown before DL122. |
| `POS_TILT_MAX` | 25 deg | 45 deg | The tilt flown before DL122. |
| `RTL_RETURN_ALT` | 10 m | 60 m | The value DL69 names for this vehicle. PX4's default is 60 m, ours too since DL120: set here so that it never reaches this vehicle. |

Parameters not listed keep their defaults. A change to a default that
touches this vehicle adds or updates a row here before its next flight.
