
# Alpha Bill of Materials

## Buy now

| Qty | Item | Part/SKU | Why |
|---:|---|---|---|
| 2 | goBILDA 2000 Series Dual Mode Servo, 25-2 Torque | 2000-0025-0002 | 300° positional travel, steel gears, fast enough for the long crank, ~350 oz-in at 7.4 V |
| 2 | goBILDA Compact ServoBlock, 43 mm | 3217-0001-2501 | Supports long crank radial loads with a bearing instead of abusing the servo spline |
| 1 | goBILDA Servo Programmer | 3102-0001-0001 | Endpoint/direction/behavior setup |
| 1 | STM32 NUCLEO-G474RE | NUCLEO-G474RE | Safety/motion MCU, onboard ST-LINK/VCP |
| 1 | Pololu 7.5 V 10 A buck regulator | D42V110F7 | Dedicated supply for both steering servos |
| 1 | 22 mm latching mushroom E-stop, **2NC** | industrial 2NC type | One NC loop to MCU; reserve second NC loop for independent shutdown/safety relay |
| 2 | 5–5.5 in crank arms | fabricate from aluminum/steel flat bar | Converts servo torque into low-force long travel; sized so the sweep stays near ±60° and clear of over-center — see [`MECHANICAL.md`](MECHANICAL.md) |
| 2 | Adjustable pushrods | 1/4-28 or M6 rod + rod ends | Seat-mounted servo to hand-position clamp |
| 4 | Metal rod ends / heim joints | matching pushrod thread | Angular misalignment without binding |
| 2 | Quick-release pins | clevis/ball-lock style | Fast manual-mode disconnect |
| 2 | Handle clamps | rubber-lined split clamps | No drilling of OEM handles |
| 1 | Fused 12 V feed | 10–15 A fuse near battery | Servo/DC-DC power branch |
| 1 | Sealed electronics enclosure | IP65-ish | Nucleo, fuse, regulator, terminal blocks |
| 1 | USB cable | Nucleo ST-LINK connector to laptop | Serial + development |

## Do not buy yet

- RTK GNSS
- LiDAR
- cameras
- wheel encoders
- PTO actuator

Those come after the drive-by-wire alpha proves neutral, E-stop, geometry, and repeatability.

## Steering geometry target

At the hand position, measured full reverse to full forward travel is about 8–10 inches.

With a 4.5 inch crank:
- maximum chord is 9 inches, but only at a full ±90° sweep, which sits exactly
  at the over-center limit — prefer ~5.2–5.5 inches at ±60° for the same travel;
- 25-2 torque servo at 7.4 V is roughly 21.9 lb-in stall torque;
- idealized end force at a 4.5 inch crank is about 4.9 lbf.

That is deliberately in the "few pounds at the handle" range rather than tens of pounds.

Actual linkage geometry changes the force and stroke. The firmware starts with conservative pulse endpoints and must be calibrated mechanically.
