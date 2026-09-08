
# Safety notes

This project controls a full-size zero-turn mower. Treat the alpha as machinery-control research, not a finished autonomous mower.

## Non-negotiable alpha constraints

- PTO/blades disabled for all steering development.
- No unattended operation.
- Do not bypass OEM seat, park, PTO, or start interlocks.
- Start with the engine off and pushrods disconnected.
- Validate neutral repeatedly before any rolling test.
- Use wheel chocks / restraint as appropriate during bench work.
- Keep a person at the physical E-stop during powered tests.

## E-stop

Use a **normally closed** loop. A broken wire must look like an E-stop.

The MCU input is only one layer. Before unattended operation is ever considered, the second NC contact should operate an independent safety circuit that can remove propulsion energy / kill the engine and force the PTO off without depending on ROS, USB, or the MCU.

The exact hardwired engine/PTO shutdown integration is intentionally not specified in alpha until the mower's OEM electrical diagram is reviewed.

## Failures we explicitly handle

- ROS process dies -> command age timeout -> neutral.
- Laptop USB disconnects -> MCU watchdog -> neutral.
- Corrupted serial packet -> CRC rejection.
- MCU receives no packet for 250 ms -> neutral + disarm.
- E-stop wire opens -> neutral + disarm.
- Host restarts -> starts disarmed.

## Failure still needing mechanical mitigation

Removing power from a hobby servo does not guarantee a steering bar moves to neutral. The final system therefore needs either:
- verified OEM neutral-return force through the linked bar,
- a spring-return / clutch mechanism,
- or an independent propulsion shutdown that makes bar position irrelevant.

Do not call the system unattended-safe until this is physically proven.
