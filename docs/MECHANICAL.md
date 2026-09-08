
# Seat-mounted mechanical concept

The robot-driver module mounts to the seat/armrest structure, not to the ZT-3100 transmissions.

```text
 rear / seat back

 [servo block]                     [servo block]
       O------ pushrod ------o o------ pushrod ------O
                             ^ ^
                         hand positions
                         on steering bars
```

## Goals

- No drilling the OEM steering bars.
- No changes to hydraulic plumbing.
- Pushrods attach near the human hand position.
- Rod ends at both ends prevent binding.
- Quick-release pin at each handle allows fast return to manual operation.
- A rigid crossbar or bracket carries servo loads. A Velcro strap can stabilize the module but should not be the primary structural member.

## Crank

Initial target: 4–5 inch effective radius.

Do not fabricate final crank arms until the seat-mounted servo centerline is chosen and the actual reverse/neutral/forward distances are measured.

## Calibration sequence

1. Disconnect pushrod from handle.
2. Program servo center and conservative endpoints.
3. Install crank.
4. Connect pushrod with engine off.
5. Adjust rod length until servo center = mower handle neutral.
6. Expand forward endpoint slowly.
7. Expand reverse endpoint slowly.
8. Record pulse widths in `firmware/include/config.h`.
9. Repeat for the other side.
