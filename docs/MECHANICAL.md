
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

Initial target: **5–5.5 inch** effective radius, sweep limited to about **±60°**.

Pushrod displacement from center goes as `r * sin(theta)`, so crank radius and
usable sweep are not independent choices:

```text
 total travel = 2 * r * sin(sweep/2)

   r = 4.5 in, +/-90 deg  ->  9.0 in   travel, at the over-center limit
   r = 5.2 in, +/-60 deg  ->  9.0 in   travel, comfortably inside it
   r = 5.5 in, +/-60 deg  ->  9.5 in   travel
```

A 4.5 inch crank has to use the full ±90° to reach the 8–10 inch hand travel
target, which places **both endpoints exactly at top-dead-center**. That is the
wrong place to live for two reasons:

- Past over-center the linkage reverses: commanding "more forward" starts
  pulling the bar back.
- At over-center the linkage can lock in a position the servo cannot recover
  in the intended direction, which defeats neutral-return.

Sizing for ±60° instead keeps you well clear of the singularity and holds the
`sin` nonlinearity to roughly 13% across the stroke, so the command-to-bar
mapping stays close enough to linear for the firmware's straight-line
interpolation.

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
