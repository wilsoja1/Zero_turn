
# Alpha wiring

```text
FasTrak 12 V battery
      |
     fuse 10–15 A
      |
      +--------------------+
      |                    |
      v                    v
  7.5 V / 10 A buck      Nucleo power
      |                 (USB from laptop
      |                  during alpha)
      +---- left servo +
      +---- right servo +
      |
     GND ------------------ Nucleo GND

Nucleo PWM L ------------ left servo signal
Nucleo PWM R ------------ right servo signal

Nucleo D7 <---- NC E-stop contact ---- GND
```

## Important

- Servo current does **not** pass through the Nucleo.
- Servo and Nucleo grounds must be common for PWM signaling.
- Put the 12 V fuse near the mower battery.
- The second NC E-stop contact is reserved for an independent hardwired safety chain.
