Native unit tests for the pure control logic.

    cd firmware && pio test -e native

These cover the arming handshake, E-stop, host-link watchdog, slew limiting and
the command-to-pulse mapping -- the logic that decides whether a 1,000 lb
machine is allowed to move. They run on the host, no board required.
