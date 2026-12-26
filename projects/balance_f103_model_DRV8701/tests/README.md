# PID PC unit test

From the `tests/` directory, compile and run the test with GCC:

```sh
gcc -std=c11 -I../Control pid_test.c ../Control/pid.c -o pid_test -lm && ./pid_test
```

Expected output:

```text
PD final=8.889, error=1.111
PI final=10.000, error=0.000
```

The attitude estimator can also be tested on the PC:

```sh
gcc -std=c11 -I../Control attitude_test.c ../Control/attitude.c -o attitude_test -lm && ./attitude_test
```

It checks convergence to a static 30-degree tilt and a smooth transition across
the ±180-degree boundary.
