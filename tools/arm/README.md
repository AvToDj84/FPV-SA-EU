# Run EasySA checks without an instrument

Use the pinned ChibiOS submodule, Arm GNU Toolchain 13.2.Rel1, Python 3
and Unicorn 2.1.4. Run from the repo root.

~~~sh
make -j3 TARGET=F303 EASY=1 VERSION=FPV-0.28-check build-easy/EasySA4.bin
for test in tools/arm/test_*.py; do python3 "$test" build-easy || exit 1; done
~~~

Start with an empty build directory when switching branches. Keep the
ELF with debug symbols next to the binary. Screens are captured in
`build-easy/captures/` in PPM format. An optional second argument selects
another output directory.

The harness executes Cortex-M4 functions from the linked image, with
synthetic inputs, virtual memory and mocked peripherals. It does not open
a serial port. RF accuracy, real card behavior, flash reliability, timing
and stack headroom under interrupts still need bench checks.
