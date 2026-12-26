This class acts as both ADC manager via its static members, and motor CurrentSense class via regular members.
It cannot coexist with SimpleFOC's other current sense classes or the Arduino function analogRead.

The ADC is set up with 32MHz clock and reads a sequence of 12 channels in 3 groups:
1. Current D, current C, temperature (no oversampling)
2. 3 user channels (16x oversampling)
3. Current B, current A, temperature (no oversampling)
4. 3 user channels (16x oversampling)

The end-of-sequence interrupt is used to reconfigure for the next group. The DMA wraps around automatically. The full sequence repeats every 80µs (two 25KHz PWM cycles).

If fewer than 3 user channels are enabled, dummy reads of current sense channels are inserted to fill the DMA buffer. Even if no user channels are enabled, 3 dummy reads will be done. This keeps the code as simple and fast as possible. The CPU is too slow to get any benefit from sampling the current on every PWM cycle.

If 1 to 3 user channels are enabled, they will be sampled during both user groups, and the results averaged to get 32x oversampling.

The available user channels are on the four encoder connector pins, home pin, and SPI2_NSS pin (location of MS3 on the classic A4988 stepstick).