# Prototype validation

## Recorded observations

The car was powered on in gesture mode. The stationary glove sent STOP packets only. One cumulative diagnostic report recorded 1,000 sensor reads with zero read errors, 200 successful MAC deliveries, zero failures and no callback timeout. The access point scan showed channel 1 and −64 dBm. These observations cover one run. They do not establish maximum range or delivery under motor load.

In separate driving trials the operator confirmed steering, variable speed, mode switching and a stop on loss of glove power. A missing echo blocked forward movement. Correcting the right motor pair from series to parallel resolved the observed low-speed starting problem without a PWM offset.

## Bench checks for a new installation

- Disconnect motor power and disable physical outputs. Verify the selected mode, all four directions, neutral and web STOP through the serial monitor.
- Confirm that changing modes clears motion. Verify that loss of glove updates stops the command and requires neutral before restarting.
- Check forward blocking with an object at 20 cm or closer. Move it beyond 25 cm, release the command and request forward again.
- Check wheel direction with the chassis supported and wheels clear before a driving trial. Keep the area clear. The front sensor cannot cover rear or side hazards.
- Record repeated link recovery trials, wheel RPM and actual stopping distance separately. These measurements are still open.
