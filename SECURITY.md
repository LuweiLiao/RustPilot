# Security and flight safety

RustPilot is safety-oriented research and flight software. A passing build, unit test, simulator run, or bench test does not establish flight readiness. Report whether evidence is static, bench-verified, simulator-based, or flight-tested, and include hardware, firmware revision, parameters, logs, and reproduction steps where relevant.

Please report security vulnerabilities privately to the maintainers rather than publishing exploit details first. Include affected revision, component, impact, and a minimal reproduction. Do not include personal data or live-vehicle credentials. Maintainers will acknowledge receipt, assess severity and affected releases, coordinate a fix, and publish a notice when disclosure is safe.

Never test a suspected fault on an occupied or uncontrolled aircraft. Use current failsafes, a restrained bench setup, and an independent safety observer. Changes affecting arming, failsafe, actuator output, navigation, or communications require explicit bench evidence before any flight test and staged flight validation afterward.
