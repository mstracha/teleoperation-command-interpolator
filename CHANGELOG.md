# Changelog

## 1.0.1

- Reject boundary intervals whose positive duration is lost when converted to
  the controller's floating-point representation.
- Treat the configured minimum interpolation interval as inclusive.
- Add regression coverage for subnormal boundary loss and the corrected
  minimum-interval behavior.
- Document the corrected release identity and the ATS performance and
  reliability studies that exercise it.

Limitations:

- The correction is supported by source review, focused regressions, the full
  native test suite, and bounded software-only ATS studies.
- Performance observations are host- and workload-specific; they are not a
  hard real-time guarantee, robot or hardware-safety certification, or proof of
  correctness for arbitrary message streams.

## 1.0.0

- Initial public release of the teleoperation command interpolator.
