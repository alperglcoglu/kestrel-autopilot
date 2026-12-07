"""Flight controller: the part that will later be ported to C and run on an STM32.

Rules for this package:
  * never import ``kestrel.sim``; the only input from the world is ``SensorData``
    and the only output is ``MotorCommand``,
  * no dynamic allocation after construction: state lives in fixed-size fields,
  * every controller exposes ``update(dt, ...)``,
  * numpy use is limited to small fixed-size vectors and matrices.
"""
