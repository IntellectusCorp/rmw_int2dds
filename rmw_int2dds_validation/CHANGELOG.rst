^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rmw_int2dds_validation
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.0.2 (2026-12-29)
------------------
* No source changes; released in lockstep with ``rmw_int2dds_cpp``.
* Contributors: Intellectus Corp.

1.0.1 (2026-11-03)
------------------
* No source changes; released in lockstep with ``rmw_int2dds_cpp``.
* Contributors: Intellectus Corp.

1.0.0 (2026-10-27)
------------------
* No source changes; released in lockstep with ``rmw_int2dds_cpp``.
* Contributors: Intellectus Corp.

0.1.8 (2026-10-07)
------------------
* No source changes; released in lockstep with ``rmw_int2dds_cpp``.
* Contributors: Intellectus Corp.

0.1.7 (2026-09-23)
------------------
* No source changes; released in lockstep with ``rmw_int2dds_cpp``.
* Contributors: Intellectus Corp.

0.1.6 (2026-09-22)
------------------
* No source changes; released in lockstep with ``rmw_int2dds_cpp``.
* Contributors: Intellectus Corp.

0.1.5 (2026-09-10)
------------------
* No source changes; released in lockstep with ``rmw_int2dds_cpp``.
* Contributors: Intellectus Corp.

0.1.4 (2026-09-04)
------------------
* No source changes; released in lockstep with ``rmw_int2dds_cpp``.
* Contributors: Intellectus Corp.

0.1.3 (2026-09-02)
------------------
* No source changes; released in lockstep with ``rmw_int2dds_cpp``.
* Contributors: Intellectus Corp.

0.1.1 (2026-08-28)
------------------
* No source changes; released in lockstep with ``rmw_int2dds_cpp``.
* Contributors: Intellectus Corp.

0.1.0 (2026-08-21)
------------------
* Split the rclcpp and rclpy validation probes out of ``rmw_int2dds_cpp`` into
  this package: QoS behaviour (durability, history depth, deadline, liveliness,
  lifespan), content-filtered topic lifecycle, executor callback smoke checks,
  and latency/throughput/readiness measurements. An RMW implementation cannot
  depend on ``rclcpp`` without closing a build dependency cycle, so the probes
  live here.
* Contributors: Intellectus Corp.
