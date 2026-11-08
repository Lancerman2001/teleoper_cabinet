"""Recording clock contract; no drivers, clock adjustment, or actuator calls."""
from __future__ import annotations

from numbers import Integral
from pathlib import Path
import time


CLOCK_DOMAIN = "pc_monotonic_ns"
TIME_SCHEMA_VERSION = 1


def timestamp(value):
    return int(value) if isinstance(value, Integral) and not isinstance(value, bool) and value > 0 else None


def clock_metadata(origin_ns):
    try:
        boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    except OSError:
        boot_id = None
    return dict(schema_version=TIME_SCHEMA_VERSION, domain=CLOCK_DOMAIN,
                origin_ns=int(origin_ns), host_boot_id=boot_id,
                implementation=time.get_clock_info("monotonic").implementation,
                resolution_s=time.get_clock_info("monotonic").resolution,
                utc_usage="wall-clock labels only; never an alignment key",
                physical_time_verified=False, hardware_synchronized=False)


def state_timing(row):
    start = timestamp(row.get("joint_query_started_ns"))
    end = timestamp(row.get("joint_query_finished_ns"))
    dedicated = start is not None and end is not None
    if not dedicated:
        start = timestamp(row.get("robot_read_started_ns"))
        end = timestamp(row.get("robot_read_finished_ns"))
    valid = start is not None and end is not None and end >= start
    return dict(clock_domain=CLOCK_DOMAIN, source_timestamp_ns=None,
                sample_timestamp_ns=(start + end) // 2 if valid else None,
                available_timestamp_ns=timestamp(row.get("robot_read_finished_ns")),
                query_started_ns=start, query_finished_ns=end,
                query_interval_ns=end - start if valid else None,
                timestamp_source="joint_TCP_query_midpoint" if dedicated else "whole_robot_read_midpoint",
                controller_sample_time_available=False,
                controller_cache_age_ns=None, accuracy_bound_ns=None)


def gripper_timing(gripper):
    gripper = gripper or {}
    sample = timestamp(gripper.get("sample_timestamp_ns"))
    available = timestamp(gripper.get("sampled_at_monotonic_ns"))
    return dict(clock_domain=CLOCK_DOMAIN, source_timestamp_ns=None,
                sample_timestamp_ns=sample if sample is not None else available,
                available_timestamp_ns=available,
                timestamp_source="query_midpoint" if sample is not None else "legacy_query_return_estimate",
                accuracy_bound_ns=None)


def xr_timing(frame):
    return dict(source_timestamp_ns=timestamp(getattr(frame, "timestamp_ns", None)),
                source_clock_domain="XR_sdk_unverified",
                sample_timestamp_ns=None, mapped_clock_domain=None,
                read_started_ns=timestamp(getattr(frame, "pc_read_started_ns", None)),
                available_timestamp_ns=timestamp(getattr(frame, "pc_read_finished_ns", None)),
                timestamp_mapping_valid=False, accuracy_bound_ns=None)
