"""Detection of the ArduPilot DDS namespace (pure function, testable)."""

from __future__ import annotations

from typing import Iterable, Optional

AP_PREFIXES = ('/ap/v1', '/ap')


def detect_ap_prefix(topic_names: Iterable[str]) -> Optional[str]:
    """Return the ArduPilot DDS namespace present in the ROS graph.

    Newer ArduPilot versions publish /ap/v1/..., older ones /ap/...
    """
    names = set(topic_names)
    for prefix in AP_PREFIXES:
        if f'{prefix}/status' in names or f'{prefix}/pose/filtered' in names:
            return prefix
    return None
