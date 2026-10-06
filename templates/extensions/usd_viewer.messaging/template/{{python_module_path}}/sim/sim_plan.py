"""Pure helpers for the Tier 2 sync (no omni/pxr imports, so they are testable outside Kit)."""
import math

# backend task kind -> (robot_id as in robot_config.json, route name in nav_routes.json; {storage} filled per SKU)
TASK_ROUTES = {
    "DOCK_TO_WAREHOUSE": ("warehouse_robot", "robot_warehouse_putaway_{storage}"),
    "WAREHOUSE_TO_SHELF": ("warehouse_robot", "robot_warehouse_delivery"),
    "SHELF_INSPECTION": ("service_robot", "robot_shelf_analysis_snack_racks"),
    # ponytail: no dedicated cleanup route exists yet; reuse the incident-detection patrol
    "INCIDENT_CLEANUP": ("service_robot", "robot_incident_detection_route1"),
}
CARGO_KINDS = {"DOCK_TO_WAREHOUSE", "WAREHOUSE_TO_SHELF"}


def route_for(kind: str, storage: str = "normal") -> tuple[str, str] | None:
    """-> (robot_id, route) or None for an unknown task kind."""
    if kind not in TASK_ROUTES:
        return None
    robot, route = TASK_ROUTES[kind]
    return robot, route.format(storage=storage if storage in ("normal", "cooling") else "normal")


def crate_sizes(count: int, capacity: int) -> list[int]:
    """Visual only: ceil(count / capacity) crates, the last one partially filled."""
    if count <= 0:
        return []
    return [capacity] * (count // capacity) + ([count % capacity] if count % capacity else [])


def diff_counts(desired: dict[str, int], actual: dict[str, int]) -> tuple[dict[str, int], dict[str, int]]:
    """-> (to_add, to_remove) per key."""
    add, rem = {}, {}
    for k in desired.keys() | actual.keys():
        d = desired.get(k, 0) - actual.get(k, 0)
        if d > 0:
            add[k] = d
        elif d < 0:
            rem[k] = -d
    return add, rem


def crate_count(count: int, capacity: int) -> int:
    return math.ceil(count / capacity) if count > 0 else 0
