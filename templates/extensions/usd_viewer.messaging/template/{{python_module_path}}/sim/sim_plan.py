"""Pure helpers for the Tier 2 sync (no omni/pxr imports, so they are testable outside Kit)."""
import math

WAREHOUSE_KINDS = {"DOCK_TO_WAREHOUSE", "WAREHOUSE_TO_SHELF"}
# service-robot tasks: a single route each (the warehouse robot's routes are chained, see stop_route / restock_route)
SERVICE_ROUTES = {
    "SHELF_INSPECTION": "robot_shelf_analysis_snack_racks",
    # ponytail: no dedicated cleanup route exists yet; reuse the incident-detection patrol
    "INCIDENT_CLEANUP": "robot_incident_detection_route1",
}
ROBOT_IDS = {"warehouse": "warehouse_robot", "service": "service_robot"}  # backend robot name -> robot_config.json robot_id
DOCK_POSITION = "robot_warehouse_dock"  # dock pickup + the robot's resting place (a nav point or a route, see sim_sync._drive)
SERVICE_ROBOT_RESTING_POSITION = "robot_service_resting"

def backend_robot(kind: str) -> str:
    return "warehouse" if kind in WAREHOUSE_KINDS else "service"


def map_warehouse_stop_route(stop: str) -> str:
    """Place (nav point or route) of a crate stop: 'normal1'/'normal2' when the slots are tagged, else the location ('normal', 'cooling')."""
    return f"robot_warehouse_{stop}"


def map_restock_route(sku: str, places) -> str:
    """Place (nav point or route) at the SKU's shelf, named by the catalog asset_key; ..._fallback when that SKU has none."""
    name = f"robot_warehouse_restock_{sku}".lower()
    return name if name in places else "robot_warehouse_restock_fallback"


def plan_pickups(crates: list[tuple[str, int, str, float]], qty: int) -> list[tuple[str, int, int, str]]:
    """crates [(path, units, stop, z)] -> trips [(path, take, units, stop)] covering `qty` units, one crate per trip.
    The stop holding the most units goes first, each stack is worked top-first; only the last crate can be partly used."""
    by_stop: dict[str, list] = {}
    for path, units, stop, z in crates:
        by_stop.setdefault(stop, []).append((z, path, units))
    out, left = [], qty
    for stop in sorted(by_stop, key=lambda s: -sum(u for _, _, u in by_stop[s])):
        for _, path, units in sorted(by_stop[stop], key=lambda c: -c[0]):
            if left <= 0:
                return out
            take = min(units, left)
            out.append((path, take, units, stop))
            left -= take
    return out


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


if __name__ == "__main__":  # python sim_plan.py
    assert map_warehouse_stop_route("normal1") == "robot_warehouse_normal1"
    assert map_restock_route("Pringles", {"robot_warehouse_restock_pringles"}) == "robot_warehouse_restock_pringles"
    assert map_restock_route("lays", {"robot_warehouse_restock_pringles"}) == "robot_warehouse_restock_fallback"
    assert backend_robot("DOCK_TO_WAREHOUSE") == backend_robot("WAREHOUSE_TO_SHELF") == "warehouse"
    assert backend_robot("SHELF_INSPECTION") == "service"
    crates = [("a", 10, "n1", 0.1), ("b", 10, "n1", 0.5), ("c", 17, "n2", 0.1), ("d", 17, "n2", 0.5)]
    assert plan_pickups(crates, 0) == []
    assert plan_pickups(crates, 20) == [("d", 17, 17, "n2"), ("c", 3, 17, "n2")]  # fullest stop first, top crate first, last one partial
    assert plan_pickups(crates, 40) == [("d", 17, 17, "n2"), ("c", 17, 17, "n2"), ("b", 6, 10, "n1")]
    assert [t[0] for t in plan_pickups(crates, 999)] == ["d", "c", "b", "a"]  # asking for more than exists: everything, no error
    assert plan_pickups([], 5) == []
    print("sim_plan ok")
