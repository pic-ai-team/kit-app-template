"""Plain-pytest checks for the robot navigation logic that does not need Kit (carb/omni are stubbed).

Run from this folder:  python -m pytest test_robot_nav.py --import-mode=importlib -p no:cacheprovider
(importlib mode: the package one level up imports Kit, so it must not be imported as a package.)
"""
import importlib
import sys
import types
from pathlib import Path

import pytest

ROBOTS = Path(__file__).resolve().parent


def _load():
    for name in ("carb", "omni", "omni.kit", "omni.kit.app"):
        sys.modules.setdefault(name, types.ModuleType(name))
    for lvl in ("log_info", "log_warn", "log_error"):
        setattr(sys.modules["carb"], lvl, lambda *a, **k: None)
    pkg = types.ModuleType("kitrobots")
    pkg.__path__ = [str(ROBOTS)]
    sys.modules["kitrobots"] = pkg
    return importlib.import_module("kitrobots.robot_nav_mesh"), importlib.import_module("kitrobots.robot_drive_controller")


nav, drive = _load()

START, GOAL, MID = (0.55, 0.35), (7.5, 0.35), (4.0, 0.35)


def corridor(blocked_at_col=None):
    """80 x 7 cells of 0.1 m, walls on the top/bottom row: a 0.5 m wide corridor. A full-height wall at
    `blocked_at_col` closes it for good. The view is treated as already inflated (robot radius 0.1)."""
    rows = ["#" * 80] + ["." * 80] * 5 + ["#" * 80]
    if blocked_at_col is not None:
        rows = [r[:blocked_at_col] + "#" + r[blocked_at_col + 1:] for r in rows]
    m = nav.RobotNavMesh(cell_size=0.1, robot_radius=0.1)
    m._grid = [[nav.OBSTACLE if ch == "#" else nav.FREE for ch in r] for r in rows]
    m._height, m._width, m._origin_x, m._origin_y, m._built = len(rows), 80, 0.0, 0.0, True
    return m


@pytest.fixture(autouse=True)
def clean_customers():
    nav.configure_customers(radius_m=0.3, max_wait_s=60.0)
    nav.set_customers([])
    yield
    nav.set_customers([])


def make_drive(mesh, pos=START):
    d = drive.RobotDriveController(nav_mesh=mesh, robot_id="t")
    d.get_position = lambda: (pos[0], pos[1], 0.0, 0.0)  # no USD stage: the robot just stands at `pos`
    d.arrived = []
    d.set_on_arrive(lambda: d.arrived.append(1))
    return d


# --- planner ------------------------------------------------------------------------------------------------
def test_free_corridor_plans_all_the_way():
    path, status = corridor().plan(START, GOAL)
    assert status == "ok" and abs(path[-1][0] - GOAL[0]) < 0.2


def test_customer_in_the_corridor_gives_the_closest_point_and_clears_again():
    mesh = corridor()
    nav.set_customers([MID])
    path, status = mesh.plan(START, GOAL)
    assert status == "customer_blocked" and 2.0 < path[-1][0] < MID[0] - 0.3  # stops in front of the customer
    nav.set_customers([])
    assert mesh.plan(START, GOAL)[1] == "ok"


def test_goal_behind_a_wall_is_unreachable_even_without_customers():
    assert corridor(blocked_at_col=40).plan(START, GOAL) == (None, "unreachable")


def test_customer_set_only_bumps_the_version_when_it_changes():
    nav.set_customers([MID])
    v = nav.customers_version()
    nav.set_customers([MID])
    assert nav.customers_version() == v
    nav.set_customers([])
    assert nav.customers_version() == v + 1


def test_customer_in_the_way_checks_the_segment_and_ignores_one_already_touching_the_robot():
    mesh = corridor()
    nav.set_customers([MID])
    assert mesh.customer_in_the_way(*START, *GOAL)
    assert not mesh.customer_in_the_way(5.0, 0.35, *GOAL)  # customer is behind the robot
    assert not mesh.customer_in_the_way(4.1, 0.35, *GOAL)  # touching the robot: let it drive away, not deadlock


# --- drive controller -----------------------------------------------------------------------------------------
def test_blocked_corridor_drives_to_the_closest_point_then_waits_instead_of_arriving():
    d = make_drive(corridor())
    nav.set_customers([MID])
    assert d.navigate_to(*GOAL) and d._command_queue and d._partial
    d._command_queue.clear()
    d._begin_next_command()
    assert d._state == drive.DriveState.WAITING and not d.arrived


def test_waiting_robot_resumes_as_soon_as_the_customer_leaves():
    d = make_drive(corridor())
    nav.set_customers([MID])
    d.navigate_to(*GOAL)
    d._command_queue.clear()
    d._begin_next_command()
    nav.set_customers([])
    d._tick_wait(1.0)
    assert d._state == drive.DriveState.IDLE and d._command_queue and not d._partial and not d.blocked_reason


def test_waiting_robot_gives_up_after_max_wait_and_reports_why():
    d = make_drive(corridor())
    nav.set_customers([MID])
    d.navigate_to(*GOAL)
    d._command_queue.clear()
    d._begin_next_command()
    for _ in range(3):
        d._tick_wait(20.0)
    assert d.blocked_reason == "customer_blocked" and d.waited_s == pytest.approx(60.0)
    assert d.arrived == [1] and d._state == drive.DriveState.IDLE


def test_unreachable_goal_is_refused_with_a_reason_not_driven_straight():
    d = make_drive(corridor(blocked_at_col=40))
    assert d.navigate_to(*GOAL) is False and d.blocked_reason == "unreachable" and not d._command_queue


def test_customer_appearing_ahead_while_driving_stops_the_robot_and_replans():
    d = make_drive(corridor())
    assert d.navigate_to(*GOAL) and not d._partial
    nav.set_customers([MID])
    assert d._hold_if_customer_ahead(*START, *GOAL)
    assert d._state == drive.DriveState.WAITING and not d._command_queue and d._partial
    d._tick_wait(0.1)  # version changed since the plan: replans from where it stands, toward the closest point
    assert d._partial and d._state in (drive.DriveState.IDLE, drive.DriveState.WAITING)


def test_waiting_robot_with_nothing_left_to_drive_still_reports_arrival():
    d = make_drive(corridor())
    d._goal, d._partial, d._plan_version, d._state = (START[0], START[1], None), True, -1, drive.DriveState.WAITING
    d._tick_wait(0.1)  # re-plan: already standing on the goal, so no commands are queued
    assert d.arrived == [1] and d._state == drive.DriveState.IDLE
