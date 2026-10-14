"""Tier 2 sync: Kit as a consumer/actuator of the backend simulation.

* the backend PUSHES sequenced visual events (POST /sim/events); Kit applies them, renders a frame and acks.
  The backend holds its clock until the ack. Events: customer_spawn (items leave the shelf in the same batch),
  customer_leave, delivery, spoilage, resync, run_end.
* GET /api/sim/state is only the resync path (startup, a missed/failed push, a sequence gap) and a slow heartbeat;
  a failed pull leaves the stage untouched.
* execute robot tasks pushed by the backend (POST /sim/task), then report task_done / task_blocked with the
  measured physics duration to POST /api/sim/event. The sim clock is frozen on the backend until we report.
"""
import asyncio
import json
import math
import os
import random
import time
import urllib.error
import urllib.request

import carb
import omni.kit.app
import omni.usd
from pxr import Gf, UsdGeom

from ..api_server import backend_url
from ..robots.robot_controller import ROBOT_CONFIG_DATA
from ..robots.robot_fleet import get_robot_fleet
from .sim_plan import (CLEANUP_S, DOCK_POSITION, ROBOT_IDS, SERVICE_ROBOT_RESTING_POSITION, SERVICE_ROUTES, STANDOFF_M, backend_robot, crate_sizes,
                       diff_counts, plan_pickups, map_restock_route, map_warehouse_stop_route, standoff_point)
from ..robots.robot_nav_mesh import configure_customers, set_customers
from ..usd_spawner import _USD_BASE, _cfg, _warehouse_cargo, crate_packing, set_warehouse_capacity, slot_stop

HEARTBEAT_S = 10.0
MIN_HOLD_S = 0.4  # let the viewport show a visual batch before acking, so fast-forward doesn't flash past it
CUSTOMER_ROOT = "/World/Customers"
TASK_TIMEOUT_S = 900.0  # per route leg
ARRIVE_TOL_M = float(_cfg.get("robot_arrive_tolerance_m", 1.0))  # a leg only counts as arrived this close to its last waypoint (nav mesh snaps goals)
EVENT_WAIT_S = 15.0  # max wait for the pushed events a task depends on
SETTLE_TIMEOUT_S = 30.0  # max wait for the backend to apply a reported task
RESTOCK_PAUSE_S = 1.0  # the robot stays at the shelf this long after a restock before driving on
POPULATE_WAIT_S = 20.0  # max wait for the initial store population; stays under the backend's 30 s push timeout
_instance = None
# customers block robots (the manager must weigh sending one out): body radius and how long a robot waits for the way to clear
configure_customers(_cfg.get("customer_radius_m", 0.3), _cfg.get("robot_max_wait_s", 60.0))


def get_sim_sync():
    return _instance


def _http(method: str, path: str, payload: dict | None = None, timeout: float = 5.0):
    """Blocking; call via run_in_executor. -> (status, json|None); status 0 = unreachable."""
    data = json.dumps(payload).encode() if payload is not None else None
    req = urllib.request.Request(f"{backend_url()}{path}", data=data, method=method,
                                 headers={"Content-Type": "application/json"} if data else {})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, json.loads(r.read().decode() or "null")
    except urllib.error.HTTPError as e:
        return e.code, None
    except Exception:
        return 0, None


async def _call(method: str, path: str, payload: dict | None = None):
    return await asyncio.get_event_loop().run_in_executor(None, _http, method, path, payload)


class SimSync:
    """Tier 2: drives the Kit stage from the backend's simulation state.

    State it carries (all of it is per-run memory; the backend DB is the truth, we just keep
    the stage and these in step):

    _get_usd_spawner   -> the UsdSpawner, fetched by lambda because stage reloads replace it.
    _heartbeat         the heartbeat coroutine, started by start().
    _active_tasks      task_id -> asyncio.Future of the robot tasks currently executing (cancelled on stop()
                       and when the run ends; a cancelled task puts its crate back).
    _holds             ids of warehouse tasks between "started" and "backend applied it". The stage runs ahead of the
                       backend in that window (crates moved, the stock move is applied only on task completion), so
                       reconcile is skipped while any hold exists; every task's completion reconciles once.
    _lock              serialises reconcile (heartbeat, event gaps and task completions all call it).
    _robot_locks       one lock per robot: its next task starts only after the previous one was applied + reconciled.
    _pending           robot -> tasks submitted and not finished; the robot only rests at the dock when this is 0.
    _rest_tasks        robot -> the drive back to the dock, cancelled by the next submit.
    _stale             a task's stock move could not be confirmed; the next heartbeat reconciles even without a seq gap
                       (stock moves bump no seq, so the heartbeat cannot see them).
    _rack_cache        sku -> planogram rack data pulled from the backend, so _spawn_on_shelves
                       doesn't GET the layout on every restock. Caches only non-empty results
                       (a transient failure must not poison it). Cleared when the spawner changes (stage reload).
    _phys_limit        sku -> max units that physically fit on the real shelves, learned from a
                       restock that came up short. Keeps reconcile from re-attempting the same
                       impossible restock every sync (and from the visual add/remove thrash). Cleared with _rack_cache.
    last_state         the last state dict pulled while a run was active. None == "not in a sim
                       run / stage already handed back". The inactive branch of sync_once uses
                       non-None as "the run ended without telling us" -> scan stage to inventory.
    _event_seq         seq of the last event Kit applied. Divergence from the backend's seq ==
                       missed push -> resync. Reset to 0 on run_end/no active run.
    _gap_seen          "a seq mismatch has already been seen once" — one-beat debounce so we don't
                       resync while a push is in flight during the heartbeat.
    """
    def __init__(self, get_usd_spawner):
        self._get_usd_spawner = get_usd_spawner  # usd_spawner is recreated on stage reload, so never cache it
        self._heartbeat = None
        self._active_tasks: dict[int, asyncio.Future] = {}
        self._holds: set[int] = set()
        self._leftover: dict[int, tuple] = {}  # task id -> (crate on the robot, units left in it, its warehouse stop)
        self._lock = asyncio.Lock()
        self._robot_locks: dict[str, asyncio.Lock] = {}
        self._pending: dict[str, int] = {}
        self._rest_tasks: dict[str, asyncio.Future] = {}
        self._stale = False
        self._rack_cache: dict[str, list[dict]] = {}
        self._phys_limit: dict[str, int] = {}  # SKU -> most units that physically fit (learned from failed restocks)
        self._cache_owner = None  # the spawner _rack_cache/_phys_limit were learned on; a stage reload replaces it
        self.last_state: dict | None = None
        self._event_seq = 0
        self._gap_seen = False
        self._customer_xy: dict = {}  # customer id -> (x, y) as placed on the stage; the robots' nav grids avoid these

    # --- lifecycle --------------------------------------------------------
    def start(self) -> None:
        global _instance
        _instance = self
        self._heartbeat = asyncio.ensure_future(self._loop())

    def stop(self) -> None:
        global _instance
        _instance = None
        if self._heartbeat:
            self._heartbeat.cancel()
        for f in [*self._active_tasks.values(), *self._rest_tasks.values()]:
            f.cancel()

    # --- heartbeat / resync -------------------------------------------------
    async def _loop(self) -> None:
        while True:
            try:
                await self.sync_once(heartbeat=True)
            except asyncio.CancelledError:
                raise
            except Exception as e:
                carb.log_error(f"[SimSync] heartbeat error: {e}")
            await asyncio.sleep(HEARTBEAT_S)

    async def _pull(self) -> dict | None:
        """GET the full state. None when there is nothing to reconcile: no spawner, backend unreachable, or no active run
        (that branch also hands the stage back to the normal inventory)."""
        usd_spawner = self._get_usd_spawner()
        if usd_spawner is None:
            return None
        status, state = await _call("GET", "/api/sim/state")
        if status != 200 or not state:  # backend unreachable: leave the stage untouched
            return None
        if not state.get("active"):  # no active run: normal Kit behaviour (ItemInstances) resumes
            # last_state non-None == the beat where the run ended; if run_end never arrived (missed push,
            # backend restart), this is the only chance to hand the sim-era stage back to the inventory.
            if self.last_state is not None:
                await self._cancel_tasks()  # a crate on the robot would be lost to the scan: put it back first
                usd_spawner._scan_stage_to_inventory()
            usd_spawner._sim_mode = False
            self.last_state = None
            self._clear_customers()
            self._event_seq = 0
            return None
        usd_spawner._sim_mode = True
        self.last_state = state
        set_warehouse_capacity(state.get("warehouse_capacity"))  # sizes crates; Kit enforces nothing itself
        return state

    async def sync_once(self, heartbeat: bool = False, sku: str | None = None, shelf_only: bool = False) -> None:
        """Pull the full state and reconcile the stage. Heartbeat mode only reconciles when we are out of step with the
        backend. Pull and reconcile share one lock, so a stale pull can never be applied after a newer one.
        `sku`: a task just landed for it, so only its shelf items are touched; other SKUs wait for the heartbeat.
        `shelf_only`: a robot still carries a crate and a full reconcise would delete that crate: reconcile the shelf despite the hold and leave
        crates/customers/incidents and the seq to the full pass once the crate has been delivered back to the warehouse.
        ."""
        async with self._lock:
            spawner = self._get_usd_spawner()
            if spawner is not None and not spawner._store_populated:  # no sim mode / reconcile while the store is being filled
                return
            state = await self._pull()
            if state is None:
                return
            if heartbeat and not self._stale:
                behind = state.get("seq", 0) != self._event_seq
                if not behind or not self._gap_seen:  # tolerate one beat: a push may be in flight
                    self._gap_seen = behind
                    return
            self._gap_seen = False
            if self._holds and not shelf_only:  # a warehouse robot is mid-task: its completion reconciles
                return
            drift = await self.reconcile(state, sku, shelf_only)
            if shelf_only:
                return
            self._event_seq = state.get("seq", 0)
            self._stale = drift  # a scoped pass left other SKUs out of step: the next heartbeat reconciles them

    async def _cancel_tasks(self) -> None:
        """Cancel every robot task (each puts its crate back) and wait for them, except the caller."""
        me = asyncio.current_task()
        tasks = [f for f in [*self._active_tasks.values(), *self._rest_tasks.values()] if f is not me]
        for f in tasks:
            f.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)

    async def _wait_populated(self, usd_spawner) -> bool:
        """Give the store time to populate with its initial stock before applying any events."""
        deadline = time.monotonic() + POPULATE_WAIT_S
        while not usd_spawner._store_populated:
            if time.monotonic() > deadline:
                carb.log_warn("[SimSync] initial store population still running: events not applied yet")
                return False
            await asyncio.sleep(0.25)
        return True

    # --- pushed events ------------------------------------------------------
    async def apply_events(self, events: list[dict]) -> bool:
        """Apply one pushed batch in order, render, ack. False asks the backend to retry/resync."""
        usd_spawner = self._get_usd_spawner()
        if usd_spawner is None or not await self._wait_populated(usd_spawner):
            return False
        usd_spawner._sim_mode = True
        visual = False
        for event in events:
            try:
                visual |= await self._apply_one(usd_spawner, event)
            except Exception as e:  # a render glitch must not stall the sim clock: log, then resync
                carb.log_error(f"[SimSync] event {event.get('type')} #{event.get('seq')} failed: {e}")
                # Don't bump _event_seq past an event we did NOT apply — that hides the loss from every
                # later check. Pulling is safe mid-batch: applied events converge, later ones are skipped.
                await self.sync_once()
        if visual:
            await omni.kit.app.get_app().next_update_async()
            await asyncio.sleep(MIN_HOLD_S)
        return True

    async def _apply_one(self, usd_spawner, event: dict) -> bool:
        """Apply a single event. -> True if something visual changed."""
        kind = event.get("type")
        if kind == "resync":
            await self.sync_once()
            return True
        if kind == "run_end":
            await self._cancel_tasks()  # a crate still on the robot goes back before the stage is handed over
            usd_spawner._sim_mode = False
            usd_spawner._scan_stage_to_inventory()
            self._clear_customers()
            self._event_seq = 0
            self.last_state = None  # handoff done; the heartbeat's inactive branch must not rescan
            return False
        seq = event.get("seq")
        if seq is not None and seq <= self._event_seq:  # a pull (or a retried batch) already contains it
            return False
        if seq is not None and seq != self._event_seq + 1:
            carb.log_warn(f"[SimSync] event gap (have {self._event_seq}, got {seq}): resyncing")
            await self.sync_once()
            if seq <= self._event_seq:  # the pull covers this event too
                return True
        try:
            if kind == "customer_spawn":
                self._customer_spawn(usd_spawner, event)
            elif kind == "customer_leave":
                self._customer_leave(event["id"])
            elif kind == "delivery":
                for units in crate_sizes(int(event["qty"]), crate_packing("dock")):
                    usd_spawner._spawn_crate("dock", event["sku"], units)
            elif kind == "incident_spawn":
                usd_spawner._on_incident_spawn_request({"incident_type": event["incident_type"], "incident_id": str(event["id"])})
            elif kind == "incident_clear":
                usd_spawner._on_incident_delete_request({"incident_id": str(event["id"])})
            elif kind == "spoilage":
                if event.get("loc") == "shelf":
                    usd_spawner._delete_usd(event["sku"])
                else:
                    await self.sync_once()  # crate contents changed; a seq pull can't see that, so re-bucket now
        finally:
            if seq is not None:
                self._event_seq = seq
        return True

    # --- customers (static placeholder props; the backend decides where and for how long) ---
    @staticmethod
    def _customer_path(cid) -> str:
        return f"{CUSTOMER_ROOT}/Customer_{cid}"

    def _robot_positions(self) -> list:
        """xy of every live robot — customers must not spawn inside one."""
        try:
            robot_fleet = get_robot_fleet()
        except Exception:
            return []
        out = []
        for key in ROBOT_CONFIG_DATA:
            try:
                pos = (robot_fleet.get_robot(key).get_status() or {}).get("position")
            except Exception:
                continue
            if pos:
                out.append(list(pos[:2]))
        return out

    def _pick_clear(self, pos: list, spots: list | None) -> list:
        """Spawn position cleared of robots. Candidates: the aisle's own free spots (legal floor, shipped in
        the event) + the original pos; pick the one with max distance to the nearest robot. Only falls back to
        a ring around the robot if nothing in the aisle is clear (robot parked across the whole front)."""
        keepout = float(_cfg.get("customer_robot_keepout_m", 1.5))
        robots = self._robot_positions()
        if not robots:
            return pos
        cands = [pos] + (spots or [])
        cands = [c for c in cands if c]
        best = max(cands, key=lambda p: min(math.hypot(p[0] - rx, p[1] - ry) for rx, ry in robots))
        if min(math.hypot(best[0] - rx, best[1] - ry) for rx, ry in robots) >= keepout:
            return best
        rx, ry = max(robots, key=lambda q: math.hypot(pos[0] - q[0], pos[1] - q[1]))
        for _ in range(16):  # last resort: a legal-ish floor point on a ring around the robot
            pos = [rx + keepout * 1.2 * math.cos(random.uniform(0, 2 * math.pi)),
                   ry + keepout * 1.2 * math.sin(random.uniform(0, 2 * math.pi))]
            if all(math.hypot(pos[0] - rx2, pos[1] - ry2) > keepout for rx2, ry2 in robots):
                return pos
        return pos

    def _customer_spawn(self, usd_spawner, event: dict) -> None:
        # items vanish in the same step the customer appears
        left, have = event.get("shelf_left") or {}, None
        for sku, n in (event.get("bought") or {}).items():
            n = int(n)
            if sku in self._phys_limit and sku in left:  # the stage holds only what physically fits: a sale below that
                have = have or usd_spawner._count_store_items()  # limit removes nothing, or the next sync refills it
                n = max(0, have.get(sku, 0) - min(int(left[sku]), self._phys_limit[sku]))
            for _ in range(n):
                usd_spawner._delete_usd(sku)
        pos = event.get("pos")
        if not pos:
            return
        pos = self._pick_clear(pos, event.get("spots"))
        self._customer_xy[event["id"]] = (pos[0], pos[1])
        set_customers(self._customer_xy.values())
        if event.get("id") is not None and (abs(pos[0] - event["pos"][0]) > 0.01 or abs(pos[1] - event["pos"][1]) > 0.01):
            # tell the backend where this customer really stands, so state/observation/next reconcile agree
            asyncio.ensure_future(_call("POST", "/api/sim/event", {"type": "customer_pos", "id": event["id"], "pos": pos}))
        stage = omni.usd.get_context().get_stage()
        if not stage.GetPrimAtPath(CUSTOMER_ROOT):
            UsdGeom.Xform.Define(stage, CUSTOMER_ROOT)
        path = self._customer_path(event["id"])
        files = [f if os.path.isabs(f) else os.path.join(_USD_BASE, f) for f in _cfg.get("warehouse_customer_usd_files", [])]
        files = [f for f in files if os.path.isfile(f)]
        if files:
            xf = UsdGeom.Xform.Define(stage, path)
            ref = UsdGeom.Xform.Define(stage, path + "/Ref")  # asset root has its own xformOps, so move the parent instead
            ref.GetPrim().GetReferences().AddReference(random.choice(files))
            xf.AddTranslateOp().Set(Gf.Vec3d(pos[0], pos[1], 0))  # asset origin assumed at the feet
            xf.AddRotateZOp().Set(float(event.get("yaw") or 0))  # asset looks along +x; yaw turns it to the shelf
            return
        cap = UsdGeom.Capsule.Define(stage, path)  # fallback: no customer asset configured/found
        cap.CreateHeightAttr(1.1)
        cap.CreateRadiusAttr(0.25)
        cap.CreateDisplayColorAttr([Gf.Vec3f(0.2, 0.5, 0.9)])
        UsdGeom.Xformable(cap).AddTranslateOp().Set(Gf.Vec3d(pos[0], pos[1], 0.8))  # z-up; capsule rests on the floor

    def _customer_leave(self, cid) -> None:
        omni.usd.get_context().get_stage().RemovePrim(self._customer_path(cid))
        self._customer_xy.pop(cid, None)
        set_customers(self._customer_xy.values())

    def _clear_customers(self) -> None:
        self._customer_xy.clear()
        set_customers([])
        stage = omni.usd.get_context().get_stage()
        if stage and stage.GetPrimAtPath(CUSTOMER_ROOT):
            stage.RemovePrim(CUSTOMER_ROOT)

    # --- reconcile --------------------------------------------------------
    async def reconcile(self, state: dict, sku: str | None = None, shelf_only: bool = False) -> bool:
        """-> True when a scoped pass (`sku`) left other SKUs' shelf items out of step. `shelf_only` stops after step 1."""
        usd_spawner = self._get_usd_spawner()
        if usd_spawner is not self._cache_owner:  # new stage/layout: shelf geometry and limits must be relearned
            self._rack_cache.clear()
            self._phys_limit.clear()
            self._cache_owner = usd_spawner
        storage = state.get("storage", {})
        items = state.get("items", {})
        app = omni.kit.app.get_app()

        # 1. store shelf items (only SKUs the sim knows; other stage items are left alone)
        have = usd_spawner._count_store_items()
        want = {k: min(n, self._phys_limit.get(k, n)) for k, n in items.get("shelf", {}).items()}
        add, rem = diff_counts(want, {k: v for k, v in have.items() if k in storage})
        drift = bool(sku) and any(k != sku for k in (*add, *rem))
        if sku:  # task landing: the robot's SKU only; any other diff is drift, left to the next heartbeat
            add, rem = {k: v for k, v in add.items() if k == sku}, {k: v for k, v in rem.items() if k == sku}
        if add or rem:
            carb.log_info(f"[SimSync] reconcile shelf: add={dict(list(add.items())[:8])} remove={dict(list(rem.items())[:8])}")
        for k, n in rem.items():
            for _ in range(n):
                usd_spawner._delete_usd(k)
        for k, n in add.items():
            got = await self._spawn_on_shelves(usd_spawner, k, n)
            if got < n:  # physically can't hold more: stop asking, or every sync repeats the same restock
                self._phys_limit[k] = have.get(k, 0) + got
                carb.log_warn(f"[SimSync] only {got}/{n} {k} fit on the physical shelves (limit {self._phys_limit[k]})")
            await app.next_update_async()
        if shelf_only:  # a crate is still on the robot: it is not in the crate index, a crate pass would duplicate it
            return drift

        # 2. visual crates: dock + warehouse sections (units -> ceil(units / capacity) crates)
        want_crates: dict = {}
        for sku, n in items.get("dock", {}).items():
            want_crates[("dock", sku)] = n
        for sku, n in items.get("warehouse", {}).items():
            want_crates[(storage.get(sku, "normal"), sku)] = n
        have_crates = usd_spawner._crate_index()
        for key in want_crates.keys() | {k for k in have_crates if k[1] in storage}:
            self._reconcile_crates(usd_spawner, key, want_crates.get(key, 0), have_crates.get(key, []))
        await app.next_update_async()

        # 3. customers: rebuild from the snapshot (static props)
        self._clear_customers()
        for c in state.get("customers", []):
            self._customer_spawn(usd_spawner, {"id": c["id"], "pos": c.get("pos"), "spots": c.get("spots"), "yaw": c.get("yaw"), "bought": {}})

        # 4. incidents: the backend owns id + type, Kit picks where (purely visual; a respawn lands somewhere else)
        self._reconcile_incidents(usd_spawner, state.get("incident_list", []))
        return drift

    async def _spawn_on_shelves(self, usd_spawner, sku: str, qty: int) -> int:
        racks = self._rack_cache.get(sku)
        if racks is None:
            status, data = await _call("GET", f"/api/store-layout/{sku}")
            racks = []
            for rid in (data or {}).get("rack_ids", []) if status == 200 else []:
                st, info = await _call("GET", f"/api/store-layout/racks/{rid}/planogram")
                if st == 200 and info:
                    racks.append(info)
            if racks:  # don't cache a transient failure
                self._rack_cache[sku] = racks
        done = 0
        for rack_info in racks:
            if done >= qty:
                break
            ok, n = usd_spawner._restock_product(rack_info, sku, qty - done)
            done += n if ok else 0
        return done

    @staticmethod
    def _reconcile_crates(usd_spawner, key: tuple, units: int, actual: list) -> None:
        loc, sku = key
        desired = crate_sizes(units, crate_packing(loc))
        # highest crates first: a stack must lose/keep its top, never its middle (usd_spawner._crate_z)
        actual = sorted(actual, key=lambda pa: -usd_spawner._crate_z(pa[0]))
        for path, _ in actual[len(desired):]:
            usd_spawner._remove_crate(path)
        for i, size in enumerate(desired):
            if i < len(actual):
                if actual[i][1] != size:
                    omni.usd.get_context().get_stage().GetPrimAtPath(actual[i][0]).SetCustomDataByKey("unit_count", size)
            elif usd_spawner._spawn_crate(loc, sku, size) is None:
                break

    @staticmethod
    def _reconcile_incidents(usd_spawner, want: list[dict]) -> None:
        kinds = {str(i["id"]): i["kind"] for i in want}
        for iid in [i for i in usd_spawner._active_incidents if i not in kinds]:
            usd_spawner._on_incident_delete_request({"incident_id": iid})
        for iid, kind in kinds.items():
            if iid not in usd_spawner._active_incidents:
                usd_spawner._on_incident_spawn_request({"incident_type": kind, "incident_id": iid})

    # --- robot tasks ------------------------------------------------------
    # One task at a time per robot (the backend guarantees it; the lock makes it hold across the settle below).
    #   warehouse task = wait for the pushed events it depends on -> hold reconcile -> drive the route legs, moving crates
    #   at their ends -> report -> wait until the backend applied it -> release the hold -> reconcile -> rest at the dock.
    # The stage is in its post-task state BEFORE the report; the backend applies the stock move only after it.
    @staticmethod
    def _task_robot(task: dict) -> str:
        return ROBOT_IDS[backend_robot(task.get("kind", ""))]

    def submit(self, task: dict) -> None:
        tid, robot = int(task["task_id"]), self._task_robot(task)
        rest = self._rest_tasks.pop(robot, None)
        if rest:
            rest.cancel()  # the robot is needed: abandon the drive back to the dock (the rest handler stops the drive)
        self._pending[robot] = self._pending.get(robot, 0) + 1
        self._active_tasks[tid] = asyncio.ensure_future(self._run_task(tid, task, robot))

    async def _run_task(self, tid: int, task: dict, robot_id: str) -> None:
        rest = False
        try:
            async with self._robot_locks.setdefault(robot_id, asyncio.Lock()):
                rest = await self._run_locked(tid, task, robot_id)
        finally:
            self._holds.discard(tid)
            self._active_tasks.pop(tid, None)
            self._pending[robot_id] -= 1
            rest = rest and not self._pending[robot_id]
            if not rest:  # no drive home follows: release the clock hold _run_locked took before reporting
                await _call("POST", "/api/sim/event", {"type": "rest_done", "robot": robot_id})
        if rest:
            self._rest_tasks[robot_id] = asyncio.ensure_future(self._rest(robot_id))

    async def _run_locked(self, tid: int, task: dict, robot_id: str) -> bool:
        """-> True when the robot is idle afterwards and should drive home."""
        warehouse = backend_robot(task.get("kind", "")) == "warehouse"
        if warehouse or task.get("kind") == "INCIDENT_CLEANUP":
            await self._wait_events()  # a cleanup needs its incident spawned on the stage first
        if warehouse:
            self._holds.add(tid)  # no await between the wait and the hold, so no reconcile slips in
        t0, ok, err = time.monotonic(), False, ""
        try:
            ok, err = await self._execute(task, robot_id)
        except asyncio.CancelledError:  # run ended / superseded: nobody can drive it, the crate snaps back to its slot
            self._leftover.pop(tid, None)
            self._return_cargo()
            raise
        except Exception as e:
            err = str(e)
            carb.log_error(f"[SimSync] task {tid} failed: {e}")
        leftover = self._leftover.pop(tid, None)
        if leftover is None and not ok and warehouse:  # blocked mid-carry: the crate rides home like a leftover, whole
            leftover = next(((p, None, slot_stop(c["location"], c["pos"])) for p, c in _warehouse_cargo.items()), None)
        if not ok:
            carb.log_warn(f"[SimSync] task {tid} {task.get('kind')} blocked: {err}")
        duration = time.monotonic() - t0
        reason = err.split(":")[0] if err.split(":")[0] in ("customer_blocked", "unreachable") else ""
        robot_controller = get_robot_fleet().get_robot(robot_id)
        waited = round(getattr(robot_controller, "waited_s", 0.0), 1)
        try:
            # hold the backend clock to 1 s/s from the moment the task closes until the robot is home (see _rest);
            # otherwise it fast-forwards through the settle below and customers despawn in one burst
            await _call("POST", "/api/sim/event", {"type": "rest_start", "robot": robot_id})
            # retry the report briefly: the backend clock is frozen until it hears from us
            for _ in range(30):
                status, _ = await _call("POST", "/api/sim/event", {
                    "type": "task_done" if ok else "task_blocked", "task_id": tid, "duration": duration, "error": err,
                    "reason": reason, "waited_s": waited})
                if status == 200:
                    break
                await asyncio.sleep(2)
            state = await self._settle(tid, task, shelf_only=bool(leftover))  # shelf items appear at the restock point
            if ok and task.get("kind") == "WAREHOUSE_TO_SHELF":
                await asyncio.sleep(RESTOCK_PAUSE_S)  # the robot lingers at the shelf before driving on
            if leftover:  # the crate (rest of it, or all of it after a blocked trip) goes back before the next task
                on_robot, units, stop = leftover
                robot_controller.reset_wait()  # the failed leg's blocked_reason / wait budget must not fail the way back
                err = await self._drive(robot_id, map_warehouse_stop_route(stop))
                if err:
                    carb.log_warn(f"[SimSync] task {tid}: could not drive the crate back: {err}")
                else:
                    self._get_usd_spawner()._put_crate(on_robot, units=units)
        finally:
            self._return_cargo()  # still on the robot (drive home failed / cancelled): snap it to its slot
            if leftover:
                self._holds.discard(tid)
        if leftover:
            await self.sync_once(sku=task.get("sku"))  # crates and the rest, now that the crate is down
        return bool(state and self._idle(state, task))

    def _return_cargo(self) -> None:
        """Last resort: every crate still on the robot snaps back to the slot it came from (no-op when none)."""
        if (usd_spawner := self._get_usd_spawner()) is not None:
            usd_spawner._return_all_cargo()

    async def _wait_events(self) -> None:
        """The backend hands a task over before it pushes that step's events (e.g. the delivery whose dock crates the
        robot is about to load), so wait until every event up to the current backend seq has been applied."""
        status, state = await _call("GET", "/api/sim/state")
        if status != 200 or not state or not state.get("active"):
            return
        deadline = time.monotonic() + EVENT_WAIT_S
        while self._event_seq < state.get("seq", 0) and time.monotonic() < deadline:
            await asyncio.sleep(0.1)

    async def _settle(self, tid: int, task: dict, shelf_only: bool = False) -> dict | None:
        """Wait until the backend applied the reported task (its stock move lands in the step after the report), then
        release the hold and reconcile once. -> the state seen, None if the backend never applied it.
        `shelf_only`: the robot still carries a leftover crate, so keep the hold and sync only the shelf."""
        name, deadline = backend_robot(task.get("kind", "")), time.monotonic() + SETTLE_TIMEOUT_S
        while time.monotonic() < deadline:
            status, state = await _call("GET", "/api/sim/state")
            if status == 200 and state:
                cur = ((state.get("robots") or {}).get(name) or {}).get("current")
                if not state.get("active") or not cur or cur.get("id") != tid:
                    if not shelf_only:
                        self._holds.discard(tid)
                    await self.sync_once(sku=task.get("sku"), shelf_only=shelf_only)
                    return state
            await asyncio.sleep(0.3)
        carb.log_warn(f"[SimSync] task {tid}: backend did not apply it within {SETTLE_TIMEOUT_S:.0f}s; heartbeat will resync")
        self._stale = True
        return None

    @staticmethod
    def _idle(state: dict, task: dict) -> bool:
        r = (state.get("robots") or {}).get(backend_robot(task.get("kind", ""))) or {}
        return state.get("active") and not r.get("current") and not r.get("queued")

    async def _rest(self, robot_id: str) -> None:
        """Drive back to the base. The backend is told, so its clock keeps its 1 s/s pace until the robot is there
        (with no task open it would fast-forward past the drive)."""
        await _call("POST", "/api/sim/event", {"type": "rest_start", "robot": robot_id})
        try:
            if robot_id == "warehouse_robot":
                err = await self._drive(robot_id, DOCK_POSITION, optional=True)
            elif robot_id == "service_robot":
                err = await self._drive(robot_id, SERVICE_ROBOT_RESTING_POSITION, optional=True)
            else:
                err = f"Unknown robot: {robot_id}"
            if err:
                carb.log_warn(f"[SimSync] {robot_id} could not drive back to the dock: {err}")
        finally:  # also on cancel (the robot is needed again): the clock must not wait for a drive that was dropped
            self._rest_tasks.pop(robot_id, None)
            await _call("POST", "/api/sim/event", {"type": "rest_done", "robot": robot_id})

    @staticmethod
    def _places(robot_controller) -> dict:
        """Everything the robot can be sent to by name: nav points ({location, yaw}) and routes ({waypoints}). A point
        shadows a route of the same name."""
        return {**robot_controller.get_routes(), **robot_controller.get_nav_positions()}

    async def _drive(self, robot_id: str, place: str, optional: bool = False) -> str:
        """Drive to a named nav point or run a named route to its end. -> "" when the robot arrived, else why not. An
        undefined name is a failure unless `optional` (then the leg is skipped)."""
        robot_fleet = get_robot_fleet()
        robot_controller = robot_fleet.get_robot(robot_id)
        place = place.lower().strip().replace(" ", "_")  # the controller's own key normalisation
        found = self._places(robot_controller).get(place)
        if not found:
            if optional:
                return ""
            carb.log_error(f"[SimSync] '{place}' is neither a nav point (nav_presets.json) nor a route (nav_routes.json)")
            return f"{place} is not defined"
        is_point = "location" in found
        waypoints = [found] if is_point else found.get("waypoints")
        if not waypoints:
            return f"{place} has no waypoints"
        res = robot_fleet.navigate_to_point(place, robot_id=robot_id) if is_point else robot_fleet.navigate_route(place, robot_id=robot_id)
        if not res.get("ok"):
            if robot_controller.blocked_reason:
                return f"{robot_controller.blocked_reason}: {place}"
            return str(res.get("error") or "navigation refused (goal in a no-go zone?)")
        return await self._await_arrival(robot_id, place, waypoints[-1]["location"][:2], route=not is_point)

    async def _await_arrival(self, robot_id: str, label: str, goal_xy, route: bool = False) -> str:
        """Wait for a started drive to end. -> "" when the robot stands within ARRIVE_TOL_M of goal_xy, else why not."""
        robot_fleet = get_robot_fleet()
        robot_controller = robot_fleet.get_robot(robot_id)
        deadline = time.monotonic() + TASK_TIMEOUT_S
        try:
            while robot_controller.is_busy():
                if time.monotonic() > deadline:
                    robot_fleet.stop(robot_id=robot_id)
                    return f"timeout on {label}"
                await asyncio.sleep(0.25)
        except asyncio.CancelledError:
            robot_fleet.stop(robot_id=robot_id)  # cancelled (run ended / superseded): don't leave the robot driving on
            raise
        if robot_controller.blocked_reason:  # waited max_wait_s for customers to clear, or no route exists even without them
            return f"{robot_controller.blocked_reason}: {label}"
        if route and robot_controller.route_aborted:  # an unreachable waypoint ends a route silently with the robot idle
            return f"{label} aborted: unreachable waypoint"
        x, y = goal_xy
        pos = robot_controller.get_status().get("position")
        if pos and math.hypot(pos[0] - x, pos[1] - y) > ARRIVE_TOL_M:
            return f"{label}: stopped {math.hypot(pos[0] - x, pos[1] - y):.1f} m short of its end"
        return ""

    async def _execute_cleanup(self, task: dict, robot_id: str) -> tuple[bool, str]:
        """Drive to a stand-off point in front of the incident (Kit knows where it is), work there CLEANUP_S, done.
        The backend clears the incident when it applies the completed task."""
        usd = self._get_usd_spawner()
        incident = usd._active_incidents.get(str(task.get("incident_id"))) if usd else None
        if not incident or "position" not in incident:
            return False, "incident_gone"
        robot_fleet = get_robot_fleet()
        robot_controller = robot_fleet.get_robot(robot_id)
        pos = robot_controller.get_status().get("position") or incident["position"]
        err = "navigation refused (goal in a no-go zone?)"
        for flip in (False, True):  # robot's side first, then the far side
            x, y, yaw = standoff_point(incident["position"][:2], pos[:2], STANDOFF_M.get(incident["incident_type"], 0.8), flip)
            if robot_fleet.navigate_to_coords(x, y, yaw, robot_id=robot_id).get("ok"):
                err = await self._await_arrival(robot_id, f"incident {task['incident_id']}", (x, y))
                break
        if err:
            return False, err
        await asyncio.sleep(CLEANUP_S)
        return True, ""

    async def _execute(self, task: dict, robot_id: str) -> tuple[bool, str]:
        kind = task["kind"]
        robot_controller = get_robot_fleet().get_robot(robot_id)  # None if the robot is not configured
        if robot_controller is None or not robot_controller._initialized:
            return False, f"robot {robot_id} not configured or not initialised (stage loaded?)"
        robot_controller.reset_wait()  # one customer-wait budget per task
        if kind == "INCIDENT_CLEANUP":
            return await self._execute_cleanup(task, robot_id)
        if kind in SERVICE_ROUTES:
            err = await self._drive(robot_id, SERVICE_ROUTES[kind])
            return not err, err
        if backend_robot(kind) != "warehouse":
            return False, f"unknown task kind {kind}"
        return await self._execute_warehouse(task, robot_id)

    async def _execute_warehouse(self, task: dict, robot_id: str) -> tuple[bool, str]:
        """One crate per trip (the robot carries one): pick up at its stop -> destination -> unload.
        DOCK_TO_WAREHOUSE: dock -> stop of a free slot of the SKU's section, the crate is set down in that slot.
        WAREHOUSE_TO_SHELF: stop holding the crate -> the SKU's restock route; a crate only partly used stays on the
        robot (see _leftover) and goes back to its slot with the rest once the shelf is synced. A leg without a visible
        crate (cooling has no slots, stack not built) still drives."""
        kind, sku, qty, storage = task["kind"], task.get("sku"), int(task.get("qty", 0)), task.get("storage", "normal")
        usd, putaway = self._get_usd_spawner(), kind == "DOCK_TO_WAREHOUSE"
        places = self._places(get_robot_fleet().get_robot(robot_id))
        trips = plan_pickups(usd._crates_of("dock" if putaway else storage, sku), qty) if usd and sku else []
        for path, take, units, stop in trips or [(None, 0, 0, storage)]:
            # ponytail: a putaway moves whole crates; a clamped last crate is corrected by the reconcile after completion
            err = await self._drive(robot_id, DOCK_POSITION if putaway else map_warehouse_stop_route(stop), optional=not putaway and path is None)
            if err:
                return False, err
            on_robot = usd._load_crate(path) if path and usd else None
            slot = usd._next_free_slot(storage) if putaway and usd else None
            dest = map_warehouse_stop_route(slot_stop(storage, slot) if slot else storage) if putaway else map_restock_route(sku, places)
            err = await self._drive(robot_id, dest, optional=putaway and slot is None)
            if err:
                return False, err
            if on_robot is None:
                continue
            if putaway and slot:
                usd._put_crate(on_robot, location=storage, pos=slot)
            elif putaway or take >= units:  # nowhere to show it / fully used up: the crate is gone
                if putaway:
                    carb.log_warn(f"[SimSync] no free crate slot in '{storage}' for {sku}: the crate is not shown")
                usd._remove_crate(on_robot)
            else:  # partly used: the crate stays on the robot; _run_locked drives it home after the shelf is synced
                self._leftover[int(task["task_id"])] = (on_robot, units - take, stop)
        return True, ""
