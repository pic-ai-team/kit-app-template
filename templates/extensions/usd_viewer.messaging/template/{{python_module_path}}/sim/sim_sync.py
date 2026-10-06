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
from ..robots.robot_controller import ROBOT_CONFIG_DATA, get_robot_controller
from .sim_plan import CARGO_KINDS, crate_sizes, diff_counts, route_for
from ..usd_spawner import _USD_BASE, _cfg, crate_packing, set_warehouse_capacity

HEARTBEAT_S = 10.0
MIN_HOLD_S = 0.4  # let the viewport show a visual batch before acking, so fast-forward doesn't flash past it
CUSTOMER_ROOT = "/World/Customers"
TASK_TIMEOUT_S = 900.0
_instance = None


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


def _robot_key(robot_id: str) -> str | None:
    """robot_config.json is keyed by prim name; match either that key or its robot_id field."""
    for key, cfg in ROBOT_CONFIG_DATA.items():
        if robot_id in (key, cfg.get("robot_id")):
            return key
    return None


class SimSync:
    """Tier 2: drives the Kit stage from the backend's simulation state.

    State it carries (all of it is per-run memory; the backend DB is the truth, we just keep
    the stage and these in step):

    _get_usd_spawner   -> the UsdSpawner, fetched by lambda because stage reloads replace it.
    _heartbeat         the heartbeat coroutine, started by start().
    _active_tasks      task_id -> asyncio.Future of the robot tasks currently executing.
                       Used twice: block reconcile while robots are busy (the completion re-syncs),
                       and cancel all of them on stop().
    _rack_cache        sku -> planogram rack data pulled from the backend, so _spawn_on_shelves
                       doesn't GET the layout on every restock. Caches only non-empty results
                       (a transient failure must not poison it). Cleared nowhere — dies with the instance.
    _phys_limit        sku -> max units that physically fit on the real shelves, learned from a
                       restock that came up short. Keeps reconcile from re-attempting the same
                       impossible restock every sync (and from the visual add/remove thrash).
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
        self._rack_cache: dict[str, list[dict]] = {}
        self._phys_limit: dict[str, int] = {}  # SKU -> most units that physically fit (learned from failed restocks)
        self.last_state: dict | None = None
        self._event_seq = 0
        self._gap_seen = False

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
        for f in self._active_tasks.values():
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

    async def sync_once(self, heartbeat: bool = False) -> None:
        """Pull the full state. Heartbeat mode only reconciles when we are out of step with the backend."""
        usd_spawner = self._get_usd_spawner()
        if usd_spawner is None:
            return
        status, state = await _call("GET", "/api/sim/state")
        if status != 200 or not state:  # backend unreachable: leave the stage untouched
            return
        if not state.get("active"):  # no active run: normal Kit behaviour (ItemInstances) resumes
            # last_state non-None == the beat where the run ended; if run_end never arrived (missed push,
            # backend restart), this is the only chance to hand the sim-era stage back to the inventory.
            if self.last_state is not None:
                usd_spawner._scan_stage_to_inventory()
            usd_spawner._sim_mode = False
            self.last_state = None
            self._clear_customers()
            self._event_seq = 0
            return
        usd_spawner._sim_mode = True
        self.last_state = state
        set_warehouse_capacity(state.get("warehouse_capacity"))  # sizes crates; Kit enforces nothing itself
        if heartbeat:
            behind = state.get("seq", 0) != self._event_seq
            if not behind or not self._gap_seen:  # tolerate one beat: a push may be in flight
                self._gap_seen = behind
                return
        self._gap_seen = False
        if self._active_tasks:  # robots are mid-task; the task completion re-syncs
            return
        await self.reconcile(state)
        self._event_seq = state.get("seq", 0)

    # --- pushed events ------------------------------------------------------
    async def apply_events(self, events: list[dict]) -> bool:
        """Apply one pushed batch in order, render, ack. False asks the backend to retry/resync."""
        usd_spawner = self._get_usd_spawner()
        if usd_spawner is None:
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
            usd_spawner._sim_mode = False
            usd_spawner._scan_stage_to_inventory()
            self._clear_customers()
            self._event_seq = 0
            self.last_state = None  # handoff done; the heartbeat's inactive branch must not rescan
            return False
        seq = event.get("seq")
        if seq is not None and seq != self._event_seq + 1:
            carb.log_warn(f"[SimSync] event gap (have {self._event_seq}, got {seq}): resyncing")
            await self.sync_once()
            if seq <= self._event_seq:  # the pull already contains this event
                return True
        try:
            if kind == "customer_spawn":
                self._customer_spawn(usd_spawner, event)
            elif kind == "customer_leave":
                self._customer_leave(event["id"])
            elif kind == "delivery":
                for units in crate_sizes(int(event["qty"]), crate_packing("dock")):
                    usd_spawner._spawn_crate("dock", event["sku"], units)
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

    def _customer_spawn(self, usd_spawner, event: dict) -> None:
        # items vanish in the same step the customer appears
        for sku, n in (event.get("bought") or {}).items():
            for _ in range(int(n)):
                usd_spawner._delete_usd(sku)
        pos = event.get("pos")
        if not pos:
            return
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
            xf.AddRotateZOp().Set(random.choice((0, 90, 180, 270)))
            return
        cap = UsdGeom.Capsule.Define(stage, path)  # fallback: no customer asset configured/found
        cap.CreateHeightAttr(1.1)
        cap.CreateRadiusAttr(0.25)
        cap.CreateDisplayColorAttr([Gf.Vec3f(0.2, 0.5, 0.9)])
        UsdGeom.Xformable(cap).AddTranslateOp().Set(Gf.Vec3d(pos[0], pos[1], 0.8))  # z-up; capsule rests on the floor

    def _customer_leave(self, cid) -> None:
        omni.usd.get_context().get_stage().RemovePrim(self._customer_path(cid))

    def _clear_customers(self) -> None:
        stage = omni.usd.get_context().get_stage()
        if stage and stage.GetPrimAtPath(CUSTOMER_ROOT):
            stage.RemovePrim(CUSTOMER_ROOT)

    # --- reconcile --------------------------------------------------------
    async def reconcile(self, state: dict) -> None:
        usd_spawner = self._get_usd_spawner()
        storage = state.get("storage", {})
        items = state.get("items", {})
        app = omni.kit.app.get_app()

        # 1. store shelf items (only SKUs the sim knows; other stage items are left alone)
        have = usd_spawner._count_store_items()
        want = {k: min(n, self._phys_limit.get(k, n)) for k, n in items.get("shelf", {}).items()}
        add, rem = diff_counts(want, {k: v for k, v in have.items() if k in storage})
        if add or rem:
            carb.log_info(f"[SimSync] reconcile shelf: add={dict(list(add.items())[:8])} remove={dict(list(rem.items())[:8])}")
        for sku, n in rem.items():
            for _ in range(n):
                usd_spawner._delete_usd(sku)
        for sku, n in add.items():
            got = await self._spawn_on_shelves(usd_spawner, sku, n)
            if got < n:  # physically can't hold more: stop asking, or every sync repeats the same restock
                self._phys_limit[sku] = have.get(sku, 0) + got
                carb.log_warn(f"[SimSync] only {got}/{n} {sku} fit on the physical shelves (limit {self._phys_limit[sku]})")
            await app.next_update_async()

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
            self._customer_spawn(usd_spawner, {"id": c["id"], "pos": c.get("pos"), "bought": {}})

        # 4. incidents (count only; positions are chosen by Kit and are purely visual)
        self._reconcile_incidents(usd_spawner, int(state.get("incidents", 0)))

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
    def _reconcile_incidents(usd_spawner, want: int) -> None:
        live = [i for i, v in usd_spawner._active_incidents.items() if v.get("incident_type") != "fire"]
        for iid in live[want:]:
            usd_spawner._on_incident_delete_request({"incident_id": iid})
        for n in range(max(0, want - len(live))):
            usd_spawner._on_incident_spawn_request({"incident_type": "spill" if n % 2 else "trash"})

    # --- robot tasks ------------------------------------------------------
    def submit(self, task: dict) -> None:
        tid = int(task["task_id"])
        self._active_tasks[tid] = asyncio.ensure_future(self._run_task(tid, task))

    async def _run_task(self, tid: int, task: dict) -> None:
        t0, ok, err = time.monotonic(), False, ""
        try:
            ok, err = await self._execute(task)
        except asyncio.CancelledError:
            raise
        except Exception as e:
            err = str(e)
            carb.log_error(f"[SimSync] task {tid} failed: {e}")
        duration = time.monotonic() - t0
        usd_spawner = self._get_usd_spawner()
        if usd_spawner is not None:
            usd_spawner._clear_robot_cargo()
        # retry the report briefly: the backend clock is frozen until it hears from us
        for _ in range(30):
            status, _ = await _call("POST", "/api/sim/event", {
                "type": "task_done" if ok else "task_blocked", "task_id": tid, "duration": duration, "error": err})
            if status == 200:
                break
            await asyncio.sleep(2)
        self._active_tasks.pop(tid, None)
        await asyncio.sleep(1.0)  # let the backend apply the completion, then pull the new state
        await self.sync_once()

    async def _execute(self, task: dict) -> tuple[bool, str]:
        kind, sku = task["kind"], task.get("sku")
        storage = task.get("storage", "normal")
        routed = route_for(kind, storage)
        if routed is None:
            return False, f"unknown task kind {kind}"
        robot_id, route = routed
        key = _robot_key(robot_id)
        if key is None:
            return False, f"robot {robot_id} not configured"
        fleet = get_robot_controller()
        ctrl = fleet.get_robot(key)
        if ctrl is None or not ctrl._initialized:
            return False, f"robot {key} not initialised (stage loaded?)"

        usd_spawner = self._get_usd_spawner()
        if kind in CARGO_KINDS and sku and usd_spawner is not None:  # visual: crates ride along on the robot
            src = "dock" if kind == "DOCK_TO_WAREHOUSE" else storage
            crates = usd_spawner._crate_index().get((src, sku), [])
            crates.sort(key=lambda pa: -usd_spawner._crate_z(pa[0]))  # load the stack top-first
            n_crates = -(-int(task.get("qty", 0)) // crate_packing(src))  # ceil, same packing as the stage crates
            for path, _ in crates[:n_crates]:
                usd_spawner._move_crate_to_robot(path)

        res = fleet.navigate_route(route, robot_id=key)
        if not res.get("ok"):
            return False, str(res.get("error", "navigation refused"))
        deadline = time.monotonic() + TASK_TIMEOUT_S
        while ctrl.is_busy():
            if time.monotonic() > deadline:
                fleet.stop(robot_id=key)
                return False, "timeout"
            await asyncio.sleep(0.25)
        return True, ""
