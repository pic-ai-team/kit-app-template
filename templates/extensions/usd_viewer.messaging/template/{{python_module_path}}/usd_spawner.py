"""
UsdSpawner — handles click-to-spawn USD assets from the browser chatbot.

Message flow:
  Browser sends  → "spawnUsdRequest"  { screen_x, screen_y, usd_path, prim_name }
  Kit replies    → "spawnUsdResponse" { result, prim_path, position, error }

Screen coordinates are normalized [0..1], origin at top-left of the viewport.
A camera frustum ray is cast and intersected with the Y=0 ground plane to
obtain the 3D world position where the asset will be placed.
"""

import json
import os
import random
import re
import time
import urllib.request

import carb
import carb.events
import omni.kit.app
import omni.kit.livestream.messaging as messaging
import omni.usd
from carb.eventdispatcher import get_eventdispatcher
from pxr import Gf, Sdf, Usd, UsdGeom

# _USD_BASE, crate_packing and set_warehouse_capacity are not used here: re-exported for sim/sim_sync.py
from .asset_config import (  # noqa: F401
    ASSET_LIBRARY,
    CARGO_MOUNT_PRIM,
    CARGO_MOUNT_TRANSLATE,
    CARGO_MOUNT_YAW,
    CRATE_ROOT,
    INCIDENT_ASSETS,
    WAREHOUSE_CRATE_ROTATIONS,
    WAREHOUSE_CRATE_SIZE,
    WAREHOUSE_CRATE_SLOTS,
    WAREHOUSE_CRATE_USD,
    _BRAND_GROUPS,
    _INCIDENT_SPAWN_ZONES,
    _INVENTORY_FILE,
    _KEY_TO_STEM,
    _STAGE_PRIMS_FILE,
    _USD_BASE,
    _STEM_TO_KEY,
    _cfg,
    _custom_data,
    _gap_cluster,
    _load_rotation_corrections,
    _load_scale_corrections,
    _resolve_prim_key,
    _round_slot_position,
    _save_rotation_corrections,
    _save_scale_corrections,
    _shelf_rowS_FILE,
    _warehouse_cargo,
    crate_packing,
    set_warehouse_capacity,
    slot_stop,
)
from .restock import RestockMixin
from .sim.shelf_stack import delete_key


def _translate_op(xformable):
    """The translate xform op of a UsdGeom.Xformable, None if it has none."""
    return next((o for o in xformable.GetOrderedXformOps() if o.GetOpType() == UsdGeom.XformOp.TypeTranslate), None)


class UsdSpawner(RestockMixin):
    """Listens for spawnUsdRequest messages and spawns USD assets on the stage."""

    def __init__(self):
        self._subscriptions = []
        self._spawn_counter: dict[str, int] = {}
        # Tracks prim paths created per asset key so we can delete them later.
        self._spawned_prims: dict[str, list] = {}
        # rack_id -> (width_dir, depth_dir), cached by _restock_product so deletes can order items front -> back.
        self._rack_dirs: dict[str, tuple] = {}
        # Persistent per-asset Euler rotation corrections (loaded from JSON).
        self._rotation_corrections: dict = _load_rotation_corrections()
        # Persistent per-asset scale corrections (loaded from JSON).
        self._scale_corrections: dict = _load_scale_corrections()

        # Tracking active incidents to be able to delete them incident_id -> prim_path
        self._active_incidents: dict = {}

        # True while a backend simulation run is active (set by SimSync): Kit is then a pure consumer of
        # SimulationItem state and must not write ItemInstances (reserved for normal Kit usage).
        self._sim_mode: bool = False

        # False until the backend's initial rack population finished (POST /store/populate-complete). Until then the
        # shelves are half-filled, so SimSync must not reconcile against them.
        self._store_populated: bool = False

        # Register outgoing events
        for evt in ("spawnUsdResponse", "deleteUsdResponse", "replaceUsdResponse", "replaceAllUsdResponse",
                    "detectShelfRowsResponse", "replaceRowResponse",
                    "incidentSpawnResponse", "incidentDeleteAllResponse", "incidentDeleteResponse"):
            messaging.register_event_type_to_send(evt)
            omni.kit.app.register_event_alias(
                carb.events.type_from_string(evt), evt
            )

        # Subscribe to the browser's requests (spawn, delete, replace, adjust panels, shelf rows, incidents)
        for evt, handler in (
            ("spawnUsdRequest", self._on_spawn_request),
            ("deleteUsdRequest", self._on_delete_request),
            ("replaceUsdRequest", self._on_replace_request),
            ("replaceAllUsdRequest", self._on_replace_all_request),  # batch: source_paths + target asset
            ("adjustAssetRotation", self._on_adjust_asset_rotation),
            ("adjustAssetScale", self._on_adjust_asset_scale),
            ("detectShelfRowsRequest", self._on_detect_shelf_rows),
            ("replaceRowRequest", self._on_replace_row_request),  # chatbot: replace a specific global row
            ("incidentSpawnRequest", self._on_incident_spawn_request),
            ("incidentDeleteAllRequest", self._on_incident_delete_all_request),
            ("incidentDeleteRequest", self._on_incident_delete_request),
        ):
            omni.kit.app.register_event_alias(carb.events.type_from_string(evt), evt)
            self._subscriptions.append(
                get_eventdispatcher().observe_event(observer_name=f"UsdSpawner:{evt}", event_name=evt, on_event=handler)
            )

        # Deferred stage scan — populate stage_prims.json once the stage loads
        self._scan_pending = True
        self._update_sub = (
            omni.kit.app.get_app()
            .get_update_event_stream()
            .create_subscription_to_pop(
                self._on_update,
                name="UsdSpawner:deferred_stage_scan",
                order=0,
            )
        )

        carb.log_info("[UsdSpawner] Ready. Asset library has "
                      f"{len(ASSET_LIBRARY)} entries.")

    # ------------------------------------------------------------------
    # Deferred stage scan
    # ------------------------------------------------------------------

    def _on_update(self, event) -> None:
        """Runs every frame until the stage is loaded, then requests store rack population"""
        if not self._scan_pending:
            return
        stage = omni.usd.get_context().get_stage()
        if not stage:
            return
        world = stage.GetPrimAtPath("/World")
        if not world:
            return
        if not list(world.GetChildren()):
            return
        # Stage is loaded and has content - Initialize rack item population
        self._send_to_backend("/api/store-layout/populate-racks", "GET")

        self._scan_pending = False
        self._update_sub = None  # release subscription



    def _scan_stage_to_inventory(self) -> None:
        """
        Scan every /World/* prim on the current stage and write stage_prims.json
        with full metadata: asset_key, asset_name, usd_path, position, prim_name.

        This is the authoritative source for "what is on the shelf" — it covers
        items that were pre-placed in the USD file, not just chatbot-spawned ones.
        """
        if self._sim_mode:  # a sim run owns the inventory (SimulationItem); don't overwrite ItemInstances
            return
        stage = omni.usd.get_context().get_stage()
        if not stage:
            return
        world = stage.GetPrimAtPath("/World")
        if not world:
            return

        inventory: dict = {}
        xf_cache = UsdGeom.XformCache(Usd.TimeCode.Default())

        def _scan_prim(prim, depth: int) -> None:
            """Recursively scan prims; record known assets, recurse into groups."""
            if depth > 4:
                return
            prim_name = prim.GetName()
            prim_path = str(prim.GetPath())

            # Ignore template/source prims that should not count as live inventory.
            # Prototypes are the main instances for each asset that are referenced by all other copies;
            # they can never be deleted and are invisible in the scene.
            if prim_path == "/World/Prototypes" or prim_path.startswith("/World/Prototypes/"):
                return

            # Robot prims are not inventory.
            if prim_path.startswith("/World/Robots"):
                return

            # 1. Check if prim has asset_key (added in _spawn_usd / _spawn_crate)
            asset_key = prim.GetCustomDataByKey("asset_key")

            # Crates carry a crate tag + a location tag: "dock" | "normal" | "cooling" | "robot".
            # Map to the backend vocabulary (store | warehouse | dock); "robot" cargo is transient
            # and gets no inventory row (the crate is removed when it unloads to the store).
            is_crate = str(_custom_data(prim, "crate")) == "true"
            raw_location = str(_custom_data(prim, "location")) or ("store" if not is_crate else "dock")
            if is_crate and raw_location == "robot":
                return
            location = "dock" if raw_location == "dock" else ("warehouse" if raw_location in ("normal", "cooling") else "store")

            if not asset_key:
            # Fallback: Resolve asset_key from prim name (strip trailing _N suffix first)
                base = re.sub(r"_\d+$", "", prim_name)
                asset_key = (
                    _STEM_TO_KEY.get(prim_name)
                    or _STEM_TO_KEY.get(base)
                    or _STEM_TO_KEY.get(prim_name.replace("-", "_"))
                    or _STEM_TO_KEY.get(base.replace("-", "_"))
                    or ""
                )

            if asset_key:
                # Known product — record with position and shelf group
                position = [0.0, 0.0, 0.0]
                rack_id = None
                shelf_row = None

                rack_id = prim.GetCustomDataByKey("rack_id")
                shelf_row = prim.GetCustomDataByKey("shelf_row")

                try:
                    xform_api = UsdGeom.Xformable(prim)
                    translate_op = _translate_op(xform_api)
                    if translate_op:
                        val = translate_op.Get(Usd.TimeCode.Default())
                        position = [round(val[0], 3), round(val[1], 3), round(val[2], 3)]
                    else:
                        world_xf = xf_cache.GetLocalToWorldTransform(prim)
                        trans = world_xf.ExtractTranslation()
                        position = [round(trans[0], 3), round(trans[1], 3), round(trans[2], 3)]
                except Exception as exc:
                    carb.log_warn(f"[UsdSpawner] Stage scan: pos read failed for {prim_path}: {exc}")

                # Crates carry an explicit unit_count (items inside this crate). For regular
                # items, count visual units: some models pack multiple cans into one prim
                # where each can is a separate Mesh_N child under a Geometry scope.
                # e.g. Pringles_Lobster has Geometry/Mesh, Mesh_01 … Mesh_07 = 8 cans.
                crate_unit_count = prim.GetCustomDataByKey("unit_count")
                if is_crate and crate_unit_count:
                    unit_count = int(crate_unit_count)
                else:
                    unit_count = 1
                    try:
                        search_root = prim
                        ref_child = prim.GetChild("Ref")
                        if ref_child and ref_child.IsInstance():
                            proto = ref_child.GetPrototype()
                            if proto:
                                search_root = proto

                        def _find_geometry_and_count(node):
                            nonlocal unit_count
                            for ch in node.GetChildren():
                                if ch.GetName().lower() == "geometry":
                                    mesh_children = [m for m in ch.GetChildren() if m.GetName().startswith("Mesh")]
                                    if len(mesh_children) > 1:
                                        unit_count = len(mesh_children)
                                    return True
                                if _find_geometry_and_count(ch):
                                    return True
                            return False

                        _find_geometry_and_count(search_root)
                    except Exception:
                        pass


                inventory[prim_path] = {
                    "asset_key":   asset_key,
                    "asset_name":  asset_key.replace("_", " ").title(),
                    "usd_path":    ASSET_LIBRARY.get(asset_key, ""),
                    "position":    position,
                    "prim_name":   prim_name,
                    "rack_id":     rack_id,
                    "shelf_row":   shelf_row,
                    "unit_count":  unit_count,
                    "location":    location,
                    "source":      "stage_scan",
                }
            else:
                # Not a known product — recurse into child prims.
                for child in prim.GetChildren():
                    _scan_prim(child, depth + 1)

        for child in world.GetChildren():
            _scan_prim(child, 1)

        try:
            os.makedirs(os.path.dirname(_STAGE_PRIMS_FILE), exist_ok=True)
            with open(_STAGE_PRIMS_FILE, "w") as f:
                json.dump(inventory, f, indent=2)
            known = sum(1 for v in inventory.values() if v.get("asset_key"))
            total_units = sum(v.get("unit_count", 1) for v in inventory.values() if v.get("asset_key"))
            carb.log_info(
                f"[UsdSpawner] Stage scan complete: {len(inventory)} prims → "
                f"stage_prims.json  ({known} known assets, {total_units} visual units)"
            )
        except Exception as exc:
            carb.log_warn(f"[UsdSpawner] Could not write stage_prims.json: {exc}")

        # Push the full inventory (with unit_count) directly to the agent backend.
        self._send_to_backend("/api/inventory", "PUT", {"inventory": inventory})

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _detect_up_axis(self) -> str:
        """Return 'Y' or 'Z' from stage upAxis metadata (defaults to 'Y')."""
        try:
            stage = omni.usd.get_context().get_stage()
            if stage:
                up = stage.GetMetadata("upAxis")
                if up:
                    return str(up).upper()
        except Exception:
            pass
        return "Y"

    def _get_floor_level(self, up_axis: str) -> float:
        """Return the floor coordinate along the up axis."""
        config_key = "floor_z" if up_axis == "Z" else "floor_y"
        if config_key in _cfg:
            return float(_cfg[config_key])
        try:
            stage = omni.usd.get_context().get_stage()
            if stage:
                floor_prim = stage.GetPrimAtPath("/World/Floor")
                if floor_prim:
                    translate_op = _translate_op(UsdGeom.Xformable(floor_prim))
                    if translate_op:
                        val = translate_op.Get()
                        return float(val[2]) if up_axis == "Z" else float(val[1])
        except Exception:
            pass
        return 0.0

    def _compute_world_position(
        self, screen_x: float, screen_y: float
    ) -> "Gf.Vec3d | None":
        """
        Convert normalised screen coords → world-space position on the floor plane.

        screen_x, screen_y ∈ [0, 1], (0,0) = top-left corner of the viewport.
        Detects stage up-axis (Y-up or Z-up) and intersects the camera ray with
        the correct horizontal plane.  Returns None when computation fails.
        """
        try:
            from omni.kit.viewport.utility import get_active_viewport

            viewport = get_active_viewport()
            if viewport is None:
                carb.log_error("[UsdSpawner] No active viewport")
                return None

            stage = omni.usd.get_context().get_stage()
            camera_prim = stage.GetPrimAtPath(viewport.camera_path)
            if not camera_prim:
                carb.log_error(f"[UsdSpawner] Camera prim not found: {viewport.camera_path}")
                return None

            frustum   = UsdGeom.Camera(camera_prim).GetCamera(Usd.TimeCode.Default()).frustum
            ndc_x     = 2.0 * screen_x - 1.0
            ndc_y     = 1.0 - 2.0 * screen_y
            ray       = frustum.ComputePickRay(Gf.Vec2d(ndc_x, ndc_y))
            origin    = ray.startPoint
            direction = ray.direction

            up_axis     = self._detect_up_axis()
            floor_level = self._get_floor_level(up_axis)

            if up_axis == "Z":
                # Intersect with horizontal Z = floor_level plane
                if abs(direction[2]) < 1e-6:
                    carb.log_warn("[UsdSpawner] Ray parallel to Z-floor, using fallback distance")
                    t = 1500.0
                    hit = origin + t * direction
                    return Gf.Vec3d(hit[0], hit[1], floor_level)
                t = (floor_level - origin[2]) / direction[2]
                if t < 0:
                    t = abs(t)
                hit = origin + t * direction
                return Gf.Vec3d(hit[0], hit[1], floor_level)
            else:
                # Y-up: intersect with horizontal Y = floor_level plane
                if abs(direction[1]) < 1e-6:
                    carb.log_warn("[UsdSpawner] Ray parallel to Y-floor, using fallback distance")
                    t = 1500.0
                    hit = origin + t * direction
                    return Gf.Vec3d(hit[0], floor_level, hit[2])
                t = (floor_level - origin[1]) / direction[1]
                if t < 0:
                    t = abs(t)
                hit = origin + t * direction
                return Gf.Vec3d(hit[0], floor_level, hit[2])

        except Exception as exc:
            carb.log_error(f"[UsdSpawner] Ray computation error: {exc}")
            return None

    def _make_unique_prim_path(self, prim_name: str) -> str:
        """Return a unique /World/<name> path, appending _N when needed.
        Checks the live stage so paths stay unique across extension reloads."""
        stage = omni.usd.get_context().get_stage()
        safe = re.sub(r"[^A-Za-z0-9_]", "_", prim_name).strip("_") or "Asset"
        while True:
            count = self._spawn_counter.get(safe, 0) + 1
            self._spawn_counter[safe] = count
            suffix = f"_{count}" if count > 1 else ""
            prim_path = f"/World/{safe}{suffix}"
            if not stage.GetPrimAtPath(prim_path):
                return prim_path

    def _spawn_usd(
        self, usd_path: str, asset_key: str, position: "Gf.Vec3d",
        rotation: "Gf.Rotation" = None,
        snap_y_to: float = None,
        rack_id: str = None,
        shelf_row: int = None,
        skip_inventory_update: bool = False
    ) -> str:
        """
        Reference `usd_path` into the current stage at `position`.
        Returns the stage prim path of the spawned asset.

        The reference is placed on a child prim so that our translate op
        on the outer Xform does not conflict with whatever xformOps the
        referenced USD defines on its default prim.

        Optional `rotation` (Gf.Rotation) preserves the world-space orientation
        of the original prim when performing a replace operation.

        Optional `snap_y_to` (float): when provided, the new item's world-space
        bottom (bbox y_min) is shifted to land exactly at this Y level.  Used
        during replace so the replacement sits at the same shelf height as the
        original item regardless of pivot offsets.  When omitted the existing
        floor-snap-to-Y=0 logic runs instead.

        Optional `skip_inventory_update` is only used for the initial store population since whole stage will be
        scanned and sent to inventory anyway
        """
        stage = omni.usd.get_context().get_stage()

        # Ensure /World Xform exists
        if not stage.GetPrimAtPath("/World"):
            UsdGeom.Xform.Define(stage, "/World")

        prim_path = self._make_unique_prim_path(asset_key)

        # Outer Xform — owns the world-space translation (and rotation when replacing).
        xform = UsdGeom.Xform.Define(stage, prim_path)

        # Tag prim with its prim name (asset_key) for later lookup
        xform.GetPrim().SetCustomDataByKey("asset_key", asset_key)

        if rack_id:
            xform.GetPrim().SetCustomDataByKey("rack_id", rack_id)
        if shelf_row and isinstance(shelf_row, int):
            xform.GetPrim().SetCustomDataByKey("shelf_row", shelf_row)

        # Safely get or add the translate op (avoids duplicate-op crash on reload)
        translate_op = _translate_op(xform)
        if translate_op is None:
            translate_op = xform.AddTranslateOp()
        translate_op.Set(position)

        # Compose any inherited world rotation with a per-asset correction rotation.
        # Some assets are authored with a non-standard up-axis and need a fixed
        # correction so they appear upright when spawned.
        #
        # Source: JSON file (self._rotation_corrections)
        effective_rotation = rotation  # may be None

        if asset_key in self._rotation_corrections:
            # JSON-saved absolute Euler correction (set via browser rotation panel).
            # Applied as absolute orientation — overrides world rotation for this asset.
            rc = self._rotation_corrections[asset_key]
            ex = float(rc.get("euler_x", 0))
            ey = float(rc.get("euler_y", 0))
            ez = float(rc.get("euler_z", 0))
            rot_z = Gf.Rotation(Gf.Vec3d(0, 0, 1), ez)
            rot_y = Gf.Rotation(Gf.Vec3d(0, 1, 0), ey)
            rot_x = Gf.Rotation(Gf.Vec3d(1, 0, 0), ex)
            effective_rotation = rot_x * rot_y * rot_z
            #carb.log_warn(
            #    f"[UsdSpawner] Spawn: using saved rotation correction"
            #    f" X={ex}° Y={ey}° Z={ez}° for '{asset_key}'"
            #)

        # Apply effective rotation (inherited + correction) if any.
        if effective_rotation is not None:
            try:
                quat_raw = effective_rotation.GetQuaternion()
                q = Gf.Quatd(quat_raw.GetReal(), Gf.Vec3d(quat_raw.GetImaginary()))
                orient_op = xform.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
                orient_op.Set(q)
            except Exception as rot_err:
                carb.log_warn(f"[UsdSpawner] Spawn: could not apply rotation: {rot_err}")

        # Apply saved scale correction on the outer Xform (scale is innermost, applied first).
        # Multiplies with the /Ref child's 100x unit-conversion scale.
        if asset_key in self._scale_corrections:
            sc = self._scale_corrections[asset_key]
            sx = float(sc.get("scale_x", 1.0))
            sy = float(sc.get("scale_y", 1.0))
            sz = float(sc.get("scale_z", 1.0))
            if sx != 1.0 or sy != 1.0 or sz != 1.0:
                try:
                    scale_op = xform.AddScaleOp(UsdGeom.XformOp.PrecisionFloat)
                    scale_op.Set(Gf.Vec3f(sx, sy, sz))
                    #carb.log_warn(
                    #    f"[UsdSpawner] Spawn: applied scale correction"
                    #    f" ({sx},{sy},{sz}) for '{asset_key}'"
                    #)
                except Exception as sc_err:
                    carb.log_warn(f"[UsdSpawner] Spawn: could not apply scale: {sc_err}")

        # Child prim holds the reference; its internal xformOps are unaffected.
        ref_path = prim_path + "/Ref"
        ref_xform = UsdGeom.Xform.Define(stage, ref_path)
        ref_prim = ref_xform.GetPrim()

        ref_prim.GetReferences().AddReference(usd_path)

        # Tell USD to implicitly instance this.
        # If this is the first Pringles can, USD creates the hidden prototype.
        # If this is the 100th can, USD automatically links it to the existing hidden prototype.
        ref_prim.SetInstanceable(True)

        # Floor-snap: raise prim so its bounding box bottom touches the floor plane.
        # Works for both Y-up (up_idx=1) and Z-up (up_idx=2) stages.
        #
        #   snap_y_to is set  → replace mode: snap bottom to original item's bottom level
        #   snap_y_to is None → fresh spawn:  snap bottom to floor only if below ground
        up_axis     = self._detect_up_axis()
        floor_level = self._get_floor_level(up_axis)
        up_idx      = 2 if up_axis == "Z" else 1
        try:
            bbox_cache = UsdGeom.BBoxCache(
                Usd.TimeCode.Default(),
                includedPurposes=[UsdGeom.Tokens.default_],
                useExtentsHint=False,
            )
            bbox = bbox_cache.ComputeWorldBound(xform.GetPrim())
            rng  = bbox.GetRange()
            if not rng.IsEmpty():
                v_min = rng.GetMin()[up_idx]
                if snap_y_to is not None:
                    cur = list(translate_op.Get(Usd.TimeCode.Default()))
                    old_v = cur[up_idx]
                    cur[up_idx] += snap_y_to - v_min
                    translate_op.Set(Gf.Vec3d(*cur))
                    #carb.log_warn(
                    #    f"[UsdSpawner] Shelf-snap (axis={up_idx}): bbox_min={v_min:.2f}  "
                    #    f"snap_to={snap_y_to:.2f}  translate {old_v:.2f} → {cur[up_idx]:.2f}"
                    #)
                elif v_min < floor_level - 0.5:
                    cur = list(translate_op.Get(Usd.TimeCode.Default()))
                    old_v = cur[up_idx]
                    cur[up_idx] += floor_level - v_min
                    translate_op.Set(Gf.Vec3d(*cur))
                    #carb.log_warn(
                    #    f"[UsdSpawner] Floor-snap (axis={up_idx}): v_min={v_min:.1f}  "
                    #    f"floor={floor_level:.1f}  translate {old_v:.2f} → {cur[up_idx]:.2f}"
                    #)

                # Horizontal centering: compensate for assets whose USDZ origin is at
                # a geometry edge rather than the visual center. No-op for primary assets
                # whose origins are already centered (delta ≈ 0).
                h_axes = [i for i in (0, 1, 2) if i != up_idx]
                cur = list(translate_op.Get(Usd.TimeCode.Default()))
                h_adjusted = False
                for h in h_axes:
                    bbox_center_h = (rng.GetMin()[h] + rng.GetMax()[h]) / 2
                    delta = bbox_center_h - cur[h]
                    if abs(delta) > 0.5:
                        cur[h] -= delta
                        h_adjusted = True
                if h_adjusted:
                    translate_op.Set(Gf.Vec3d(*cur))
                    #carb.log_warn(
                    #    f"[UsdSpawner] Spawn: horizontal bbox-center correction applied for '{asset_key}'"
                    #)
        except Exception as snap_err:
            carb.log_warn(f"[UsdSpawner] Floor-snap failed (asset may be partially underground): {snap_err}")

        # Apply per-asset translation offset (saved via browser rotation panel).
        if asset_key in self._rotation_corrections:
            rc = self._rotation_corrections[asset_key]
            ox = float(rc.get("offset_x", 0))
            oy = float(rc.get("offset_y", 0))
            oz = float(rc.get("offset_z", 0))
            if ox or oy or oz:
                cur = translate_op.Get(Usd.TimeCode.Default())
                translate_op.Set(Gf.Vec3d(cur[0] + ox, cur[1] + oy, cur[2] + oz))
                #carb.log_warn(
                #    f"[UsdSpawner] Spawn: applied translation offset"
                #    f" ({ox},{oy},{oz}) cm to '{prim_path}'"
                #)

        #carb.log_info(
        #    f"[UsdSpawner] Spawned '{usd_path}' → '{prim_path}'  pos={position}"
        #)

        if not skip_inventory_update:
            # Record for later deletion (in-memory + persistent inventory)
            self._spawned_prims.setdefault(asset_key, []).append(prim_path)
            self._inventory_add(prim_path, asset_key, usd_path, position, rack_id=rack_id, shelf_row=shelf_row)

        # Warn when the reference resolved to nothing (the file may not be accessible)
        try:
            ref = ref_xform.GetPrim()
            if ref.IsInstance():  # instances hide their children: look at the prototype
                proto = ref.GetPrototype()
                ref_children = list(proto.GetChildren()) if proto else []
            else:
                ref_children = list(ref.GetChildren())
            if not ref_children:
                carb.log_error(f"[UsdSpawner] Reference has NO children — the file may not be accessible at: {usd_path}")
        except Exception as dbg_err:
            carb.log_error(f"[UsdSpawner] reference check failed: {dbg_err}")

        return prim_path

    def _reply(self, payload: dict) -> None:
        get_eventdispatcher().dispatch_event("spawnUsdResponse", payload=payload)

    def _reply_delete(self, payload: dict) -> None:
        get_eventdispatcher().dispatch_event("deleteUsdResponse", payload=payload)

    def _reply_replace(self, payload: dict) -> None:
        get_eventdispatcher().dispatch_event("replaceUsdResponse", payload=payload)


    def _get_prim_asset_key(self, prim: Usd.Prim) -> str:
        """Wrapper around the global resolve function to extract an asset key."""
        return _resolve_prim_key(prim.GetName()) or ""

    def _translate_prim(self, prim: Usd.Prim, pos: tuple[float, float, float]) -> None:
        """
        Updates the world translation (position) of a USD prim
        and safely syncs the new coordinates to the persistent JSON inventory.
        """
        xform = UsdGeom.Xformable(prim)
        translate_op = _translate_op(xform)

        if translate_op is None:
            translate_op = xform.AddTranslateOp()

        translate_op.Set(Gf.Vec3d(*pos))

        # Synchronize location state with the inventory tracking file
        prim_path = str(prim.GetPath())
        inv = self._load_inventory()

        if prim_path in inv:
            inv[prim_path]["position"] = [round(pos[0], 3), round(pos[1], 3), round(pos[2], 3)]
            self._save_inventory(inv)


    # ------------------------------------------------------------------
    # Warehouse crate flow (loading dock -> section shelves -> robot -> store shelves)
    #
    # A crate is a programmatic UsdGeom.Cube prim that lives under CRATE_ROOT with a
    # STABLE path for its whole lifetime. Its position + `location` custom data
    # ("dock" | "normal" | "cooling" | "robot") describe where it physically is. Moving it
    # (pickup / dropoff / load) only changes the translate op + the location tag, and the
    # backend row (keyed by prim path) is upserted via _inventory_add, so no DB row churn.
    # The backend tracks *items*, not crates — each crate prim represents unit_count items of
    # one asset_key. The stage scan (_scan_stage_to_inventory) reads these tags back so the
    # backend's item twin stays in sync.
    # ------------------------------------------------------------------

    def _ensure_warehouse_group(self) -> None:
        stage = omni.usd.get_context().get_stage()
        if not stage.GetPrimAtPath(CRATE_ROOT):
            UsdGeom.Xform.Define(stage, CRATE_ROOT)

    def _crate_prims(self, location: str = None) -> list:
        """All live crate prims under CRATE_ROOT (or riding on the robot's cargo mount), optionally filtered by location tag."""
        stage = omni.usd.get_context().get_stage()
        crates = []
        for parent in (stage.GetPrimAtPath(CRATE_ROOT), stage.GetPrimAtPath(CARGO_MOUNT_PRIM)):
            for c in parent.GetChildren() if parent else []:
                if str(_custom_data(c, "crate")) != "true":
                    continue
                if location is not None and str(_custom_data(c, "location")) != location:
                    continue
                crates.append(c)
        return crates

    def _occupied_positions(self, location: str) -> set:
        """Set of (x,y,z) currently taken by crates in the given location tag."""
        occupied = set()
        for c in self._crate_prims(location):
            try:
                op = _translate_op(UsdGeom.Xformable(c))
                if op:
                    occupied.add(_round_slot_position(op.Get(Usd.TimeCode.Default())))
            except Exception:
                pass
        return occupied

    def _next_free_slot(self, location: str) -> list | None:
        """First free slot of a location, or None when that area is full."""
        occupied = self._occupied_positions(location)
        for s in WAREHOUSE_CRATE_SLOTS.get(location, []):
            if _round_slot_position(s) not in occupied:
                return s
        return None

    def _make_crate_prim(self, asset_key: str, unit_count: int, location: str, pos: list,
                         parent: str = CRATE_ROOT, yaw: float | None = None) -> str:
        """Define a crate at `pos` (local to `parent`) tagged with asset/unit_count/location. Returns prim path.

        Spawns `warehouse_crate_usd_file` (resolved under usd_base) as an instanced reference —
        same pattern as _spawn_usd: outer Xform owns the translate, a /Ref child holds the
        reference so its xformOps can't conflict. Falls back to a plain cube when the file is
        missing, so a bad config never blocks a run."""
        stage = omni.usd.get_context().get_stage()
        self._ensure_warehouse_group()
        prim_name = f"Crate_{asset_key}_{int(time.time() * 1000)}"
        prim_path = f"{parent}/{prim_name}"
        # Guarantee uniqueness if a burst spawn happened within the same millisecond.
        counter = 1
        while stage.GetPrimAtPath(prim_path):
            prim_path = f"{parent}/{prim_name}_{counter}"
            counter += 1
        if WAREHOUSE_CRATE_USD and os.path.isfile(WAREHOUSE_CRATE_USD):
            carb.log_warn("Spawning USD Crate")
            UsdGeom.Xform.Define(stage, prim_path)
            ref_xform = UsdGeom.Xform.Define(stage, prim_path + "/Ref")
            ref_xform.GetPrim().GetReferences().AddReference(WAREHOUSE_CRATE_USD)
            ref_xform.GetPrim().SetInstanceable(True)
            cube_scale = False
        else:
            carb.log_warn("Spawning DUMMY Crate")
            cube = UsdGeom.Cube.Define(stage, prim_path)
            cube.CreateSizeAttr(1.0)  # unit cube; the scale op at the end sets the actual box dims
            cube.CreateDisplayColorAttr([Gf.Vec3f(0.6, 0.45, 0.25)])  # cardboard brown
            cube_scale = True
        prim = stage.GetPrimAtPath(prim_path)
        prim.SetCustomDataByKey("asset_key", asset_key)
        prim.SetCustomDataByKey("unit_count", unit_count)
        prim.SetCustomDataByKey("location", location)
        prim.SetCustomDataByKey("crate", "true")
        xform = UsdGeom.Xformable(prim)
        op = _translate_op(xform)
        if op is None:
            op = xform.AddTranslateOp()
        op.Set(Gf.Vec3d(pos[0], pos[1], pos[2]))
        # Op order must stay T * R * S: scale the cube in local space first, then yaw it, then move.
        # (T * S * R would shear the box: the scale would run along rotated axes.)
        # Per-location yaw about the stage's up (z) axis, e.g. dock crates sit sideways to the racks.
        yaw = float(WAREHOUSE_CRATE_ROTATIONS.get(location, 0.0)) if yaw is None else float(yaw)
        if yaw:
            quat = Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw).GetQuaternion()
            UsdGeom.Xformable(prim).AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(
                Gf.Quatd(quat.GetReal(), Gf.Vec3d(quat.GetImaginary())))  # PrecisionDouble, same as _spawn_usd (float ops reject Gf values here)
        if cube_scale:
            UsdGeom.Xformable(prim).AddScaleOp().Set(Gf.Vec3f(*WAREHOUSE_CRATE_SIZE))
        return prim_path

    def _load_crate(self, crate_prim_path: str) -> str | None:
        """Pick a dock/section crate up onto the robot's cargo mount: it is re-created there (location "robot") so it
        rides with the robot, and its slot is remembered for _put_crate. -> its path on the robot, None if the crate
        or the mount prim is missing (the task still drives; only the visual is skipped)."""
        stage = omni.usd.get_context().get_stage()
        crate = stage.GetPrimAtPath(crate_prim_path)
        mount = stage.GetPrimAtPath(CARGO_MOUNT_PRIM)
        if not crate or not crate.IsValid() or str(_custom_data(crate, "crate")) != "true":
            carb.log_warn(f"[UsdSpawner] Pickup: crate not found: {crate_prim_path}")
            return None
        if not mount or not mount.IsValid():
            carb.log_warn(f"[UsdSpawner] Pickup: cargo mount prim not found: {CARGO_MOUNT_PRIM}")
            return None
        cargo = {
            "asset_key": str(_custom_data(crate, "asset_key")),
            "units": int(crate.GetCustomDataByKey("unit_count") or 1),
            "location": str(_custom_data(crate, "location")),
            "pos": self._crate_pos(crate_prim_path) or [0.0, 0.0, 0.0],
        }
        stage.RemovePrim(crate_prim_path)
        # Crates stacked above the removed one would keep floating: drop them onto the column's real slot
        # positions (bottom-up), not onto a spacing-preserved offset — an off-slot z breaks slot_stop()
        # (falls back to the bare location name, e.g. 'normal', which has no nav point -> task blocked).
        col = []
        for c in self._crate_prims(cargo["location"]):
            p = self._crate_pos(str(c.GetPath()))
            if p and abs(p[0] - cargo["pos"][0]) < 0.01 and abs(p[1] - cargo["pos"][1]) < 0.01:
                col.append((p[2], c))
        slots = sorted(s[2] for s in WAREHOUSE_CRATE_SLOTS.get(cargo["location"], [])
                       if abs(s[0] - cargo["pos"][0]) < 0.01 and abs(s[1] - cargo["pos"][1]) < 0.01)
        if col and slots:
            for (z, c), z_slot in zip(sorted(col), slots):
                op = _translate_op(UsdGeom.Xformable(c))
                if op:
                    op.Set(Gf.Vec3d(cargo["pos"][0], cargo["pos"][1], z_slot))
        path = self._make_crate_prim(cargo["asset_key"], cargo["units"], "robot", CARGO_MOUNT_TRANSLATE,
                                     parent=CARGO_MOUNT_PRIM, yaw=CARGO_MOUNT_YAW)
        _warehouse_cargo[path] = cargo
        return path

    def _put_crate(self, path: str, units: int | None = None, location: str | None = None, pos: list | None = None) -> bool:
        """Take a carried crate off the robot and re-create it in a slot: by default the one it came from, with its
        units unchanged. If that slot got taken meanwhile it goes to the next free slot of the location.
        No-op (False) for a crate that is not on the robot, so a rollback can call it blindly."""
        cargo = _warehouse_cargo.pop(path, None)
        omni.usd.get_context().get_stage().RemovePrim(path)
        if cargo is None:
            return False
        location = location or cargo["location"]
        pos = pos or cargo["pos"]
        if _round_slot_position(pos) in self._occupied_positions(location):
            pos = self._next_free_slot(location)
        if pos is None:
            carb.log_warn(f"[UsdSpawner] No free crate slot at '{location}' to put {cargo['asset_key']} down")
            return False
        self._make_crate_prim(cargo["asset_key"], cargo["units"] if units is None else units, location, pos)
        return True

    def _return_all_cargo(self) -> int:
        """Rollback: every crate still on the robot goes back to the slot it came from. Returns how many."""
        return sum(self._put_crate(p) for p in list(_warehouse_cargo))

    def _crate_pos(self, prim_path: str) -> list | None:
        """Local translate of a crate prim, None if unreadable."""
        prim = omni.usd.get_context().get_stage().GetPrimAtPath(prim_path)
        if not prim or not prim.IsValid():
            return None
        try:
            op = _translate_op(UsdGeom.Xformable(prim))
            return [float(v) for v in op.Get(Usd.TimeCode.Default())] if op else None
        except Exception:
            return None

    def _crates_of(self, location: str, asset_key: str) -> list:
        """[(prim_path, units, stop, z)] of one SKU's crates at `location` (not those riding the robot)."""
        out = []
        for c in self._crate_prims(location):
            if str(_custom_data(c, "asset_key")) != asset_key:
                continue
            path = str(c.GetPath())
            pos = self._crate_pos(path) or [0.0, 0.0, 0.0]
            out.append((path, int(c.GetCustomDataByKey("unit_count") or 1), slot_stop(location, pos), pos[2]))
        return out

    def _crate_index(self) -> dict:
        """{(location, asset_key): [(prim_path, unit_count)]} for crates not riding on the robot."""
        out: dict = {}
        for c in self._crate_prims():
            loc = str(_custom_data(c, "location"))
            if loc == "robot":
                continue
            key = (loc, str(_custom_data(c, "asset_key")))
            out.setdefault(key, []).append((str(c.GetPath()), int(c.GetCustomDataByKey("unit_count") or 1)))
        return out

    def _crate_z(self, prim_path: str) -> float:
        """Height (z) of a crate prim, 0 if unreadable — stack order for loads/removals:
        a warehouse stack is always worked top-first, so no crate is ever pulled from below another."""
        pos = self._crate_pos(prim_path)
        return pos[2] if pos else 0.0

    def _spawn_crate(self, location: str, asset_key: str, units: int) -> str | None:
        """One crate (visual only) in the next free slot of `location`; None if that area is full."""
        slot = self._next_free_slot(location)
        if slot is None:
            carb.log_warn(f"[UsdSpawner] No free crate slot at '{location}' for {asset_key}")
            return None
        return self._make_crate_prim(asset_key, units, location, slot)

    def _remove_crate(self, prim_path: str) -> None:
        omni.usd.get_context().get_stage().RemovePrim(prim_path)
        _warehouse_cargo.pop(prim_path, None)

    def _count_store_items(self) -> dict:
        """{asset_key: n} of sellable store prims (shelf items); excludes crates, robots, prototypes, incidents."""
        stage = omni.usd.get_context().get_stage()
        world = stage.GetPrimAtPath("/World") if stage else None
        counts: dict = {}
        skip_prefixes = ("/World/Prototypes", "/World/Robots", "/World/Warehouse", "/World/Crates", "/World/Customers")
        incident_keys = set(INCIDENT_ASSETS.values())

        def walk(prim, depth: int) -> None:
            if depth > 4:
                return
            for c in prim.GetChildren():
                path = str(c.GetPath())
                if path.startswith(skip_prefixes):
                    continue
                key = str(c.GetCustomDataByKey("asset_key") or "") or _resolve_prim_key(c.GetName()) or ""
                if key and key not in incident_keys:
                    counts[key] = counts.get(key, 0) + 1
                else:
                    walk(c, depth + 1)

        if world:
            walk(world, 0)
        return counts

    # ------------------------------------------------------------------
    # Backend HTTP helper
    # ------------------------------------------------------------------

    _BACKEND_URL = _cfg.get("backend_url", "http://localhost:8000").rstrip("/")

    def _send_to_backend(self, path: str, method: str, payload: dict | None = None) -> tuple[bool, any]:
        url = f"{self._BACKEND_URL}{path}"
        method = method.upper().strip()
        data = json.dumps(payload or {}).encode("utf-8") if method not in ("GET", "HEAD") else None
        headers = {"Content-Type": "application/json"} if data is not None else {}
        try:
            req = urllib.request.Request(url, data=data, headers=headers, method=method)
            with urllib.request.urlopen(req, timeout=5) as resp:
                body = resp.read().decode()
                carb.log_info(f"[UsdSpawner] {method} {path} → {self._BACKEND_URL}: {body}")
                try:
                    return True, json.loads(body)
                except json.JSONDecodeError:
                    return True, body
        except Exception as exc:
            carb.log_warn(f"[UsdSpawner] {method} {path} to {self._BACKEND_URL} failed: {exc}")
        return False, None


    # ------------------------------------------------------------------
    # Inventory helpers — persistent JSON tracking of spawned prims
    # ------------------------------------------------------------------

    def _load_inventory(self) -> dict:
        """Load the inventory JSON from disk. Returns {} on error."""
        try:
            if os.path.exists(_INVENTORY_FILE):
                with open(_INVENTORY_FILE, "r") as f:
                    return json.load(f)
        except Exception as exc:
            carb.log_warn(f"[UsdSpawner] Could not load inventory: {exc}")
        return {}

    def _save_inventory(self, inventory: dict) -> None:
        """Write the inventory JSON to disk."""
        try:
            os.makedirs(os.path.dirname(_INVENTORY_FILE), exist_ok=True)
            with open(_INVENTORY_FILE, "w") as f:
                json.dump(inventory, f, indent=2)
        except Exception as exc:
            carb.log_warn(f"[UsdSpawner] Could not save inventory: {exc}")

    def _inventory_add(self, prim_path: str, asset_key: str, usd_path: str,
                       position: "Gf.Vec3d", rack_id: str = None, shelf_row: int = None,
                       unit_count: int = 1, location: str = "store") -> None:
        """Record a newly spawned prim in the inventory file and notify backend DB."""
        if self._sim_mode:
            return
        inv = self._load_inventory()
        inv[prim_path] = {
            "asset_key":  asset_key,
            "asset_name": asset_key.replace("_", " ").title(),
            "usd_path":   usd_path,
            "position":   [round(position[0], 3), round(position[1], 3),
                           round(position[2], 3)],
            "spawned_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
        }
        self._save_inventory(inv)
        carb.log_info(f"[UsdSpawner] Inventory: added {prim_path}")

        # Notify backend database
        self._send_to_backend("/api/inventory", "POST", {
            "prim_path": prim_path,
            "asset_key": asset_key,
            "pos_x": round(position[0], 3),
            "pos_y": round(position[1], 3),
            "pos_z": round(position[2], 3),
            "rack_id": rack_id,
            "shelf_row": shelf_row,
            "unit_count": unit_count,
            "location": location,
        })

    def _inventory_remove(self, prim_paths) -> None:
        """Remove one or more prim paths from both inventory files and notify backend DB."""
        if self._sim_mode:
            return
        if isinstance(prim_paths, str):
            prim_paths = [prim_paths]
        for inv_path in (_INVENTORY_FILE, _STAGE_PRIMS_FILE):
            try:
                if not os.path.exists(inv_path):
                    continue
                with open(inv_path, "r") as f:
                    inv = json.load(f)
                changed = False
                for pp in prim_paths:
                    if pp in inv:
                        del inv[pp]
                        changed = True
                        carb.log_info(f"[UsdSpawner] Inventory ({os.path.basename(inv_path)}): removed {pp}")
                if changed:
                    with open(inv_path, "w") as f:
                        json.dump(inv, f, indent=2)
            except Exception as exc:
                carb.log_warn(f"[UsdSpawner] Could not update {inv_path}: {exc}")

        # Notify backend database
        self._send_to_backend("/api/inventory/delete", "POST", {
            "prim_paths": list(prim_paths),
        })

    def _inventory_find_by_brand(self, brand_or_key: str) -> list:
        """
        Return all prim paths whose asset_key matches brand_or_key.

        Searches both inventory files:
          - asset_list_shop_already.json  (chatbot-spawned items)
          - stage_prims.json              (full stage scan sent by browser on load)

        Matching rules:
          1. Exact asset_key match  (e.g. "pringles_cheese")
          2. Brand-group prefix     (e.g. "pringles" → pringles_cheese, pringles_bbq ...)
        """
        matched = []
        for inv_path in (_INVENTORY_FILE, _STAGE_PRIMS_FILE):
            try:
                if not os.path.exists(inv_path):
                    continue
                with open(inv_path, "r") as f:
                    inv = json.load(f)
                for prim_path, info in inv.items():
                    ak = info.get("asset_key", "")
                    if ak and (ak == brand_or_key or ak.startswith(brand_or_key + "_")):
                        if prim_path not in matched:
                            matched.append(prim_path)
            except Exception as exc:
                carb.log_warn(f"[UsdSpawner] Could not read {inv_path}: {exc}")
        return matched

    def _find_prims_by_asset_key(self, asset_key: str) -> list:
        """
        Return ALL /World/* prim paths that belong to the given asset_key.

        Combines results from every available source — no early return — so
        pre-placed stage items, chatbot-spawned items, and inventory entries
        are all included:
          1. In-memory _spawned_prims dict
          2. Both inventory files (asset_list_shop_already.json + stage_prims.json)
          3. Live stage scan using USD filename stem from ASSET_LIBRARY
        """
        stage = omni.usd.get_context().get_stage()
        found: set = set()

        # 1. In-memory tracker
        for p in self._spawned_prims.get(asset_key, []):
            if stage.GetPrimAtPath(p).IsValid():
                found.add(p)

        # 2. Inventory files
        for p in self._inventory_find_by_brand(asset_key):
            if stage.GetPrimAtPath(p).IsValid():
                found.add(p)

        # 3. Live stage scan via USD filename stem (recursive — handles shelf groups)
        stem = _KEY_TO_STEM.get(asset_key, "")
        if stem:
            stem_lower     = stem.lower()
            safe_stem_lower = stem.replace("-", "_").lower()

            def _scan_for_stem(parent_prim, depth: int = 0) -> None:
                if depth > 4:
                    return
                for c in parent_prim.GetChildren():
                    path_str = str(c.GetPath())
                    # Do not include hidden prototype assets in results
                    if "/Prototypes/" in path_str:
                        continue
                    name       = c.GetName()
                    name_lower = name.lower()
                    base_lower = re.sub(r"_\d+$", "", name_lower)
                    if name_lower in (stem_lower, safe_stem_lower) or \
                       base_lower in (stem_lower, safe_stem_lower):
                        found.add(str(c.GetPath()))
                    else:
                        _scan_for_stem(c, depth + 1)

            world = stage.GetPrimAtPath("/World")
            if world:
                _scan_for_stem(world)

        result = sorted(found)
        carb.log_info(
            f"[UsdSpawner] _find_prims_by_asset_key('{asset_key}'): "
            f"{len(result)} prim(s) total"
        )
        return result

    # ------------------------------------------------------------------
    # Delete helpers
    # ------------------------------------------------------------------

    def _shelf_delete_key(self, path: str):
        """Sort key (front-most, top-most, last column) of a shelf item, None if it has no known rack / position."""
        prim = omni.usd.get_context().get_stage().GetPrimAtPath(path)
        dirs = self._rack_dirs.get(str(_custom_data(prim, "rack_id"))) if prim and prim.IsValid() else None
        pos = self._crate_pos(path) if dirs else None
        return delete_key(pos, *dirs) if pos else None

    def _drop_above(self, removed: tuple | None, asset_key: str) -> None:
        """Items of the same SKU stacked above a removed one drop a layer (same idea as the crate drop in _load_crate)."""
        if not removed:
            return
        x, y, z, h = removed
        for p in self._find_prims_by_asset_key(asset_key):
            pos = self._crate_pos(p)
            if pos and abs(pos[0] - x) < 0.01 and abs(pos[1] - y) < 0.01 and pos[2] > z + h / 2.0:
                self._translate_prim(omni.usd.get_context().get_stage().GetPrimAtPath(p), (pos[0], pos[1], pos[2] - h))

    def _stack_info(self, path: str) -> tuple | None:
        """(x, y, z, item_h) of a prim about to be removed; call before RemovePrim."""
        prim = omni.usd.get_context().get_stage().GetPrimAtPath(path)
        pos = self._crate_pos(path)
        key = self._get_prim_asset_key(prim) if prim and prim.IsValid() else ""
        if not pos or not key:
            return None
        return (pos[0], pos[1], pos[2], self._get_usd_item_dimensions(key)[2]), key

    def _remove_and_drop(self, path: str) -> bool:
        """RemovePrim + lower whatever was stacked above it."""
        info = self._stack_info(path)
        ok = omni.usd.get_context().get_stage().RemovePrim(path)
        if ok and info:
            self._drop_above(*info)
        return ok

    def _remove_prim(self, path: str, drop: bool = True) -> bool:
        """Remove one prim and its inventory entry; `drop` lowers items stacked above it (restock repacks the zone itself)."""
        stage = omni.usd.get_context().get_stage()
        if not stage.GetPrimAtPath(path).IsValid():
            return False
        ok = self._remove_and_drop(path) if drop else stage.RemovePrim(path)
        if ok:
            self._inventory_remove(path)
        return ok

    def _delete_usd(self, asset_key: str) -> tuple:
        """
        Remove the most recently spawned prim for the given asset key.
        Returns (success: bool, prim_path_or_error: str).

        Warehouse crates (tagged crate="true") are NEVER deleted here — buying only
        ever removes sellable store items. Crates are moved/consumed by the
        warehouse robot flow instead.
        """
        stage = omni.usd.get_context().get_stage()

        def _is_crate(prim_path: str) -> bool:
            try:
                return str(_custom_data(stage.GetPrimAtPath(prim_path), "crate")) == "true"
            except Exception:
                return False

        # 1. Check in-memory spawned prims (Current Session) ---
        tracked_paths = self._spawned_prims.get(asset_key, [])
        valid_tracked = [p for p in tracked_paths if stage.GetPrimAtPath(p).IsValid()]
        valid_tracked = [p for p in valid_tracked if not _is_crate(p)]
        self._spawned_prims[asset_key] = valid_tracked  # Clean up dead paths

        if valid_tracked:
            # shelf items go front -> back, top layer first; anything without a known rack keeps spawn order
            keyed = [(k, p) for p in valid_tracked if (k := self._shelf_delete_key(p))]
            target_path = max(keyed)[1] if keyed else valid_tracked[-1]
            if self._remove_and_drop(target_path):
                self._spawned_prims[asset_key].remove(target_path)
                carb.log_info(f"[UsdSpawner] Deleted tracked prim: {target_path}")
                return True, target_path
            return False, f"Failed to remove tracked prim at {target_path}"

        # 2. FALLBACK: Include also prims from the stage scan in the candidate set.
        existing_paths = [p for p in self._find_prims_by_asset_key(asset_key) if not _is_crate(p)]

        if not existing_paths:
            carb.log_warn(f"[UsdSpawner] Could not find any prims to delete for '{asset_key}'")
            return False, f"No prims found for {asset_key}"

        # Grab the highest-numbered prim on the stage
        keyed = [(k, p) for p in existing_paths if (k := self._shelf_delete_key(p))]
        target_path = max(keyed)[1] if keyed else existing_paths[-1]

        if self._remove_and_drop(target_path):
            self._inventory_remove(target_path)
            carb.log_info(f"[UsdSpawner] Successfully deleted fallback prim: {target_path}")
            return True, target_path

        return False, f"Failed to remove prim at {target_path}"

    def _on_delete_request(self, event) -> None:
        payload = getattr(event, "payload", event)
        prim_name  = str(payload.get("prim_name", ""))
        prim_path  = str(payload.get("prim_path", ""))   # single direct path
        prim_paths = payload.get("prim_paths", [])        # batch: list of direct paths
        delete_all = bool(payload.get("delete_all", False))  # delete ALL of named type

        carb.log_info(
            f"[UsdSpawner] deleteUsdRequest  name={prim_name}  path={prim_path}"
            f"  batch={len(prim_paths)}  delete_all={delete_all}"
        )

        stage = omni.usd.get_context().get_stage()

        # ── Batch delete: list of direct paths (multi-selection) ──────────────
        if prim_paths:
            deleted = []
            for pp in prim_paths:
                if stage.GetPrimAtPath(pp).IsValid():
                    self._remove_and_drop(pp)
                    deleted.append(pp)
                    carb.log_info(f"[UsdSpawner] Batch-deleted '{pp}'")
            if deleted:
                self._inventory_remove(deleted)
            self._reply_delete({
                "result":    "success" if deleted else "error",
                "prim_path": deleted[0] if deleted else "",
                "count":     len(deleted),
                "error":     "" if deleted else "None of the specified prims exist on stage",
            })
            return

        # ── Delete all instances of a named brand/type from stage ─────────────
        if prim_name and delete_all:
            # Resolve all asset keys belonging to this brand/key.
            # e.g. "pringles" → ["pringles_cheese","pringles_bbq","pringles_pizza","pringles_lobster"]
            related_keys = _BRAND_GROUPS.get(prim_name, [])
            if not related_keys:
                # prim_name is already a specific key, not a brand prefix
                related_keys = [prim_name]

            # Collect every matching prim across all sources (inventory + stage scan),
            # using _find_prims_by_asset_key which is case-insensitive and exhaustive.
            to_delete_set: set = set()
            for rk in related_keys:
                for p in self._find_prims_by_asset_key(rk):
                    to_delete_set.add(p)

            # Also search by brand prefix directly (catches exact prim_name as asset_key)
            if prim_name not in related_keys:
                for p in self._find_prims_by_asset_key(prim_name):
                    to_delete_set.add(p)

            valid = sorted(to_delete_set)
            carb.log_info(
                f"[UsdSpawner] delete_all '{prim_name}': "
                f"found {len(valid)} prim(s) to delete: {valid}"
            )

            for pp in valid:
                stage.RemovePrim(pp)
            if valid:
                self._inventory_remove(valid)
            # Clear in-memory tracker for all related keys
            for rk in related_keys:
                self._spawned_prims.pop(rk, None)
            self._spawned_prims.pop(prim_name, None)

            self._reply_delete({
                "result":    "success" if valid else "error",
                "prim_path": valid[0] if valid else "",
                "count":     len(valid),
                "error":     "" if valid else f"Could not remove: No '{prim_name}' prims found on stage",
            })
            return

        # ── Single direct path (selected-prim delete) ─────────────────────────
        if prim_path:
            if stage.GetPrimAtPath(prim_path).IsValid():
                self._remove_prim(prim_path)
                carb.log_info(f"[UsdSpawner] Deleted selected prim '{prim_path}'")
                self._reply_delete({"result": "success", "prim_path": prim_path, "count": 1, "error": ""})
            else:
                self._reply_delete({"result": "error", "prim_path": "",
                                    "count": 0, "error": f"Prim not found: {prim_path}"})
            return

        # ── Single named asset (most-recent instance) ─────────────────────────
        if not prim_name:
            self._reply_delete({"result": "error", "count": 0,
                                 "error": "No prim_name, prim_path, or prim_paths provided",
                                 "prim_path": ""})
            return

        success, result = self._delete_usd(prim_name)
        if success:
            self._reply_delete({"result": "success", "prim_path": result, "count": 1, "error": ""})
        else:
            self._reply_delete({"result": "error", "prim_path": "", "count": 0, "error": result})

    # ------------------------------------------------------------------
    # Replace handler
    # ------------------------------------------------------------------

    def _on_replace_request(self, event) -> None:
        """
        replaceUsdRequest payload:
          { target_prim_path: str, prim_name: str }

        Steps:
          1. Get the world-space position of target_prim_path (outer Xform translate).
          2. Remove target_prim_path from the stage.
          3. Spawn the new asset at that same position.
        """
        payload          = event.payload
        target_path      = str(payload.get("target_prim_path", ""))
        asset_key        = str(payload.get("prim_name", ""))

        carb.log_info(
            f"[UsdSpawner] replaceUsdRequest  target={target_path}  new={asset_key}"
        )

        if not target_path or not asset_key:
            self._reply_replace({
                "result": "error",
                "error": "target_prim_path and prim_name are required",
                "prim_path": "", "position": [0, 0, 0],
            })
            return

        usd_path = ASSET_LIBRARY.get(asset_key)
        if not usd_path:
            self._reply_replace({
                "result": "error",
                "error": f"No USD path for asset '{asset_key}'. Add it to ASSET_LIBRARY.",
                "prim_path": "", "position": [0, 0, 0],
            })
            return

        stage = omni.usd.get_context().get_stage()
        target_prim = stage.GetPrimAtPath(target_path)
        if not target_prim or not target_prim.IsValid():
            self._reply_replace({
                "result": "error",
                "error": f"Target prim not found on stage: {target_path}",
                "prim_path": "", "position": [0, 0, 0],
            })
            return

        # Extract the world-space position and rotation of the target prim.
        # Always use XformCache so shelf-nested items (whose local translate is
        # relative to the parent shelf group) are placed correctly in /World.
        # Copy world rotation so replacement inherits the same orientation.
        position = Gf.Vec3d(0.0, 0.0, 0.0)
        rotation = None
        try:
            xf_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
            world_xf = xf_cache.GetLocalToWorldTransform(target_prim)
            position = Gf.Vec3d(world_xf.ExtractTranslation())
            rotation = world_xf.ExtractRotation()
            #carb.log_warn(
            #    f"[UsdSpawner] Replace: world pos={position}  rot={rotation}  "
            #    f"from '{target_path}'"
            #)
        except Exception as pos_err:
            carb.log_warn(f"[UsdSpawner] Replace: could not extract world transform: {pos_err}")

        # Determine whether the target is a pre-placed (shelf-nested) item.
        # Pre-placed items have their local origin AT the shelf surface, so
        # their world Y IS the shelf surface.  Snap the new item's bottom
        # to that Y so it sits on the shelf instead of being half-embedded.
        path_parts = target_path.split("/")   # ["", "World", "Shelf_N", "Item"]
        snap_y_to = position[1] if len(path_parts) > 3 else None

        # Remove the target prim and its inventory entry
        stage.RemovePrim(target_path)
        self._inventory_remove(target_path)
        carb.log_warn(f"[UsdSpawner] Replace: removed '{target_path}'  snap_y_to={snap_y_to}")

        # Spawn the new asset at the original world position with the same rotation.
        try:
            new_prim_path = self._spawn_usd(usd_path, asset_key, position, rotation=rotation, snap_y_to=snap_y_to)
            self._reply_replace({
                "result":    "success",
                "prim_path": new_prim_path,
                "position":  [round(position[0], 3), round(position[1], 3),
                               round(position[2], 3)],
                "error":     "",
            })
        except Exception as exc:
            carb.log_error(f"[UsdSpawner] Replace spawn failed: {exc}")
            self._reply_replace({
                "result": "error", "error": str(exc),
                "prim_path": "", "position": [0, 0, 0],
            })

    # ------------------------------------------------------------------
    # Batch replace handler
    # ------------------------------------------------------------------

    def _on_replace_all_request(self, event) -> None:
        """
        replaceAllUsdRequest payload:
          { source_paths: ["/World/NittoTea_Royal_Milktea", ...], prim_name: "pringles_cheese" }

        For each source path:
          1. Read the world-space position of the existing prim.
          2. Remove it from stage + inventory.
          3. Spawn the new asset at the same position.
        Replies with replaceAllUsdResponse { result, count, prim_paths, error }.
        """
        payload      = event.payload
        source_paths = list(payload.get("source_paths", []))
        source_key   = str(payload.get("source_key", ""))
        asset_key    = str(payload.get("prim_name", ""))

        carb.log_info(
            f"[UsdSpawner] replaceAllUsdRequest  target={asset_key}  "
            f"source_key={source_key}  backend_paths={len(source_paths)}: {source_paths}"
        )
        carb.log_info(f"[UsdSpawner] _spawned_prims: { {k: v for k, v in self._spawned_prims.items()} }")

        # Expand source_key to all brand-group members.
        # e.g. source_key="pringles_cheese" → also scan pringles_bbq, pringles_pizza, pringles_lobster.
        # e.g. source_key="pringles"        → scan all four pringles variants.
        related_source_keys: list = _BRAND_GROUPS.get(source_key, [])
        if not related_source_keys:
            # source_key is a specific key — check if it belongs to a brand group
            for _brand, _keys in _BRAND_GROUPS.items():
                if source_key in _keys:
                    related_source_keys = list(_keys)
                    break
        if not related_source_keys:
            related_source_keys = [source_key]

        # Always do an exhaustive Kit-side scan combining:
        #   - paths supplied by the backend (possibly stale after prior operations)
        #   - live stage scan for every related asset key (catches newly spawned prims)
        all_source: set = set(source_paths)
        for rk in related_source_keys:
            for p in self._find_prims_by_asset_key(rk):
                all_source.add(p)
        # If none of the above matched, also try source_key itself directly
        if not all_source and source_key:
            for p in self._find_prims_by_asset_key(source_key):
                all_source.add(p)
        source_paths = sorted(all_source)

        carb.log_warn(
            f"[UsdSpawner] replaceAllUsdRequest after expansion: "
            f"{len(source_paths)} prim(s) to replace: {source_paths}  →  new='{asset_key}'  usd='{ASSET_LIBRARY.get(asset_key)}'"
        )

        usd_path = ASSET_LIBRARY.get(asset_key)
        if not usd_path:
            get_eventdispatcher().dispatch_event("replaceAllUsdResponse", payload={
                "result": "error", "count": 0, "prim_paths": [],
                "error": f"No USD path for asset '{asset_key}'. Add it to ASSET_LIBRARY.",
            })
            return

        stage    = omni.usd.get_context().get_stage()
        replaced = []
        failed   = []

        for target_path in source_paths:
            target_prim = stage.GetPrimAtPath(target_path)
            if not target_prim or not target_prim.IsValid():
                carb.log_warn(f"[UsdSpawner] ReplaceAll: prim not on stage: {target_path}")
                failed.append(target_path)
                continue

            # Extract world-space position and rotation of the existing prim.
            # Always use XformCache — shelf-nested items have a LOCAL translate op
            # that is relative to their parent shelf group, not to /World.
            # Copy world rotation so the replacement inherits the same orientation.
            position = Gf.Vec3d(0.0, 0.0, 0.0)
            rotation = None
            try:
                xf_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
                world_xf = xf_cache.GetLocalToWorldTransform(target_prim)
                position = Gf.Vec3d(world_xf.ExtractTranslation())
                rotation = world_xf.ExtractRotation()
                carb.log_warn(
                    f"[UsdSpawner] ReplaceAll: world pos={position}  rot={rotation}  "
                    f"for '{target_path}'"
                )
            except Exception as pos_err:
                carb.log_warn(f"[UsdSpawner] ReplaceAll: world transform read failed for {target_path}: {pos_err}")

            # Determine whether the target is a pre-placed (shelf-nested) item.
            # Pre-placed items have their local origin AT the shelf surface, so
            # their world Y IS the shelf surface.  Snap the new item's bottom
            # to that Y so it sits on the shelf instead of being half-embedded.
            # Spawned items (/World/item) have their pivot at their geometric
            # center — use center-snap instead (handled in _spawn_usd).
            path_parts = target_path.split("/")  # ["", "World", "Shelf_N", "Item"]
            snap_y_to = position[1] if len(path_parts) > 3 else None

            # Remove old prim
            stage.RemovePrim(target_path)
            self._inventory_remove(target_path)

            # Spawn new asset at the original world position with the same rotation.
            try:
                new_path = self._spawn_usd(usd_path, asset_key, position, rotation=rotation, snap_y_to=snap_y_to)
                replaced.append(new_path)
                carb.log_warn(f"[UsdSpawner] ReplaceAll: OK  {target_path} → {new_path}  pos={position}")
            except Exception as spawn_err:
                carb.log_warn(f"[UsdSpawner] ReplaceAll: SPAWN FAILED for {target_path}: {spawn_err}")
                import traceback
                carb.log_warn(f"[UsdSpawner] ReplaceAll: traceback: {traceback.format_exc()}")
                failed.append(target_path)

        get_eventdispatcher().dispatch_event("replaceAllUsdResponse", payload={
            "result":    "success" if replaced else "error",
            "count":     len(replaced),
            "prim_paths": replaced,
            "error":     "" if replaced else f"Failed to replace any of {len(source_paths)} prims",
        })

    # ------------------------------------------------------------------
    # Event handler
    # ------------------------------------------------------------------

    def _on_spawn_request(self, event) -> None:
        payload = event.payload
        screen_x  = float(payload.get("screen_x",  0.5))
        screen_y  = float(payload.get("screen_y",  0.5))
        asset_key = str(payload.get("prim_name", "SpawnedAsset"))

        # Resolve asset path: prefer local ASSET_LIBRARY (Kit controls paths),
        # fall back to whatever usd_path the browser forwarded.
        usd_path = ASSET_LIBRARY.get(asset_key) or str(payload.get("usd_path", ""))

        carb.log_info(
            f"[UsdSpawner] spawnUsdRequest  screen=({screen_x:.3f},{screen_y:.3f})"
            f"  name={asset_key}  resolved_path={usd_path}"
        )

        if not usd_path:
            self._reply({"result": "error",
                         "error": f"No USD path for asset '{asset_key}'. "
                                   "Add it to ASSET_LIBRARY in usd_spawner.py.",
                         "prim_path": "", "position": [0, 0, 0]})
            return

        position = self._compute_world_position(screen_x, screen_y)
        if position is None:
            self._reply({"result": "error", "error": "Could not compute world position",
                         "prim_path": "", "position": [0, 0, 0]})
            return

        try:
            prim_path = self._spawn_usd(usd_path, asset_key, position)
            self._reply({
                "result":    "success",
                "prim_path": prim_path,
                "position":  [round(position[0], 3), round(position[1], 3),
                               round(position[2], 3)],
                "error":     "",
            })
        except Exception as exc:
            carb.log_error(f"[UsdSpawner] Spawn failed: {exc}")
            self._reply({"result": "error", "error": str(exc),
                         "prim_path": "", "position": [0, 0, 0]})

    # ------------------------------------------------------------------

    def _on_adjust_asset_rotation(self, event) -> None:
        """
        Browser Rotation Adjustment Panel → adjustAssetRotation event.

        Finds all /World/* prims whose prim name starts with prim_name and
        sets their orient op to the Euler angles (X, Y, Z degrees) received.
        The rotation is applied as an absolute orientation (ZYX order: Z first,
        then Y, then X) so re-running always gives a predictable result.
        """
        payload   = event.payload
        prim_name = str(payload.get("prim_name", ""))
        euler_x   = float(payload.get("euler_x", 0))
        euler_y   = float(payload.get("euler_y", 0))
        euler_z   = float(payload.get("euler_z", 0))
        offset_x  = float(payload.get("offset_x", 0))
        offset_y  = float(payload.get("offset_y", 0))
        offset_z  = float(payload.get("offset_z", 0))

        carb.log_warn(
            f"[UsdSpawner] adjustAssetRotation  prim_name={prim_name}"
            f"  rot=({euler_x}°,{euler_y}°,{euler_z}°)"
            f"  offset=({offset_x},{offset_y},{offset_z}) cm"
        )

        if not prim_name:
            carb.log_warn("[UsdSpawner] adjustAssetRotation: missing prim_name")
            return

        # Compute delta offset vs previously saved values (to update existing prims correctly).
        prev = self._rotation_corrections.get(prim_name, {})
        prev_ox = float(prev.get("offset_x", 0))
        prev_oy = float(prev.get("offset_y", 0))
        prev_oz = float(prev.get("offset_z", 0))
        delta_x = offset_x - prev_ox
        delta_y = offset_y - prev_oy
        delta_z = offset_z - prev_oz

        # Persist to JSON so future spawns use these values.
        self._rotation_corrections[prim_name] = {
            "euler_x": euler_x,
            "euler_y": euler_y,
            "euler_z": euler_z,
            "offset_x": offset_x,
            "offset_y": offset_y,
            "offset_z": offset_z,
        }
        _save_rotation_corrections(self._rotation_corrections)

        stage = omni.usd.get_context().get_stage()
        if not stage:
            carb.log_warn("[UsdSpawner] adjustAssetRotation: no stage")
            return

        world = stage.GetPrimAtPath("/World")
        if not world:
            carb.log_warn("[UsdSpawner] adjustAssetRotation: /World not found")
            return

        # Build absolute quaternion from ZYX Euler angles
        rot_z = Gf.Rotation(Gf.Vec3d(0, 0, 1), euler_z)
        rot_y = Gf.Rotation(Gf.Vec3d(0, 1, 0), euler_y)
        rot_x = Gf.Rotation(Gf.Vec3d(1, 0, 0), euler_x)
        composed = rot_x * rot_y * rot_z
        cq = composed.GetQuaternion()
        new_q = Gf.Quatd(cq.GetReal(), Gf.Vec3d(cq.GetImaginary()))

        updated = 0
        for prim in world.GetAllChildren():
            if not prim.GetName().startswith(prim_name):
                continue
            xform = UsdGeom.Xform(prim)
            ops = xform.GetOrderedXformOps()

            # Update rotation
            orient_op = next(
                (op for op in ops if op.GetOpType() == UsdGeom.XformOp.TypeOrient),
                None,
            )
            if orient_op is not None:
                orient_op.Set(new_q)
            else:
                orient_op = xform.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
                orient_op.Set(new_q)

            # Apply translation delta (offset change since last save)
            translate_op = _translate_op(xform)
            if translate_op is not None and (delta_x or delta_y or delta_z):
                cur = translate_op.Get(Usd.TimeCode.Default())
                translate_op.Set(Gf.Vec3d(
                    cur[0] + delta_x,
                    cur[1] + delta_y,
                    cur[2] + delta_z,
                ))

            carb.log_warn(
                f"[UsdSpawner] adjustAssetRotation  updated {prim.GetPath()}"
                f"  q={new_q}  translate_delta=({delta_x},{delta_y},{delta_z})"
            )
            updated += 1

        carb.log_warn(
            f"[UsdSpawner] adjustAssetRotation done — {updated} prim(s) updated"
        )

    # ------------------------------------------------------------------

    def _on_adjust_asset_scale(self, event) -> None:
        """
        Browser Scale Adjustment Panel → adjustAssetScale event.

        Finds all /World/* prims whose name starts with prim_name and sets
        their xformOp:scale to (scale_x, scale_y, scale_z).  Values are
        persisted to scale_corrections.json so future spawns apply them too.
        """
        payload   = event.payload
        prim_name = str(payload.get("prim_name", ""))
        scale_x   = float(payload.get("scale_x", 1.0))
        scale_y   = float(payload.get("scale_y", 1.0))
        scale_z   = float(payload.get("scale_z", 1.0))

        carb.log_warn(
            f"[UsdSpawner] adjustAssetScale  prim_name={prim_name}"
            f"  scale=({scale_x},{scale_y},{scale_z})"
        )

        if not prim_name:
            carb.log_warn("[UsdSpawner] adjustAssetScale: missing prim_name")
            return

        # Persist so future spawns of this asset use the correction.
        self._scale_corrections[prim_name] = {
            "scale_x": scale_x,
            "scale_y": scale_y,
            "scale_z": scale_z,
        }
        _save_scale_corrections(self._scale_corrections)

        stage = omni.usd.get_context().get_stage()
        if not stage:
            carb.log_warn("[UsdSpawner] adjustAssetScale: no stage")
            return
        world = stage.GetPrimAtPath("/World")
        if not world:
            carb.log_warn("[UsdSpawner] adjustAssetScale: /World not found")
            return

        new_scale = Gf.Vec3f(scale_x, scale_y, scale_z)
        updated = 0

        for prim in world.GetAllChildren():
            if not prim.GetName().startswith(prim_name):
                continue
            xform = UsdGeom.Xform(prim)
            ops = xform.GetOrderedXformOps()

            scale_op = next(
                (op for op in ops if op.GetOpType() == UsdGeom.XformOp.TypeScale), None,
            )
            if scale_op is not None:
                scale_op.Set(new_scale)
            else:
                scale_op = xform.AddScaleOp(UsdGeom.XformOp.PrecisionFloat)
                scale_op.Set(new_scale)

            carb.log_warn(
                f"[UsdSpawner] adjustAssetScale  updated {prim.GetPath()}"
                f"  scale={new_scale}"
            )
            updated += 1

        carb.log_warn(f"[UsdSpawner] adjustAssetScale done — {updated} prim(s) updated")

    # ------------------------------------------------------------------
    # Shelf-row detection
    # ------------------------------------------------------------------

    def _reply_shelf_rows(self, payload: dict) -> None:
        get_eventdispatcher().dispatch_event("detectShelfRowsResponse", payload=payload)

    def detect_rows_for_key(
        self, filter_key: str | None, tolerance_m: float = 0.08
    ) -> dict:
        """
        Core shelf-row detection for a single asset_key (or all assets if None).
        Returns the result dict, or None if the stage is unavailable.
        Called directly from CustomMessageManager for multi-product analysis.
        """
        stage = omni.usd.get_context().get_stage()
        if not stage:
            return None
        up_axis  = self._detect_up_axis()
        up_idx   = 2 if up_axis == "Z" else 1
        xf_cache = UsdGeom.XformCache(Usd.TimeCode.Default())

        world = stage.GetPrimAtPath("/World")
        if not world:
            return None

        def _get_height(prim) -> float | None:
            try:
                return round(
                    xf_cache.GetLocalToWorldTransform(prim).ExtractTranslation()[up_idx], 2
                )
            except Exception:
                return None

        filtered_floors: list[tuple[str, float]] = []
        for prim in world.GetChildren():
            key = _resolve_prim_key(prim.GetName())
            if not key:
                continue
            if filter_key and key != filter_key:
                continue
            h = _get_height(prim)
            if h is not None:
                filtered_floors.append((str(prim.GetPath()), h))

        if not filtered_floors:
            return {"up_axis": up_axis, "tolerance_m": tolerance_m,
                    "row_count": 0, "asset_key": filter_key or "all", "rows": []}

        ref_rows: list[tuple[float, int]] = []
        if filter_key:
            try:
                with open(_shelf_rowS_FILE) as _rf:
                    _prev = json.load(_rf)
                if _prev.get("asset_key") == filter_key:
                    ref_rows = [(_r["floor_z"], _r["row"]) for _r in _prev.get("rows", [])]
            except Exception:
                pass

        def _row_num_from_ref(h: float) -> int | None:
            if not ref_rows:
                return None
            nearest_z, nearest_row = min(ref_rows, key=lambda t: abs(t[0] - h))
            return nearest_row if abs(nearest_z - h) <= tolerance_m * 4 else None


        clusters = _gap_cluster(filtered_floors, tolerance_m)
        clusters.sort(key=lambda g: g[0][1], reverse=True)

        rows = []
        for seq_num, group in enumerate(clusters, start=1):
            floor_z = round(sum(v for _, v in group) / len(group), 2)
            row_num = _row_num_from_ref(floor_z) or seq_num
            rows.append({
                "row":        row_num,
                "floor_z":    floor_z,
                "z_min":      group[0][1],
                "z_max":      group[-1][1],
                "prim_count": len(group),
                "prim_paths": [p for p, _ in group],
            })

        return {
            "up_axis":      up_axis,
            "tolerance_m": tolerance_m,
            "row_count":    len(rows),
            "asset_key":    filter_key or "all",
            "rows":         rows,
        }

    def _on_detect_shelf_rows(self, event) -> None:
        """Handle detectShelfRowsRequest — resolve filter_key, detect, save, respond."""
        payload   = dict(event.payload)
        tolerance_m = float(payload.get("tolerance_m", 0.08))
        sel_path  = payload.get("selected_prim_path", None)

        filter_key: str | None = None
        if sel_path:
            sel_parts  = sel_path.strip("/").split("/")
            sel_name   = sel_parts[1] if len(sel_parts) >= 2 else sel_parts[0]
            filter_key = _resolve_prim_key(sel_name)
            carb.log_warn(
                f"[UsdSpawner] detectShelfRows: "
                f"{'filtering to ' + repr(filter_key) if filter_key else 'scanning all (no key for ' + repr(sel_name) + ')'}"
            )

        result = self.detect_rows_for_key(filter_key, tolerance_m)

        if result is None:
            self._reply_shelf_rows({"error": "No stage loaded", "rows": []})
            return

        if not result["rows"]:
            self._reply_shelf_rows({**result, "message": "No matching asset prims found on stage"})
            return

        try:
            os.makedirs(os.path.dirname(_shelf_rowS_FILE), exist_ok=True)
            with open(_shelf_rowS_FILE, "w") as f:
                json.dump(result, f, indent=2)
        except Exception as exc:
            carb.log_warn(f"[UsdSpawner] Could not save shelf_rows.json: {exc}")

        self._reply_shelf_rows(result)

    # ------------------------------------------------------------------
    # Replace a specific shelf row via chatbot
    # ------------------------------------------------------------------

    def _on_replace_row_request(self, event) -> None:
        """
        Replace all items in a specific global shelf row with a new asset.

        Payload:
            asset_key        – asset currently occupying the row (e.g. "cheetos_double_cheese")
            row              – global row number to replace (1 = top shelf)
            target_asset_key – asset to place instead (e.g. "cheetos_cheddar_jalapeno")

        Reads shelf_rows.json (written by detectShelfRowsRequest) to find the
        prim_paths for the requested row, then delegates to _on_replace_all_request.

        Response: replaceRowResponse { result, row, asset_key, target_asset_key,
                                       replaced_count, error }
        """
        payload          = dict(event.payload)
        asset_key        = str(payload.get("asset_key", ""))
        row_num          = int(payload.get("row", 0))
        target_asset_key = str(payload.get("target_asset_key", ""))

        def _reply(ok: bool, msg: str, count: int = 0) -> None:
            get_eventdispatcher().dispatch_event("replaceRowResponse", payload={
                "result":           "success" if ok else "error",
                "row":              row_num,
                "asset_key":        asset_key,
                "target_asset_key": target_asset_key,
                "replaced_count":   count,
                "error":            "" if ok else msg,
                "message":          msg,
            })

        if not asset_key or not target_asset_key or not row_num:
            _reply(False, "asset_key, row, and target_asset_key are required")
            return
        if target_asset_key not in ASSET_LIBRARY:
            _reply(False, f"Unknown target asset: '{target_asset_key}'")
            return

        # Load the latest shelf_rows.json written by detectShelfRowsRequest
        try:
            with open(_shelf_rowS_FILE) as f:
                shelf_data = json.load(f)
        except Exception as exc:
            _reply(False, f"Could not read shelf_rows.json: {exc}. Run Detect Rows first.")
            return

        stored_key = shelf_data.get("asset_key", "")
        if stored_key != asset_key and stored_key != "all":
            _reply(False,
                   f"shelf_rows.json was last built for '{stored_key}', not '{asset_key}'. "
                   f"Run Detect Rows on a {asset_key} item first.")
            return

        source_paths: list[str] = []
        for row in shelf_data.get("rows", []):
            if row.get("row") == row_num:
                source_paths = row.get("prim_paths", [])
                break

        if not source_paths:
            _reply(False, f"Row {row_num} not found for asset '{asset_key}'. "
                          f"Available rows: {[r['row'] for r in shelf_data.get('rows', [])]}")
            return

        carb.log_warn(
            f"[UsdSpawner] replaceRow: row {row_num} of '{asset_key}' → '{target_asset_key}'  "
            f"({len(source_paths)} prims)"
        )

        # Delegate to replaceAll logic by dispatching internally
        get_eventdispatcher().dispatch_event("replaceAllUsdRequest", payload={
            "source_paths": source_paths,
            "prim_name":    target_asset_key,
        })

        _reply(True, f"Replacing row {row_num} ({len(source_paths)} items) with {target_asset_key}",
               count=len(source_paths))

    # ------------------------------------------------------------------
    # Incident spawner — random ground-level placement in safe zones
    # ------------------------------------------------------------------

    def _pick_random_ground_position(self) -> "Gf.Vec3d":
        """Pick a random position within one of the configured spawn zones on the floor plane."""
        zone = random.choice(_INCIDENT_SPAWN_ZONES)
        x_min, x_max, z_min, z_max = zone
        x = random.uniform(x_min, x_max)
        z = random.uniform(z_min, z_max)
        up_axis = self._detect_up_axis()
        floor_level = self._get_floor_level(up_axis)
        if up_axis == "Z":
            return Gf.Vec3d(x, z, floor_level)
        return Gf.Vec3d(x, floor_level, z)

    def _on_incident_spawn_request(self, event) -> dict:
        """
        Accepts either a carb.events.IEvent or a raw dictionary
        Event:
        incidentSpawnRequest payload:
          { incident_type: "trash" | "spill" | "fire" | "random" }

        Dict: { incident_type: "trash" | "spill" | "fire" | "random" }

        Spawns the corresponding incident asset at a random ground-level
        position within the configured spawn zones.
        Fire incidents are delegated to FireIncidentManager via fireIncidentRequest.
        """
        payload = getattr(event, "payload", event)
        incident_type = str(payload.get("incident_type", "random"))

        carb.log_info(f"[UsdSpawner] incidentSpawnRequest  type={incident_type}")

        # For "random", pick from all incident types including fire
        if incident_type == "random":
            all_types = list(INCIDENT_ASSETS.keys()) + ["fire"]
            incident_type = random.choice(all_types)

        # Create an incident_id (the simulation passes its own so both sides can refer to the same incident)
        incident_id = payload.get("incident_id") or f"{incident_type}_{int(time.time() * 1000)}"
        # Fire incidents use Flow prims, not USD assets — delegate
        if incident_type == "fire":
            position = self._pick_random_ground_position()
            fire_params = payload.get("fire_params", {})
            get_eventdispatcher().dispatch_event("fireIncidentRequest", payload={
                "action": "trigger",
                "incident_id": incident_id,
                "severity": "high",
                "position": {"x": float(position[0]), "y": float(position[1]), "z": float(position[2])},
                "fire_params": dict(fire_params) if fire_params else {},
            })

            # Call agent backend so it can notify the store manager (no body required)
            self._send_to_backend("/api/fire-alert", "POST", {})
            self._active_incidents[incident_id] = {"incident_type": "fire", "position": [position[0], position[1], position[2]]}
            return {"success": True, "incident_id": incident_id, "incident_type": incident_type}

        # Resolve incident type → asset key
        asset_key = INCIDENT_ASSETS.get(incident_type)

        if not asset_key:
            get_eventdispatcher().dispatch_event("incidentSpawnResponse", payload={
                "result": "error",
                "error": f"Unknown incident type: '{incident_type}'. "
                         f"Valid types: {list(INCIDENT_ASSETS.keys()) + ['random']}",
                "prim_path": "", "position": [0, 0, 0],
            })
            return {"success": False}

        usd_path = ASSET_LIBRARY.get(asset_key)
        if not usd_path:
            get_eventdispatcher().dispatch_event("incidentSpawnResponse", payload={
                "result": "error",
                "error": f"No USD path for incident asset '{asset_key}'.",
                "prim_path": "", "position": [0, 0, 0],
            })
            return {"success": False}

        position = self._pick_random_ground_position()

        try:
            prim_path = self._spawn_usd(usd_path, asset_key, position)
            get_eventdispatcher().dispatch_event("incidentSpawnResponse", payload={
                "result": "success",
                "prim_path": prim_path,
                "incident_type": incident_type,
                "asset_key": asset_key,
                "position": [round(position[0], 3), round(position[1], 3),
                             round(position[2], 3)],
                "error": "",
            })
            self._active_incidents[incident_id] = {"incident_type": incident_type, "prim_path": prim_path,
                                                   "position": [position[0], position[1], position[2]]}
            return {"success": True, "incident_id": incident_id, "incident_type": incident_type}
        except Exception as exc:
            carb.log_error(f"[UsdSpawner] Incident spawn failed: {exc}")
            get_eventdispatcher().dispatch_event("incidentSpawnResponse", payload={
                "result": "error", "error": str(exc),
                "prim_path": "", "position": [0, 0, 0],
            })

    def _on_incident_delete_request(self, event) -> None:
        """
        Accepts either a carb.events.IEvent or a raw dictionary
        Event:
        incidentDeleteRequest payload:
          { incident_id: str}

        Dict: { incident_id: str}


        Deletes a spawned prim matching the given incident_id.
        Fire incidents are delegated to FireIncidentManager via fireIncidentRequest.
        """

        payload = getattr(event, "payload", event)

        incident_id = payload.get("incident_id")

        if not incident_id:
            carb.log_warn("[UsdSpawner] incidentDeleteRequest  incident_id missing")
            return {"success": False}
        if not self._active_incidents.get(incident_id):
            carb.log_warn(f"[UsdSpawner] incidentDeleteRequest  incident_id={incident_id} is not registered as active incident")
            return {"success": False}

        incident = self._active_incidents.pop(incident_id)
        incident_type = incident["incident_type"]
        asset_key = INCIDENT_ASSETS.get(incident_type)

        # Handle fire extinguishing
        if incident_type == "fire":
            get_eventdispatcher().dispatch_event("fireIncidentRequest", payload={"action": "extinguish", "incident_id": incident_id})
            get_eventdispatcher().dispatch_event("incidentDeleteResponse", payload={
                "result": "success", "count": 0, "deleted_paths": [],
            })
            return {"success": True}

        # Other incidents require prim path for deletion
        elif "prim_path" in incident:
            stage = omni.usd.get_context().get_stage()
            if stage:
                prim = stage.GetPrimAtPath(incident["prim_path"])
                if prim.IsValid():
                    stage.RemovePrim(Sdf.Path(incident["prim_path"]))
                    self._spawned_prims[asset_key] = [p for p in self._spawned_prims.get(asset_key, []) if p != incident["prim_path"]]
                    self._inventory_remove([incident["prim_path"]])
                    carb.log_info(f"[UsdSpawner] incident resolved: incident_type={incident_type} incident_id={incident_id}")
                    get_eventdispatcher().dispatch_event("incidentDeleteResponse", payload={
                        "result": "success",
                        "count": 1,
                        "deleted_paths": [incident["prim_path"]],
                    })
                    return {"success": True}

        get_eventdispatcher().dispatch_event("incidentDeleteResponse", payload={
            "result": "error",
            "count": 0,
            "deleted_paths": [],
        })
        carb.log_warn("[UsdSpawner] couldn't delete incident")
        return {"success": False}


    def _on_incident_delete_all_request(self, event) -> None:
        """
        incidentDeleteAllRequest payload:
          { incident_type: "trash" | "spill" | "fire" | "all" }

        Deletes all spawned prims matching the given incident type (or all incident types).
        Fire incidents are delegated to FireIncidentManager via fireIncidentRequest.
        """
        payload = event.payload
        incident_type = str(payload.get("incident_type", "all"))

        carb.log_info(f"[UsdSpawner] incidentDeleteAllRequest  type={incident_type}")

        # Handle fire extinguishing
        if incident_type == "fire":
            get_eventdispatcher().dispatch_event("fireIncidentRequest", payload={"action": "extinguish_all"})
            get_eventdispatcher().dispatch_event("incidentDeleteAllResponse", payload={
                "result": "success", "count": 0, "deleted_paths": [],
            })
            return

        # For "all", also extinguish fires
        if incident_type == "all":
            get_eventdispatcher().dispatch_event("fireIncidentRequest", payload={"action": "extinguish_all"})

        # Determine which asset keys to delete
        if incident_type == "all":
            keys_to_delete = list(INCIDENT_ASSETS.values())
        else:
            key = INCIDENT_ASSETS.get(incident_type)
            keys_to_delete = [key] if key else []

        if not keys_to_delete:
            get_eventdispatcher().dispatch_event("incidentDeleteAllResponse", payload={
                "result": "error",
                "error": f"Unknown incident type: '{incident_type}'.",
                "count": 0,
            })
            return

        stage = omni.usd.get_context().get_stage()
        deleted = []

        for asset_key in keys_to_delete:
            paths = self._find_prims_by_asset_key(asset_key)
            for prim_path in paths:
                prim = stage.GetPrimAtPath(prim_path)
                if prim and prim.IsValid():
                    stage.RemovePrim(prim_path)
                    deleted.append(prim_path)
            # Clear in-memory tracker
            self._spawned_prims.pop(asset_key, None)

        if deleted:
            self._inventory_remove(deleted)

        get_eventdispatcher().dispatch_event("incidentDeleteAllResponse", payload={
            "result": "success" if deleted else "none",
            "count": len(deleted),
            "deleted_paths": deleted,
        })
        carb.log_info(f"[UsdSpawner] Incident delete-all: removed {len(deleted)} prims")

    # ------------------------------------------------------------------

    def on_shutdown(self) -> None:
        self._update_sub = None  # release deferred scan subscription
        for sub in self._subscriptions:
            # ObserverGuard (carb.eventdispatcher) cleans up on deletion,
            # older IEventStream subscriptions use .unsubscribe().
            if hasattr(sub, 'unsubscribe'):
                sub.unsubscribe()
        self._subscriptions.clear()
        carb.log_info("[UsdSpawner] Shutdown")
