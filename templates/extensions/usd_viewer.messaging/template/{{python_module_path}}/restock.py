"""Shelf restocking for UsdSpawner (a mixin: it relies on the spawner's _spawn_usd, _translate_prim, _remove_prim and
_scale_corrections). Called both by the initial store population (api_server.py) and by the simulation (sim/sim_sync.py)."""
import math

import carb
import omni.usd
from pxr import Gf, Usd, UsdGeom

from .asset_config import ASSET_LIBRARY
from .sim.shelf_stack import grid_slots, layers, zone_layout


class RestockMixin:
    # ------------------------------------------------------------------
    # Simulation Product Restocking
    # ------------------------------------------------------------------
    def _restock_product(self, rack_info: dict, asset_key: str, quantity_ordered: int, skip_inventory_update: bool = False) -> tuple[bool, int]:
        """
        Restocks a specific product across available store shelves using planogram data.
        Calculates theoretical spatial slots using direction vectors to support arbitrary rack rotations,
        faces existing valid stock forward, and spawns new stock in remaining slots.

        Args:
            rack_info (dict): All required information about the rack (dimensions & planogram) for restocking
            asset_key (str): Unique identifier for the product asset.
            quantity_ordered (int): Total quantity of the product to restock across all shelves.
            skip_inventory_update (bool) is only used for the initial store population since whole stage will be
        scanned and sent to inventory anyway

        Returns:
            bool: True if restocking process executed successfully, False otherwise.
        """
        # 1. Retrieve rack and planogram data
        if not rack_info or not asset_key or not quantity_ordered:
            carb.log_error("[UsdSpawner] Required params missing")
            return False, 0

        rack_id = rack_info.get("rack_id")
        shelf_width = rack_info.get("shelf_width")
        shelf_depth = rack_info.get("shelf_depth")
        available_shelf_height = rack_info.get("available_shelf_height")
        shelves = rack_info.get("shelves")
        anchor = rack_info.get("anchor") # Expected format: "(X, Y, Z)"
        if not shelf_width or not shelf_depth or not shelves or not anchor or len(anchor) != 3 or not available_shelf_height:
            carb.log_error(f"[UsdSpawner] Missing required params for rack {rack_id}")
            return False, 0


        # Cast the rack anchor to float
        anchor = [float(anchor[0]), float(anchor[1]), float(anchor[2])]

        carb.log_warn("[UsdSpawner] ====================================================================================")
        carb.log_warn(f"[UsdSpawner] Start Restocking {asset_key} on Rack {rack_id} with quantity {quantity_ordered}")
        # 2. Extract normalized direction vectors for procedural spatial calculations
        width_dir = rack_info.get("shelf_width_direction", [1.0, 0.0, 0.0])
        width_dir = [float(width_dir[0]), float(width_dir[1]), float(width_dir[2])]
        depth_dir = rack_info.get("shelf_depth_direction", [0.0, 1.0, 0.0])
        depth_dir = [float(depth_dir[0]), float(depth_dir[1]), float(depth_dir[2])]
        self._rack_dirs[rack_id] = (width_dir, depth_dir)
        remaining_to_spawn = quantity_ordered
        total_spawned = 0
        relocated_or_spawned_prims = []
        # 3. Process each shelf containing the target product
        for shelf in shelves:
            if remaining_to_spawn <= 0:
                break  # Order fulfilled, halt processing further shelves

            sequence = shelf.get("layout_sequence")
            shelf_height = shelf.get("elevation")
            if not sequence or not shelf_height:
                carb.log_error(f"[UsdSpawner] Planogram missing required params for rack {rack_id} and shelf {shelf}")
                return False, 0

            # Subtract
            shelf_height_offset = shelf_height - anchor[2]
            # Bypassing shelves that do not contain the target asset in the layout
            if not any(item.get("asset_key") == asset_key for item in sequence):
                continue

            shelf_row = shelf.get("shelf_row")
            # 4. Calculate Dynamic Margins (Even spacing of separate products across the shelf)
            item_margin = 0.02  # Keep intra-product gap small and fixed (e.g., gap between two Pringles cans)

            # Place the target product's zone along the shelf (product groups are spread evenly, see sim/shelf_stack.py)
            groups = [(i.get("asset_key"), self._get_usd_item_width(i.get("asset_key")), i.get("facing_count", 1)) for i in sequence]
            zone = zone_layout(groups, asset_key, shelf_width, item_margin)
            if zone is None:
                carb.log_error(f"[UsdSpawner] Products require more space than available => Restocking not possible in shelf row {shelf_row}")
                continue
            target_zone_start_offset, target_facing_count, target_zone_width = zone

            item_w, item_d, item_h = self._get_usd_item_dimensions(asset_key)
            stackable = any(i.get("asset_key") == asset_key and i.get("stackable") for i in sequence)
            n_layers = layers(available_shelf_height, item_h, stackable)
            n_layers = min(n_layers, 4) # Allow maximum 4 stacked items
            stack_h = n_layers * item_h
            # 5. Clear Foreign Objects (Oriented Spatial Sweep)
            # Calculate the geometric center of the target zone for the overlap query
            center_x = anchor[0] + (width_dir[0] * (target_zone_start_offset + (target_zone_width / 2.0))) + (depth_dir[0] * (shelf_depth / 2.0))
            center_y = anchor[1] + (width_dir[1] * (target_zone_start_offset + (target_zone_width / 2.0))) + (depth_dir[1] * (shelf_depth / 2.0))
            center_z = min(anchor[2] + shelf_height_offset + (stack_h / 2.0), anchor[2] + shelf_height_offset + (available_shelf_height / 2))

            zone_center = [center_x, center_y, center_z]
            half_extents = [target_zone_width / 2.0, shelf_depth / 2.0, stack_h / 2.0]
            # Query PhysX for prims within the oriented bounding box
            prims_in_zone = self._get_prims_in_obb(center=zone_center, half_extents=half_extents, w_dir=width_dir, d_dir=depth_dir)
            valid_existing_prims = []
            for prim in prims_in_zone:
                # Bypass structural fixtures (shelves, racks) to prevent deleting store geometry
                if self._is_structural_mesh(prim):
                    continue

                # Bypass in this iteration spawned or relocated prims
                if prim in relocated_or_spawned_prims:
                    continue


                if self._get_prim_asset_key(prim) == asset_key:
                    valid_existing_prims.append(prim)
                else:
                    # Isolate physics-disrupting foreign objects
                    prim_path = str(prim.GetPath())
                    self._remove_prim(prim_path, drop=False)

            # 6. Generate the Theoretical Grid Pool
            max_depth_capacity = int(shelf_depth // (item_d + item_margin))
            # Fill order is back -> front, then layer bottom -> top, then column (see sim/shelf_stack.py)
            slots = grid_slots(anchor, width_dir, depth_dir, target_zone_start_offset, target_facing_count,
                               item_w, item_d, item_h, max_depth_capacity, n_layers, shelf_height_offset, item_margin)

            # 7. Facing: Align valid existing stock to the frontmost available slots
            for prim in valid_existing_prims:
                if slots:
                    front_slot = slots.pop(0)
                    self._translate_prim(prim, front_slot["pos"])
                    self._rotate_prim_to_face_shelf_front(prim, depth_dir)
                    relocated_or_spawned_prims.append(prim)
                else:
                    # Zone over-capacity; discard excess manual stock to maintain grid integrity
                    prim_path = str(prim.GetPath())
                    self._remove_prim(prim_path, drop=False)

            # 8. Restocking: Populate remaining grid slots up to the ordered quantity
            quantity_to_spawn_on_shelf = min(remaining_to_spawn, len(slots))

            for _ in range(quantity_to_spawn_on_shelf):
                empty_slot = slots.pop(0)
                pos = empty_slot["pos"]
                spawn_pos = Gf.Vec3d(pos[0], pos[1], pos[2])

                # Retrieve the USD path from your library
                usd_path = ASSET_LIBRARY.get(asset_key)

                # Use your existing spawn function directly
                new_prim_path = self._spawn_usd(usd_path, asset_key, spawn_pos, rack_id=rack_id, shelf_row=shelf_row, skip_inventory_update=skip_inventory_update)
                stage = omni.usd.get_context().get_stage()
                new_prim = stage.GetPrimAtPath(new_prim_path)
                self._rotate_prim_to_face_shelf_front(new_prim, depth_dir)
                relocated_or_spawned_prims.append(new_prim)

            # Update loop invariants
            remaining_to_spawn -= quantity_to_spawn_on_shelf
            total_spawned += quantity_to_spawn_on_shelf
        carb.log_warn(f"[UsdSpawner] Restock Complete: Ordered: {quantity_ordered}; Restocked: {total_spawned}")
        carb.log_warn("[UsdSpawner] ====================================================================================")


        # 9. Final execution report
        return True, total_spawned


    # ------------------------------------------------------------------
    # Simulation Restocking Helpers
    # ------------------------------------------------------------------

    def _get_usd_item_dimensions(self, asset_key: str) -> tuple[float, float, float]: # width, depth, height
        """
        Calculates the physical (Width, Depth, Height) dimensions of an asset
        by reading its source USDZ file directly into memory.

        This prevents bounding box corruption from world-space rotations on the live stage
        and perfectly handles the 'sold out' scenario where no items exist to measure.

        Assumes all assets are natively authored facing the positive X-axis (+X).
        Therefore:
          - Native Y-axis extent = Physical Left/Right Width
          - Native X-axis extent = Physical Front/Back Depth
          - Native Z-axis extent = Physical Height
        """
        usd_path = ASSET_LIBRARY.get(asset_key)

        if usd_path:
            try:
                # Open the asset in memory (USD caches this automatically, making it highly efficient)
                asset_stage = Usd.Stage.Open(usd_path)
                if asset_stage:
                    # Target the default prim, or the root if the default prim isn't specified
                    measure_prim = asset_stage.GetDefaultPrim() or asset_stage.GetPseudoRoot()

                    bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
                    bbox = bbox_cache.ComputeWorldBound(measure_prim)
                    rng = bbox.GetRange()

                    if not rng.IsEmpty():
                        raw_size = rng.GetSize()

                        # Apply any custom user scale corrections saved in the UI
                        sc = self._scale_corrections.get(asset_key, {})
                        sx = float(sc.get("scale_x", 1.0))
                        sy = float(sc.get("scale_y", 1.0))
                        sz = float(sc.get("scale_z", 1.0))

                        # Calculate final scaled extents
                        scaled_x = abs(raw_size[0]) * sx
                        scaled_y = abs(raw_size[1]) * sy
                        scaled_z = abs(raw_size[2]) * sz
                        # Map native axes to contextual dimensions: (Width(Y), Depth(X), Height(Z))
                        return (scaled_y, scaled_x, scaled_z)

            except Exception as e:
                carb.log_warn(f"[UsdSpawner] Failed to measure source file for {asset_key}: {e}")

        # Fallback dimensions in cm if asset is completely unresolvable
        carb.log_warn(f"[UsdSpawner] Using default fallback dimensions for {asset_key}")
        return (10.0, 10.0, 20.0)

    def _get_usd_item_width(self, asset_key: str) -> float:
        """Convenience wrapper to extract only the physical left-to-right width of an asset."""
        return self._get_usd_item_dimensions(asset_key)[0]

    def _get_prims_in_obb(self, center: list[float], half_extents: list[float], w_dir: list[float], d_dir: list[float]) -> list[Usd.Prim]:
        """
        Performs a spatial overlap query using an Oriented Bounding Box (OBB).
        Uses mathematical vector projection against world-space coordinates,
        guaranteeing detection even for decorative assets lacking collision meshes.
        """
        stage = omni.usd.get_context().get_stage()
        world = stage.GetPrimAtPath("/World")
        if not world:
            return []

        u = Gf.Vec3d(*w_dir).GetNormalized()
        v = Gf.Vec3d(*d_dir).GetNormalized()
        w = Gf.Cross(u, v).GetNormalized()

        c = Gf.Vec3d(*center)
        eu, ev, ew = half_extents

        found_prims = []

        # Initialize a BBoxCache to calculate the geometric bounds of the prims
        bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])

        def _scan(prim, depth):
            if depth > 4:
                return

            try:
                # 1. Compute the world-space bounding box of the prim's geometry
                world_bound = bbox_cache.ComputeWorldBound(prim)
                aligned_range = world_bound.ComputeAlignedRange()

                if not aligned_range.IsEmpty():
                    min_pt = aligned_range.GetMin()
                    max_pt = aligned_range.GetMax()

                    # 2. Extract the 8 corners of the bounding box
                    corners = [
                        Gf.Vec3d(x, y, z)
                        for x in (min_pt[0], max_pt[0])
                        for y in (min_pt[1], max_pt[1])
                        for z in (min_pt[2], max_pt[2])
                    ]

                    # Add the center point in case the OBB is entirely inside a massive prim
                    corners.append((min_pt + max_pt) / 2.0)

                    # 3. Check if ANY corner (or the center) falls inside the OBB
                    for pt in corners:
                        d = pt - c
                        if (abs(Gf.Dot(d, u)) <= eu) and (abs(Gf.Dot(d, v)) <= ev) and (abs(Gf.Dot(d, w)) <= ew):
                            found_prims.append(prim)
                            return # Stop recursing; root object overlaps
            except Exception:
                pass

            for child in prim.GetChildren():
                _scan(child, depth + 1)

        for child in world.GetChildren():
            _scan(child, 1)

        return found_prims

    def _is_structural_mesh(self, prim: Usd.Prim) -> bool:
        """
        Safety filter to prevent the restocking logic from accidentally
        deleting store fixtures. Ignores all assets inside the environment folder.
        """
        path = str(prim.GetPath())

        # Explicitly ignore the architecture/store folder
        if path.startswith("/World/_dstore"):
            return True

        # Explicitly ignore all prototype prims
        if path.startswith("/World/Prototypes"):
            return True

        # Fallback keyword safety checks for loose prims
        name = prim.GetName().lower()
        key = self._get_prim_asset_key(prim)
        structural_keywords = ["shelf", "rack", "floor", "wall", "ceiling", "prototype"]

        if any(keyword in name for keyword in structural_keywords):
            return True
        if key and any(keyword in key for keyword in structural_keywords):
            return True

        return False

    def _rotate_prim_to_face_shelf_front(self, prim: Usd.Prim, d_dir: list[float]) -> None:
        """
        Forces a prim to face perfectly outward from the shelf.
        Assumes the asset is natively modeled facing the +X axis. Calculates
        the absolute Z-yaw required to align +X with the shelf's front normal.

        Args:
            prim: The USD prim to rotate.
            d_dir: The depth vector of the shelf (pointing from back to front).
        """
        xform = UsdGeom.Xformable(prim)

        # Find the existing RotateXYZ operation, or add one if it doesn't exist
        rotate_op = next((op for op in xform.GetOrderedXformOps()
                        if op.GetOpType() == UsdGeom.XformOp.TypeRotateXYZ), None)

        if rotate_op is None:
            rotate_op = xform.AddRotateXYZOp()

        # The shelf "front" normal is the depth direction
        target_front_x = d_dir[0]
        target_front_y = d_dir[1]

        # Calculate yaw angle from +X [1, 0, 0] to the target vector using atan2
        yaw_rad = math.atan2(target_front_y, target_front_x)
        yaw_deg = math.degrees(yaw_rad)

        # Apply absolute mathematical orientation purely around the Z (Up) axis
        rotate_op.Set(Gf.Vec3f(0.0, 0.0, yaw_deg))
