"""
robot_nav_mesh.py — Navigation plane for the robot.

Builds a 2D occupancy grid from the USD stage geometry at initialization.
Provides:
  • C-Space inflation (expands obstacles by the robot radius so path-planning
    can treat the robot as a point).
  • A* shortest-path search on the inflated grid.
  • World ↔ grid coordinate conversion helpers.

The store ground plane is X,Y (Z is height / up).  The grid maps world X → columns,
world Y → rows.  Resolution is configurable (default 10 cm/cell).

All parameters (cell_size, robot_radius, bounds, no-go zones) are expressed in
**meters**.  This assumes the stage has ``metersPerUnit = 1.0`` — i.e. one scene
unit equals one meter.  No unit conversion is performed.

If the prim ``/World/Floor`` exists its bounding box is used to determine
the grid extents; otherwise the full ``/World`` bbox is used with padding.

Scene-level bounds and no-go rectangles (restricted areas, e.g. warehouse
storage zones the robot must not drive into) are read from ``nav_zones.json``
(next to this module) on every build.  No-go cells are treated as blocked for
pathfinding *and* as a C-space inflation source, so the robot body stays out
of them, not just its center.

Usage:
    mesh = RobotNavMesh(cell_size=0.10, robot_radius=0.30)
    mesh.build_from_stage()            # scans /World for obstacle geometry
    path = mesh.find_path((x1, y1), (x2, y2))  # list of world (x,y) waypoints
"""

import heapq
import json
import math
from collections import deque
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import carb

# Grid cell states
FREE = 0
OBSTACLE = 1
INFLATED = 2  # C-Space inflation zone — blocked for the robot centre
NO_GO = 3     # Restricted area (e.g. warehouse storage) — blocked + inflation source

# Scene-level nav config (bounds + no-go rectangles), in meters.
NAV_ZONES_PATH = Path(__file__).parent / "nav_zones.json"

# Prims with an AABB larger than this (m²) will trigger a warning in the console,
# as they often indicate broken scattered meshes that should be added to the skip list.
_LARGE_AABB_WARNING_M2 = 10.0

# Customers are dynamic obstacles. They are NOT in the base grid (it is built once per stage, so it would freeze
# whoever happened to stand there). Instead SimSync publishes their
# real (x, y) here on every spawn/leave and every robot's grid sees the change at once, without a stage rescan.
_customers: List[Tuple[float, float]] = []
_customers_version = 0
_customer_radius_m = 0.3
_max_wait_s = 60.0
GOAL_SNAP_TOL_M = 1.0  # a goal snapped further than this from where it was asked is reported unreachable


def configure_customers(radius_m: float, max_wait_s: float) -> None:
    """Customer body radius and how long a robot waits for a blocked path to clear (usd_config.json)."""
    global _customer_radius_m, _max_wait_s
    _customer_radius_m, _max_wait_s = float(radius_m), float(max_wait_s)


def set_customers(positions) -> None:
    """Publish the customers' world (x, y). Only a real change bumps the version the robots re-plan on."""
    global _customers, _customers_version
    new = sorted((round(float(x), 2), round(float(y), 2)) for x, y in positions)
    if new != _customers:
        _customers, _customers_version = new, _customers_version + 1


def customers_version() -> int:
    return _customers_version


def max_wait_s() -> float:
    return _max_wait_s


class RobotNavMesh:
    """2D occupancy grid + A* path-planner for the robot."""

    def __init__(
        self,
        cell_size: float = 0.10,
        robot_radius: float = 0.3,
        floor_z: float = 0.1,
        scan_height: float = 0.30,
    ):
        """
        Args:
            cell_size: Size of each grid cell in scene units (meters).
            robot_radius: Robot bounding-circle radius in scene units (meters).
                          Used for C-Space inflation.
            floor_z: Z coordinate of the floor plane (Z-up store).
            scan_height: Only geometry between floor_z and floor_z + scan_height
                         is considered an obstacle.
        """
        self._cell_size = cell_size
        self._robot_radius = robot_radius
        self._floor_z = floor_z
        self._scan_height = scan_height

        # Grid data — populated by build_from_stage()
        self._grid: List[List[int]] = []
        self._width = 0   # columns (X axis)
        self._height = 0  # rows    (Y axis — store ground plane)
        self._origin_x = 0.0  # world X of grid column 0
        self._origin_y = 0.0  # world Y of grid row 0

        self._built = False
        # Extra blocked cells (customers) consulted by is_free() while plan() searches; empty otherwise.
        self._extra: frozenset = frozenset()
        self._cust_cache: Tuple = (None, frozenset())
        # Generation of the shared base grid this grid data was built in
        # (stamped by build_obstacles_only).
        self._base_generation: int = 0
        # Generation of the shared base grid this view was last adopted from
        # (0 = never adopted).  Used to detect stale views after a rebuild.
        self._adopted_generation: int = 0

    # ------------------------------------------------------------------
    # Build
    # ------------------------------------------------------------------

    def build_obstacles_only(
        self,
        obstacle_prims: Optional[List[str]] = None,
        bounds_min: Optional[Tuple[float, float]] = None,
        bounds_max: Optional[Tuple[float, float]] = None,
    ) -> bool:
        """
        Scan the USD stage and rasterize obstacles into the grid.

        This produces the *base* grid (FREE / OBSTACLE / NO_GO cells,
        **no** C-space inflation) and sets grid metadata.  It is intentionally
        separated from inflation so the expensive stage scan can be performed
        once and shared across robots of differing footprints — see
        :func:`get_robot_nav_mesh_for`.

        Args:
            obstacle_prims: Explicit list of prim paths to treat as obstacles.
                            If None, all Mesh / Xform children of /World that
                            intersect the scan slab are included.
            bounds_min: Optional (x_min, y_min) world bounds override.
            bounds_max: Optional (x_max, y_max) world bounds override.

        Returns True on success.  ``self._built`` is left False so the grid is
        not usable for pathfinding until inflation has been applied.

        Grid extents: explicit ``bounds_min/bounds_max`` args > ``nav_zones.json``
        ``bounds`` > ``/World/Floor`` bbox > ``/World`` bbox fallback.
        After obstacle rasterization, ``nav_zones.json`` no-go rectangles are
        rasterized on top (FREE → NO_GO only).
        """
        try:
            import omni.usd
            from pxr import Usd, UsdGeom, Gf

            stage = omni.usd.get_context().get_stage()
            if not stage:
                carb.log_error("[RobotNavMesh] No stage available")
                return False

            zones = _load_nav_zones()

            # --- Collect obstacle bounding boxes ---
            boxes: List[Tuple[str, float, float, float, float]] = []  # (path, x_min, y_min, x_max, y_max)

            if obstacle_prims:
                prims = [stage.GetPrimAtPath(p) for p in obstacle_prims]
                prims = [p for p in prims if p and p.IsValid()]
            else:
                prims = self._collect_obstacle_prims(stage)

            z_lo = self._floor_z
            z_hi = self._floor_z + self._scan_height

            for prim in prims:
                bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
                bbox = bbox_cache.ComputeWorldBound(prim)
                rng = bbox.ComputeAlignedRange()
                if rng.IsEmpty():
                    continue

                lo = rng.GetMin()
                hi = rng.GetMax()

                # Filter by height slab (Z-up)
                if hi[2] < z_lo or lo[2] > z_hi:
                    continue

                area = (hi[0] - lo[0]) * (hi[1] - lo[1])
                
                # Warn if the bounding box is huge, indicating a likely broken wall mesh
                if area > _LARGE_AABB_WARNING_M2:
                    carb.log_warn(
                        f"[RobotNavMesh] Suspect AABB size: '{prim.GetPath()}' has an area of {area:.1f} m². "
                        f"If this blocks the nav mesh improperly, add it to `skip_broken_wall_meshes`."
                    )

                # Ground plane is X,Y
                boxes.append((str(prim.GetPath()), lo[0], lo[1], hi[0], hi[1]))

            if not boxes:
                carb.log_warn("[RobotNavMesh] No obstacle geometry found — grid will be fully free")

            # --- Determine grid extents ---
            if not (bounds_min and bounds_max) and zones.get("bounds"):
                zx_min, zy_min, zx_max, zy_max = zones["bounds"]
                bounds_min = (zx_min, zy_min)
                bounds_max = (zx_max, zy_max)
                carb.log_info(
                    f"[RobotNavMesh] Using nav_zones.json bounds: "
                    f"({zx_min},{zy_min})-({zx_max},{zy_max})"
                )

            if bounds_min and bounds_max:
                world_x_min, world_y_min = bounds_min
                world_x_max, world_y_max = bounds_max
            else:
                # Try /World/Floor first — its XY bbox defines the drivable area
                floor_prim = stage.GetPrimAtPath("/World/Floor")
                if not (floor_prim and floor_prim.IsValid()):
                    floor_prim = stage.GetPrimAtPath("/World/floor")
                    
                pad = max(2.0, self._robot_radius * 2)  # Generous global padding
                if floor_prim and floor_prim.IsValid():
                    bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
                    bbox = bbox_cache.ComputeWorldBound(floor_prim)
                    rng = bbox.ComputeAlignedRange()
                    lo = rng.GetMin()
                    hi = rng.GetMax()
                    world_x_min = lo[0] - pad
                    world_y_min = lo[1] - pad
                    world_x_max = hi[0] + pad
                    world_y_max = hi[1] + pad
                    carb.log_info(
                        f"[RobotNavMesh] Using Floor bounds: "
                        f"({world_x_min:.0f},{world_y_min:.0f})-({world_x_max:.0f},{world_y_max:.0f})"
                    )
                else:
                    # Fallback: auto-detect from /World root bbox
                    root = stage.GetPrimAtPath("/World")
                    if root and root.IsValid():
                        bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
                        bbox = bbox_cache.ComputeWorldBound(root)
                        rng = bbox.ComputeAlignedRange()
                        lo = rng.GetMin()
                        hi = rng.GetMax()
                        world_x_min = lo[0] - pad
                        world_y_min = lo[1] - pad
                        world_x_max = hi[0] + pad
                        world_y_max = hi[1] + pad
                    else:
                        world_x_min, world_y_min = -10.0, -10.0
                        world_x_max, world_y_max = 20.0, 20.0

            self._origin_x = world_x_min
            self._origin_y = world_y_min
            self._width = max(1, int(math.ceil((world_x_max - world_x_min) / self._cell_size)))
            self._height = max(1, int(math.ceil((world_y_max - world_y_min) / self._cell_size)))

            carb.log_info(
                f"[RobotNavMesh] Grid: {self._width}x{self._height} cells, "
                f"cell_size={self._cell_size}, world=({world_x_min:.0f},{world_y_min:.0f})-"
                f"({world_x_max:.0f},{world_y_max:.0f})"
            )

            # --- Rasterize obstacles ---
            self._grid = [[FREE] * self._width for _ in range(self._height)]

            for prim_path, bx_min, by_min, bx_max, by_max in boxes:
                # Use math.floor for min and math.ceil for max to ensure we don't bleed extra cells
                c_min = max(0, int(math.floor((bx_min - self._origin_x) / self._cell_size)))
                c_max = min(self._width - 1, max(0, int(math.ceil((bx_max - self._origin_x) / self._cell_size)) - 1))
                r_min = max(0, int(math.floor((by_min - self._origin_y) / self._cell_size)))
                r_max = min(self._height - 1, max(0, int(math.ceil((by_max - self._origin_y) / self._cell_size)) - 1))
                
                for r in range(r_min, r_max + 1):
                    for c in range(c_min, c_max + 1):
                        self._grid[r][c] = OBSTACLE

            # --- Diagnostics: biggest obstacle AABBs + coverage ---
            grid_area = self._width * self._height
            obstacle_cells = sum(
                1 for r in range(self._height) for c in range(self._width)
                if self._grid[r][c] == OBSTACLE
            )
            if grid_area > 0:
                carb.log_info(
                    f"[RobotNavMesh] Obstacle base grid rasterized: "
                    f"{self._width}x{self._height} cells, "
                    f"obstacle coverage {100.0 * obstacle_cells / grid_area:.1f}% (pre-inflation)"
                )
            
            top_boxes = sorted(
                (
                    ((bx_max - bx_min) * (by_max - by_min), prim_path, (bx_min, by_min, bx_max, by_max))
                    for prim_path, bx_min, by_min, bx_max, by_max in boxes
                ),
                key=lambda item: item[0],
                reverse=True,
            )[:10]
            if top_boxes:
                scene_area = max((world_x_max - world_x_min) * (world_y_max - world_y_min), 1e-9)
                carb.log_info("[RobotNavMesh] Top 10 obstacle AABBs by area:")
                for area, p, (bx_min, by_min, bx_max, by_max) in top_boxes:
                    share = 100.0 * area / scene_area
                    carb.log_info(
                        f"    {p}: ({bx_min:.1f},{by_min:.1f})-({bx_max:.1f},{by_max:.1f}) "
                        f"area={area:.0f} m² ({share:.1f}% of scene)"
                    )
                    if share > 25.0:
                        carb.log_warn(
                            f"[RobotNavMesh] Suspect giant AABB: {p} covers {share:.1f}% of "
                            f"the scene — consider adding it to skip_broken_wall_meshes"
                        )

            # --- Rasterize no-go zones (nav_zones.json) ---
            for zone in zones.get("no_go", []):
                try:
                    zx_min, zy_min = zone["x_min"], zone["y_min"]
                    zx_max, zy_max = zone["x_max"], zone["y_max"]
                except (KeyError, TypeError):
                    carb.log_warn(f"[RobotNavMesh] Malformed no-go zone skipped: {zone}")
                    continue
                
                c_min = max(0, int(math.floor((zx_min - self._origin_x) / self._cell_size)))
                c_max = min(self._width - 1, max(0, int(math.ceil((zx_max - self._origin_x) / self._cell_size)) - 1))
                r_min = max(0, int(math.floor((zy_min - self._origin_y) / self._cell_size)))
                r_max = min(self._height - 1, max(0, int(math.ceil((zy_max - self._origin_y) / self._cell_size)) - 1))
                
                if c_min > c_max or r_min > r_max:
                    carb.log_warn(f"[RobotNavMesh] No-go zone '{zone.get('name')}' is outside grid bounds")
                    continue
                
                zone_cells = 0
                for r in range(r_min, r_max + 1):
                    for c in range(c_min, c_max + 1):
                        # Never overwrite physical obstacles — only restrict free floor.
                        if self._grid[r][c] == FREE:
                            self._grid[r][c] = NO_GO
                            zone_cells += 1
                zone_name = zone.get("name") or "?"
                carb.log_info(
                    f"[RobotNavMesh] No-go zone '{zone_name}' rasterized: "
                    f"{zone_cells} cells ({zx_min},{zy_min})-({zx_max},{zy_max})"
                )

            self._base_generation = current_base_generation()
            # A self-built grid is current with the generation it was built in.
            self._adopted_generation = self._base_generation
            return True

        except Exception as e:
            carb.log_error(f"[RobotNavMesh] build_obstacles_only failed: {e}")
            import traceback
            carb.log_error(traceback.format_exc())
            return False

    def apply_inflation(self) -> bool:
        """
        Apply C-space inflation for ``self._robot_radius`` to the base grid and
        mark the grid as built (pathfinding-ready).

        Must be called after :meth:`build_obstacles_only` (or
        :meth:`_adopt_base_grid`).  Idempotent — re-running on an already
        inflated grid is safe because inflation only ever promotes FREE cells.
        """
        if not self._grid:
            carb.log_error("[RobotNavMesh] apply_inflation called before obstacles were rasterized")
            return False

        # --- C-Space inflation ---
        inflate_cells = int(math.ceil(self._robot_radius / self._cell_size))
        if inflate_cells > 0:
            self._inflate(inflate_cells)

        self._built = True
        obstacle_count = sum(
            1 for r in range(self._height)
            for c in range(self._width)
            if self._grid[r][c] == OBSTACLE
        )
        inflated_count = sum(
            1 for r in range(self._height)
            for c in range(self._width)
            if self._grid[r][c] == INFLATED
        )
        no_go_count = sum(
            1 for r in range(self._height)
            for c in range(self._width)
            if self._grid[r][c] == NO_GO
        )
        carb.log_info(
            f"[RobotNavMesh] Inflation applied (radius={self._robot_radius}). "
            f"Obstacles: {obstacle_count}, inflated: {inflated_count}, "
            f"no-go: {no_go_count} / {self._width * self._height} cells"
        )
        self.dump_grid_to_txt()
        return True

    def build_from_stage(
        self,
        obstacle_prims: Optional[List[str]] = None,
        bounds_min: Optional[Tuple[float, float]] = None,
        bounds_max: Optional[Tuple[float, float]] = None,
    ) -> bool:
        """
        Scan the stage and build a fully-inflated, pathfinding-ready grid.

        Convenience wrapper: :meth:`build_obstacles_only` + :meth:`apply_inflation`.
        Kept for callers that want a single self-contained robot (no fleet).
        """
        if not self.build_obstacles_only(
            obstacle_prims=obstacle_prims,
            bounds_min=bounds_min,
            bounds_max=bounds_max,
        ):
            return False
        return self.apply_inflation()

    def _adopt_base_grid(self, base: "RobotNavMesh") -> None:
        """Copy metadata + base (pre-inflation) obstacle cells from *base*.

        Used by :func:`get_robot_nav_mesh_for` so each per-robot view shares the
        expensive stage scan with the others.  The caller applies its own
        inflation afterwards.
        """
        self._cell_size = base._cell_size
        # Note: deliberately NOT copying base._robot_radius — the base grid is
        # built with whichever robot triggered the first scan, but each view
        # must inflate with its *own* footprint.
        self._floor_z = base._floor_z
        self._scan_height = base._scan_height
        self._width = base._width
        self._height = base._height
        self._origin_x = base._origin_x
        self._origin_y = base._origin_y
        self._adopted_generation = base._base_generation
        # Copy OBSTACLE and NO_GO cells; treat everything else as FREE so this
        # view can apply its own (possibly different) inflation.
        self._grid = [
            [
                OBSTACLE if base._grid[r][c] == OBSTACLE
                else NO_GO if base._grid[r][c] == NO_GO
                else FREE
                for c in range(base._width)
            ]
            for r in range(base._height)
        ]

    def sync_from_stage(self) -> bool:
        """
        (Re-)scan the shared stage base grid and adopt it into this view.

        Performs the expensive obstacle scan (once per stage, shared across
        robots) then re-applies this robot's inflation.  Used both for the
        explicit "Build Nav Mesh" action and lazily before pathfinding.
        """
        base = _ensure_base_grid(
            cell_size=self._cell_size,
            robot_radius=self._robot_radius,
        )
        if base is None:
            carb.log_error(f"[RobotNavMesh] Cannot sync view — stage scan failed")
            return False
        self._adopt_base_grid(base)
        return self.apply_inflation()

    def _collect_obstacle_prims(self, stage):
        """Collect prims under /World that are likely physical obstacles."""
        from pxr import UsdGeom
        import carb

        result = []
        world = stage.GetPrimAtPath("/World")
        if not world or not world.IsValid():
            return result

        # Folders we want to completely ignore
        skip_prefixes = (
            "/World/Camera", "/World/Light", "/World/Robots",
            "/World/Prototypes", "/World/Floor", "/World/floor", 
            "/World/SurroundingArea", "/World/Cars", "/World/Customers"  # customers: dynamic, see set_customers
        )
        
        # Broken meshes that are split across the store which leads to gigantic bounding boxes 
        # that mess up the free space calculation.
        skip_broken_wall_meshes = (
            "/World/_dstore/wall_02/Mesh_215", 
            "/World/_dstore/Screen/Mesh_203", 
            "/World/_dstore/Shelves_L_01/Mesh_204", 
            "/World/_dstore/wall_01/Mesh_214", 
            "/World/_dstore/wall_02/Mesh_215", 
            "/World/_dstore/wall_03/Mesh_216", 
            "/World/_dstore/wall_03/Mesh_216_edited", 
            "/World/_dstore/ceiling/Mesh_217", 
            "/World/_dstore/Shelves_m_01/Mesh_232", 
            "/World/_dstore/UI_panel02/Mesh_245", 
            "/World/_dstore/Small_Shelves002/Mesh_263", 
            "/World/_dstore/candy_ZB_B_01/Mesh_316", 
            "/World/_dstore/Store_Shelf/Shelves_L_01/Mesh_204", 
            "/World/_dstore/Store_Shelf/Shelves_m_01/Mesh_232",
            "/World/Warehouse/WarehouseEntrance/Wall_East_Top",
            "/World/Warehouse/WarehouseEntrance/Wall_East_Lintel",
            "/World/Warehouse/WarehouseEntrance/Wall_East_Bottom",
        )
        skip_prefixes += skip_broken_wall_meshes
        
        def traverse_and_collect(prim):
            path_str = str(prim.GetPath())

            # 1. PRUNE: If the path starts with a skipped folder, return immediately.
            if any(path_str.startswith(s) for s in skip_prefixes):
                return

            # 2. COLLECT: If it is a mesh, add it to our obstacle list
            if prim.IsA(UsdGeom.Mesh):
                result.append(prim)

            # 3. DIG DEEPER: Recursively call this function on all children
            for child in prim.GetChildren():
                traverse_and_collect(child)

        # Kick off the scan starting at the /World root
        traverse_and_collect(world)

        carb.log_info(f"[RobotNavMesh] Collected {len(result)} obstacle prims")
        return result

    def _inflate(self, cells: int) -> None:
        """Expand obstacles by `cells` in all directions (C-Space inflation)."""
        if cells <= 0:
            return

        # Collect all obstacle cell positions first
        # (NO_GO counts too: the robot *body* must stay out of restricted areas)
        obstacles: List[Tuple[int, int]] = []
        for r in range(self._height):
            for c in range(self._width):
                if self._grid[r][c] in (OBSTACLE, NO_GO):
                    obstacles.append((r, c))

        # Mark neighbours as INFLATED
        for r, c in obstacles:
            for dr in range(-cells, cells + 1):
                for dc in range(-cells, cells + 1):
                    nr, nc = r + dr, c + dc
                    if 0 <= nr < self._height and 0 <= nc < self._width:
                        if self._grid[nr][nc] == FREE:
                            # Use circular inflation (Euclidean distance)
                            if dr * dr + dc * dc <= cells * cells:
                                self._grid[nr][nc] = INFLATED

    # ------------------------------------------------------------------
    # Coordinate conversion
    # ------------------------------------------------------------------

    def world_to_grid(self, wx: float, wy: float) -> Tuple[int, int]:
        """Convert world (X, Y) → grid (col, row)."""
        c = int(math.floor((wx - self._origin_x) / self._cell_size))
        r = int(math.floor((wy - self._origin_y) / self._cell_size))
        c = max(0, min(self._width - 1, c))
        r = max(0, min(self._height - 1, r))
        return c, r

    def grid_to_world(self, col: int, row: int) -> Tuple[float, float]:
        """Convert grid (col, row) → world (X, Y) at cell centre."""
        wx = self._origin_x + (col + 0.5) * self._cell_size
        wy = self._origin_y + (row + 0.5) * self._cell_size
        return wx, wy

    def is_free(self, col: int, row: int) -> bool:
        """Return True if the cell is traversable."""
        if 0 <= row < self._height and 0 <= col < self._width:
            return self._grid[row][col] == FREE and (col, row) not in self._extra
        return False

    def cell_state_at(self, wx: float, wy: float) -> Optional[int]:
        """Return the cell state (FREE/OBSTACLE/INFLATED/NO_GO) at world (x, y).

        Returns None if the point is outside the grid.
        """
        if not self._grid:
            return None
        c, r = self.world_to_grid(wx, wy)
        # world_to_grid clamps into range, so check the unclamped value instead
        # to report out-of-grid points as out of grid.
        uc = int(math.floor((wx - self._origin_x) / self._cell_size))
        ur = int(math.floor((wy - self._origin_y) / self._cell_size))
        if not (0 <= uc < self._width and 0 <= ur < self._height):
            return None
        return self._grid[r][c]

    def is_no_go(self, wx: float, wy: float) -> bool:
        """Return True if the world point falls inside a no-go zone."""
        return self.cell_state_at(wx, wy) == NO_GO

    @property
    def is_built(self) -> bool:
        return self._built

    # ------------------------------------------------------------------
    # A* Path-finding
    # ------------------------------------------------------------------

    def _customer_cells(self) -> frozenset:
        """Cells a robot centre must stay out of: a disc of (customer + robot radius) around every customer."""
        key = (_customers_version, _customer_radius_m, self._robot_radius, self._cell_size, self._origin_x, self._origin_y)
        if self._cust_cache[0] != key:
            n = int(math.ceil((_customer_radius_m + self._robot_radius) / self._cell_size - 1e-9))
            cells = set()
            for x, y in _customers:
                c0, r0 = self.world_to_grid(x, y)
                cells.update(
                    (c0 + dc, r0 + dr) for dr in range(-n, n + 1) for dc in range(-n, n + 1) if dc * dc + dr * dr <= n * n
                )
            self._cust_cache = (key, frozenset(cells))
        return self._cust_cache[1]

    def customer_in_the_way(self, x1: float, y1: float, x2: float, y2: float) -> bool:
        """True if a customer stands on the straight leg (x1, y1) -> (x2, y2). One already touching the start is
        ignored (let the robot drive away instead of deadlocking). The planner's discs are rounded up to whole cells,
        so one cell of slack keeps a leg that merely grazes a disc from counting as blocked."""
        reach = _customer_radius_m + self._robot_radius - self._cell_size
        dx, dy = x2 - x1, y2 - y1
        length2 = dx * dx + dy * dy
        for cx, cy in _customers:
            if math.hypot(cx - x1, cy - y1) < reach:
                continue
            t = 0.0 if length2 == 0 else max(0.0, min(1.0, ((cx - x1) * dx + (cy - y1) * dy) / length2))
            if math.hypot(cx - (x1 + t * dx), cy - (y1 + t * dy)) < reach:
                return True
        return False

    def plan(self, start_world: Tuple[float, float], goal_world: Tuple[float, float]):
        """Plan around the static map and the current customers. -> (path, status):
          "ok"               path to the goal.
          "customer_blocked" the goal is reachable once customers leave: path to the closest reachable point.
          "unreachable"      no route even without customers (path is None): a map / no-go problem, waiting won't help.
        """
        if not self._built and not self.sync_from_stage():
            return None, "unreachable"
        self._extra = frozenset()
        static = self.find_path(start_world, goal_world)
        if static is None or math.dist(static[-1], goal_world) > GOAL_SNAP_TOL_M:
            return None, "unreachable"
        cells = self._customer_cells()
        if not cells:
            return static, "ok"
        goal_cell = self._nearest_free(*self.world_to_grid(*goal_world))
        try:
            self._extra = cells
            path = None if goal_cell in cells else self.find_path(start_world, goal_world)  # customer on the goal spot
            if path is not None:
                return path, "ok"
            return self._toward(start_world, goal_cell), "customer_blocked"
        finally:
            self._extra = frozenset()

    def _toward(self, start_world: Tuple[float, float], goal_cell: Tuple[int, int]) -> List[Tuple[float, float]]:
        """Path to the reachable cell (customers blocked) that is closest to goal_cell; [start] if already there."""
        sc, sr = self._nearest_free(*self.world_to_grid(*start_world))
        if sc is None:
            return [start_world]
        gc, gr = goal_cell
        best, best_d = (sc, sr), (sc - gc) ** 2 + (sr - gr) ** 2
        seen, queue = {(sc, sr)}, deque([(sc, sr)])
        while queue:
            c, r = queue.popleft()
            d = (c - gc) ** 2 + (r - gr) ** 2
            if d < best_d:
                best, best_d = (c, r), d
            for nc, nr in ((c + 1, r), (c - 1, r), (c, r + 1), (c, r - 1)):
                if (nc, nr) not in seen and self.is_free(nc, nr):
                    seen.add((nc, nr))
                    queue.append((nc, nr))
        return self.find_path(start_world, self.grid_to_world(*best)) or [start_world]

    def find_path(
        self,
        start_world: Tuple[float, float],
        goal_world: Tuple[float, float],
    ) -> Optional[List[Tuple[float, float]]]:
        """
        Find the shortest path between two world (X, Y) coordinates.

        Uses A* on the 4-connected grid (robot moves in straight lines only).
        Returns a list of world (X, Y) waypoints, or None if no path exists.
        """
        if not self._built:
            carb.log_info("[RobotNavMesh] Grid not built — lazily syncing from stage")
            if not self.sync_from_stage():
                carb.log_error("[RobotNavMesh] Lazy sync_from_stage() failed")
                return None

        sc, sr = self.world_to_grid(*start_world)
        gc, gr = self.world_to_grid(*goal_world)

        # Snap start/goal to nearest free cell if they're in an obstacle
        sc, sr = self._nearest_free(sc, sr)
        gc, gr = self._nearest_free(gc, gr)

        if sc is None or gc is None:
            carb.log_warn("[RobotNavMesh] Start or goal in unreachable area")
            return None

        # A* (4-connected: up, down, left, right — straight moves only)
        open_set: List[Tuple[float, int, int]] = []  # (f_score, col, row)
        heapq.heappush(open_set, (0.0, sc, sr))

        came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
        g_score: Dict[Tuple[int, int], float] = {(sc, sr): 0.0}

        directions = [(0, 1), (0, -1), (1, 0), (-1, 0)]  # 4-connected

        while open_set:
            _, cc, cr = heapq.heappop(open_set)

            if (cc, cr) == (gc, gr):
                # Reconstruct path
                path_grid = [(gc, gr)]
                node = (gc, gr)
                while node in came_from:
                    node = came_from[node]
                    path_grid.append(node)
                path_grid.reverse()

                # Convert to world coords and simplify (remove collinear points)
                path_world = [self.grid_to_world(c, r) for c, r in path_grid]
                path_world = self._simplify_path(path_world)
                return path_world

            for dc, dr in directions:
                nc, nr = cc + dc, cr + dr
                if not self.is_free(nc, nr):
                    continue

                tentative_g = g_score[(cc, cr)] + 1.0
                if tentative_g < g_score.get((nc, nr), float("inf")):
                    came_from[(nc, nr)] = (cc, cr)
                    g_score[(nc, nr)] = tentative_g
                    f = tentative_g + abs(nc - gc) + abs(nr - gr)  # Manhattan heuristic
                    heapq.heappush(open_set, (f, nc, nr))

        carb.log_warn("[RobotNavMesh] No path found")
        return None

    def _nearest_free(self, col: int, row: int, max_search: int = 20) -> Tuple[Optional[int], Optional[int]]:
        """Find nearest free cell using BFS spiral from (col, row)."""
        if self.is_free(col, row):
            return col, row

        visited = set()
        queue = deque([(col, row, 0)])
        visited.add((col, row))

        while queue:
            c, r, dist = queue.popleft()
            if dist > max_search:
                break
            if self.is_free(c, r):
                return c, r
            for dc, dr in [(0, 1), (0, -1), (1, 0), (-1, 0)]:
                nc, nr = c + dc, r + dr
                if (nc, nr) not in visited and 0 <= nr < self._height and 0 <= nc < self._width:
                    visited.add((nc, nr))
                    queue.append((nc, nr, dist + 1))

        return None, None

    def _simplify_path(self, path: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
        """Collapse A* staircase segments into clean L-shaped turns.

        Instead of many tiny axis-aligned zigzags, finds the farthest point
        reachable via an L-shape (drive X then Y, or Y then X) where both
        legs are fully obstacle-free.  Result: the robot makes a small number
        of 90° turns instead of dozens of staircase steps.
        """
        if len(path) <= 2:
            return path

        smoothed = [path[0]]
        anchor = 0

        while anchor < len(path) - 1:
            # Greedily find the farthest point reachable via an L-shape
            best = anchor + 1
            best_corner = None

            for candidate in range(len(path) - 1, anchor + 1, -1):
                corner = self._find_l_shape(path[anchor], path[candidate])
                if corner is not None:
                    best = candidate
                    best_corner = corner
                    break

            if best_corner is not None:
                ax, ay = path[anchor]
                cx, cy = best_corner
                bx, by = path[best]
                # Only insert corner if it's actually a turn (not collinear)
                if not (abs(cx - ax) < 0.01 and abs(cx - bx) < 0.01) and \
                   not (abs(cy - ay) < 0.01 and abs(cy - by) < 0.01):
                    smoothed.append(best_corner)
            smoothed.append(path[best])
            anchor = best

        return smoothed

    def _find_l_shape(
        self, p1: Tuple[float, float], p2: Tuple[float, float]
    ) -> Optional[Tuple[float, float]]:
        """Check if p1→p2 is reachable via an L-shaped axis-aligned path.

        Tries two options:
          A) Go X first: p1 → (p2.x, p1.y) → p2
          B) Go Y first: p1 → (p1.x, p2.y) → p2

        Returns the corner point if either option has both legs free,
        or None if neither works.  Prefers the option with shorter total
        distance (they're equal for L-shapes, so prefer whichever is free).
        """
        x1, y1 = p1
        x2, y2 = p2

        # Option A: X first, then Y — corner at (x2, y1)
        corner_a = (x2, y1)
        if self._axis_line_free(x1, y1, x2, y1) and self._axis_line_free(x2, y1, x2, y2):
            return corner_a

        # Option B: Y first, then X — corner at (x1, y2)
        corner_b = (x1, y2)
        if self._axis_line_free(x1, y1, x1, y2) and self._axis_line_free(x1, y2, x2, y2):
            return corner_b

        return None

    def _axis_line_free(
        self, x1: float, y1: float, x2: float, y2: float
    ) -> bool:
        """Check if an axis-aligned line between two world points is obstacle-free."""
        c1, r1 = self.world_to_grid(x1, y1)
        c2, r2 = self.world_to_grid(x2, y2)

        if c1 == c2:
            # Vertical line (same column, varying row)
            lo, hi = (min(r1, r2), max(r1, r2))
            for r in range(lo, hi + 1):
                if not self.is_free(c1, r):
                    return False
        else:
            # Horizontal line (same row, varying column)
            lo, hi = (min(c1, c2), max(c1, c2))
            for c in range(lo, hi + 1):
                if not self.is_free(c, r1):
                    return False
        return True

    # ------------------------------------------------------------------
    # Debug / introspection
    # ------------------------------------------------------------------

    def get_grid_info(self) -> Dict:
        """Return grid metadata for debugging."""
        if not self._built:
            return {"built": False}

        total = self._width * self._height
        obstacle_count = sum(1 for r in self._grid for c in r if c == OBSTACLE)
        inflated_count = sum(1 for r in self._grid for c in r if c == INFLATED)
        no_go_count = sum(1 for r in self._grid for c in r if c == NO_GO)
        free_count = total - obstacle_count - inflated_count - no_go_count

        return {
            "built": True,
            "width": self._width,
            "height": self._height,
            "cell_size": self._cell_size,
            "robot_radius": self._robot_radius,
            "origin": [self._origin_x, self._origin_y],
            "total_cells": total,
            "obstacle_cells": obstacle_count,
            "inflated_cells": inflated_count,
            "no_go_cells": no_go_count,
            "free_cells": free_count,
        }

    def get_grid_data(self) -> Optional[Dict]:
        """Return the grid for visualization as a flat string.

        Each cell is encoded as a single character ('0'=free, '1'=obstacle,
        '2'=inflated, '3'=no-go).  This keeps the payload well under the
        WebRTC 64 KB message limit even for large grids.
        """
        if not self._built:
            return None

        # Downsample so the grid stays manageable (max ~80 cells per side)
        step = max(1, max(self._width, self._height) // 80)
        chars = []
        out_h = 0
        out_w = 0
        for r in range(0, self._height, step):
            row_w = 0
            for c in range(0, self._width, step):
                chars.append(str(self._grid[r][c]))
                row_w += 1
            out_w = row_w
            out_h += 1

        return {
            "flat": ''.join(chars),
            "width": out_w,
            "height": out_h,
            "cell_size": self._cell_size * step,
            "origin_x": self._origin_x,
            "origin_y": self._origin_y,
            "step": step,
        }

    def dump_grid_to_txt(self, filename="nav_grid_debug.txt"):
        """Dumps the full un-downsampled grid to a text file for debugging."""
        if not self._grid:
            return

        # Map state integers to high-contrast ASCII characters
        char_map = {
            FREE: ".",       # Empty space
            OBSTACLE: "█",   # Solid physical obstacle
            INFLATED: "▒",   # C-space inflation buffer
            NO_GO: "X"       # Restricted area
        }

        # Save it right next to the python script
        out_path = Path(__file__).parent / filename
        
        try:
            with open(out_path, "w", encoding="utf-8") as f:
                for r in range(self._height):
                    row_str = "".join(char_map.get(cell, "?") for cell in self._grid[r])
                    f.write(row_str + "\n")
            carb.log_warn(f"[RobotNavMesh] Successfully dumped full grid to {out_path}")
        except Exception as e:
            carb.log_warn(f"[RobotNavMesh] Failed to dump grid: {e}")

# ---------------------------------------------------------------------------
# Multi-robot registry
#
# One *base* obstacle grid is scanned from the stage and shared by every robot.
# Each robot then owns a lightweight inflated view sized to its own footprint.
# If all robots share a radius the views are identical and only one grid is
# ever rasterized.
# ---------------------------------------------------------------------------

# Shared, pre-inflation obstacle grid (built once from the stage).
_base_nav_mesh: Optional[RobotNavMesh] = None

# Per-robot inflated views, keyed by robot_id.
_nav_meshes: Dict[str, RobotNavMesh] = {}

# Bumped on every base-grid (re)build.  Views carry the generation they were
# adopted from so callers can detect stale grids and re-sync.
_base_generation: int = 0


def current_base_generation() -> int:
    """Return the current shared base-grid generation counter."""
    return _base_generation


def _load_nav_zones() -> Dict:
    """Fresh-read nav_zones.json (bounds + no-go rectangles, in meters).

    No caching: the file is tiny and this only runs on stage scans, so a user
    edit + "Build Nav Mesh" click always takes effect on every entry path.
    Missing/invalid file → warn and return safe defaults (empty zones).
    """
    defaults: Dict = {"bounds": None, "no_go": []}
    try:
        with open(NAV_ZONES_PATH, "r") as f:
            data = json.load(f)
        if not isinstance(data, dict):
            raise ValueError("nav_zones.json must be a JSON object")

        bounds = data.get("bounds")
        if bounds is not None:
            try:
                bounds = (
                    float(bounds["x_min"]), float(bounds["y_min"]),
                    float(bounds["x_max"]), float(bounds["y_max"]),
                )
            except (KeyError, TypeError, ValueError):
                carb.log_warn(f"[RobotNavMesh] Malformed 'bounds' in nav_zones.json, ignoring")
                bounds = None

        no_go = data.get("no_go", [])
        if not isinstance(no_go, list):
            carb.log_warn("[RobotNavMesh] 'no_go' must be a list, ignoring")
            no_go = []

        result = {"bounds": bounds, "no_go": no_go}
        carb.log_info(
            f"[RobotNavMesh] Loaded nav zones: bounds={'yes' if bounds else 'default'}, "
            f"{len(no_go)} no-go rectangle(s)"
        )
        return result
    except FileNotFoundError:
        carb.log_warn(
            f"[RobotNavMesh] {NAV_ZONES_PATH.name} not found — using default bounds, no zones"
        )
    except Exception as e:
        carb.log_warn(f"[RobotNavMesh] Failed to load {NAV_ZONES_PATH.name}: {e}")
    return defaults


def _ensure_base_grid(
    cell_size: float = 0.10,
    robot_radius: float = 0.50,
) -> Optional[RobotNavMesh]:
    """Build (once) the shared obstacle base grid from the current stage."""
    global _base_nav_mesh
    
    # Only reuse the base grid if the resolution (cell_size) matches exactly
    if _base_nav_mesh is not None and math.isclose(_base_nav_mesh._cell_size, cell_size):
        return _base_nav_mesh
        
    base = RobotNavMesh(cell_size=cell_size, robot_radius=robot_radius)
    if not base.build_obstacles_only():
        carb.log_error("[RobotNavMesh] Failed to build shared obstacle base grid")
        return None
    _base_nav_mesh = base
    return base


def get_robot_nav_mesh_for(
    robot_id: str,
    cell_size: float = 0.10,
    robot_radius: float = 0.50,
) -> RobotNavMesh:
    """
    Get or create the nav-mesh *view* for *robot_id*.

    The view is shared-inflation-ready but **not** built yet: the expensive
    stage scan happens lazily on first use (``sync_from_stage`` / first
    pathfind) so creating the fleet at startup does not require a loaded
    stage.  Cached by ``robot_id`` so repeated calls are free.
    """
    mesh = _nav_meshes.get(robot_id)
    if mesh is not None and math.isclose(mesh._robot_radius, robot_radius):
        return mesh

    mesh = RobotNavMesh(cell_size=cell_size, robot_radius=robot_radius)
    _nav_meshes[robot_id] = mesh
    return mesh


def rebuild_nav_meshes() -> None:
    """Drop the shared base grid and all per-robot views (e.g. stage reload)."""
    global _base_nav_mesh, _base_generation
    _base_nav_mesh = None
    _nav_meshes.clear()
    _base_generation += 1


def rebuild_for(robot_id: str, cell_size: float = 0.10, robot_radius: float = 0.50) -> RobotNavMesh:
    """
    Force a fresh stage scan and return a newly-inflated view for *robot_id*.

    Used by the controller's "Build Nav Mesh" action (and after stage
    changes).  Invalidates the shared base grid, re-scans the stage once,
    and applies this robot's inflation.
    """
    global _base_nav_mesh, _base_generation
    _base_nav_mesh = None          # force a re-scan of the stage
    _base_generation += 1          # mark all previously-adopted views as stale
    _nav_meshes.pop(robot_id, None)
    mesh = get_robot_nav_mesh_for(robot_id, cell_size=cell_size, robot_radius=robot_radius)
    mesh.sync_from_stage()
    return mesh


# ---------------------------------------------------------------------------
# Backward-compatible single-robot accessor
# ---------------------------------------------------------------------------
_nav_mesh: Optional[RobotNavMesh] = None


def get_robot_nav_mesh(
    cell_size: float = 0.10,
    robot_radius: float = 0.50,
) -> RobotNavMesh:
    """
    Get or create a *single* navigation mesh (legacy single-robot API).

    Preserved for callers that do not go through the fleet.  For multi-robot
    use prefer :func:`get_robot_nav_mesh_for`.
    """
    global _nav_mesh
    if _nav_mesh is None:
        _nav_mesh = RobotNavMesh(cell_size=cell_size, robot_radius=robot_radius)
    return _nav_mesh