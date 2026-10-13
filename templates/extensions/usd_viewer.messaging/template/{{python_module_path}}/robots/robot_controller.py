"""
robot_controller.py — Orchestrator for the V1 Robot system.

Wires together:
  • RobotNavMesh    — 2D occupancy grid + A* pathfinding
  • RobotDriveController — event-stream state machine for movement
  • RobotCamera     — virtual camera snapshots

Exposes a single ``RobotController`` class consumed by the extension and
by ``CustomMessageManager`` for WebRTC messaging.

Robot prim: /World/Robots/create_3  (Clearpath Dingo)

Navigation positions and routes are read from the *existing*
``nav_presets.json`` / ``nav_routes.json`` used by the camera navigation
system, filtered to entries whose key starts with ``robot_``.
The ``rotation`` field ``[rx, ry, rz]`` stores Euler XYZ; ``rz`` is
the yaw (rotation around Z in the Z-up store).
"""

import json
from typing import Any, Callable, Dict, List, Optional

import asyncio

from anyio import Path
import carb

from .robot_nav_mesh import (
    RobotNavMesh,
    get_robot_nav_mesh_for,
    rebuild_for as rebuild_nav_mesh_for,
)
from .robot_drive_controller import (
    ROBOT_MOVE_SPEED,
    ROBOT_PRIM_PATH,
    ROBOT_TURN_SPEED,
    RobotDriveController,
    get_robot_drive_controller,
)
from .robot_camera import RobotCamera, get_robot_camera
from ..api_server import backend_url

# Prefix used to identify robot nav presets / routes
ROBOT_PREFIX = "robot_"

# Prefix for robot shelf analysis routes
ROBOT_SHELF_ANALYSIS_PREFIX = "robot_shelf_analysis_"

# Prefix for robot incident detection routes
ROBOT_INCIDENT_DETECTION_PREFIX = "robot_incident_detection_"

# Import robot from robot config
ROBOT_CONFIG_DATA = {}
current_dir = Path(__file__).parent
config_path = current_dir / 'robot_config.json'
try:
    with open(config_path, 'r') as file:
        ROBOT_CONFIG_DATA = json.load(file)
except Exception as e:
    carb.log_error(f"Failed to load robot_config.json: {e}")


def get_enabled_robot_ids() -> List[str]:
    """Return the robot ids marked ``enabled`` (or all, if the flag is absent)."""
    enabled = [k for k, v in ROBOT_CONFIG_DATA.items() if v.get("enabled", True)]
    return enabled if enabled else list(ROBOT_CONFIG_DATA.keys())


def resolve_robot_key(robot_id: Optional[str]) -> Optional[str]:
    """
    Map a robot id to its robot_config.json key (the prim name).

    Accepts the key itself or the entry's ``robot_id`` field (e.g.
    ``warehouse_robot`` -> ``ridgeback_franka``).  Returns None if unknown.
    """
    for key, cfg in ROBOT_CONFIG_DATA.items():
        if robot_id and robot_id in (key, cfg.get("robot_id")):
            return key
    return None


def get_primary_robot_id() -> Optional[str]:
    """
    Return the 'primary' robot id — the first enabled entry in robot_config.json.

    Used as the default target when a message omits ``robot_id`` (backward
    compatibility).  Returns None if the config is empty.
    """
    ids = get_enabled_robot_ids()
    return ids[0] if ids else None


# Legacy single-robot default (kept for import compatibility; prefer
# get_primary_robot_id()).  Falls back to the first configured robot.
ACTIVE_ROBOT = get_primary_robot_id()
if ACTIVE_ROBOT and ACTIVE_ROBOT in ROBOT_CONFIG_DATA:
    ACTIVE_ROBOT_CONFIG = ROBOT_CONFIG_DATA[ACTIVE_ROBOT]
    carb.log_info(f"Loaded robot config for primary robot '{ACTIVE_ROBOT}': {ACTIVE_ROBOT_CONFIG}")


class RobotController:
    """
    High-level robot API consumed by the messaging layer.

    Lifecycle:
        controller = RobotController()
        controller.initialize()   # builds nav mesh, starts drive loop
        ...
        controller.shutdown()
    """

    def __init__(self, robot_id: Optional[str] = None) -> None:
        # Resolve robot id (None -> primary; unknown -> first configured).
        if robot_id is None:
            robot_id = get_primary_robot_id()
        key = resolve_robot_key(robot_id)
        if key is None:
            fallback = list(ROBOT_CONFIG_DATA.keys())[0] if ROBOT_CONFIG_DATA else None
            if robot_id:
                carb.log_warn(f"[RobotController] '{robot_id}' not found. Falling back to '{fallback}'.")
            key = fallback
        robot_id = key
        if robot_id is None:
            carb.log_error("[RobotController] No robots configured in robot_config.json")

        self.robot_id = robot_id
        self.config = ROBOT_CONFIG_DATA[robot_id]

        carb.log_info(f"[RobotController] Created controller for robot_id='{self.robot_id}' config: {self.config}")

        # Navigation Mesh that represents the walkable area and obstacles for pathfinding
        self._nav_mesh: Optional[RobotNavMesh] = None
        # Drive controller that manages robot movement commands and state
        self._drive: Optional[RobotDriveController] = None
        # Robot camera for capturing frames and streaming
        self._camera: Optional[RobotCamera] = None

        # Robot navigation presets (robot_xxx)
        self._nav_positions: Dict[str, Dict[str, Any]] = {}
        # Robot routes (robot_xxx)
        self._routes: Dict[str, Dict[str, Any]] = {}

        # Status callback (pushed to frontend via messaging)
        self._on_status: Optional[Callable[[Dict[str, Any]], None]] = None

        # Sequential route navigation state
        self._route_queue: List[Dict[str, Any]] = []
        self._navigating_route: bool = False
        # True once the last navigate_route() gave up on an unreachable waypoint (reset by the next navigate_route)
        self.route_aborted: bool = False

        self._initialized = False

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def initialize(self, start_stream: bool = True) -> bool:
        """Build the nav mesh and start the drive controller loop.

        Set ``start_stream=False`` when the caller will start the camera
        stream itself (e.g. the fleet, which staggers stream starts).
        """
        if self._initialized:
            return True

        carb.log_info(f"[RobotController] Initializing robot '{self.robot_id}'...")

        robot_radius = float(self.config.get("robot_radius", 0.50))
        robot_prim_path = self.config.get("robot_prim_path", ROBOT_PRIM_PATH)

        # Nav mesh — shares the stage obstacle scan, inflated to this robot's
        # footprint.  Not built yet here (requires stage geometry); built on
        # first pathfind or via build_nav_mesh().
        self._nav_mesh = get_robot_nav_mesh_for(
            self.robot_id, cell_size=0.10, robot_radius=robot_radius
        )

        # Drive controller (per-robot instance with its own update subscription)
        self._drive = get_robot_drive_controller(
            robot_id=self.robot_id,
            robot_prim_path=robot_prim_path,
            robot_move_speed=self.config.get("robot_move_speed", ROBOT_MOVE_SPEED),
            robot_turn_speed=self.config.get("robot_turn_speed", ROBOT_TURN_SPEED),
            nav_mesh=self._nav_mesh,
        )
        self._drive.start()
        self._drive.set_on_arrive(self._on_robot_arrived)
        self._drive.set_on_status(self._on_drive_status)

        # Camera (per-robot instance with a uniquely-named offscreen render)
        self._camera = get_robot_camera(robot_id=self.robot_id, robot_prim_path=robot_prim_path)
        self._camera.configure_backend_stream(
            backend_url=backend_url(),
            fps=self.config.get("robot_stream_fps", 0.5),
            width=self.config.get("robot_stream_width", 300),
            height=self.config.get("robot_stream_height", 300),
            quality=self.config.get("robot_stream_quality", 60),
            robot_id=f"{self.robot_id}",
        )
        if start_stream:
            self._camera.start_backend_stream()

        # Load saved presets
        self._load_nav_positions()
        self._load_routes()

        self._initialized = True
        carb.log_info("[RobotController] Initialized successfully")
        return True

    def build_nav_mesh(self) -> Dict[str, Any]:
        """
        Build (or rebuild) the navigation mesh from the current stage.
        Should be called after the USD stage is fully loaded.
        Returns grid info dict.
        """
        robot_radius = float(self.config.get("robot_radius", 0.50))
        # Force a fresh stage scan for this robot (rescans the shared base grid).
        self._nav_mesh = rebuild_nav_mesh_for(
            self.robot_id, cell_size=0.10, robot_radius=robot_radius
        )
        # Keep the drive controller's lazily-resolved mesh in sync.
        if self._drive is not None:
            self._drive._nav_mesh = self._nav_mesh

        info = self._nav_mesh.get_grid_info()
        if self._nav_mesh.is_built:
            carb.log_info(f"[RobotController] Nav mesh built for '{self.robot_id}': {info}")
        else:
            carb.log_error(f"[RobotController] Nav mesh build failed for '{self.robot_id}'")
        return info

    def shutdown(self) -> None:
        """Stop the drive controller and clean up."""
        if self._camera:
            self._camera.stop_backend_stream()
        if self._drive:
            self._drive.shutdown()
        self._initialized = False
        carb.log_info("[RobotController] Shut down")

    def get_camera_stream_status(self) -> Dict[str, Any]:
        """Return camera stream status."""
        self._ensure_initialized()
        return self._camera.get_stream_status()
    
    def start_camera_stream(self, phase_offset: float = 0.0) -> Dict[str, Any]:
        """Start continuous robot camera streaming (per-robot on/off switch)."""
        self._ensure_initialized()
        self._camera.configure_backend_stream(
            backend_url=backend_url(),
            fps=self.config.get("robot_stream_fps", 0.5),
            width=self.config.get("robot_stream_width", 300),
            height=self.config.get("robot_stream_height", 300),
            quality=self.config.get("robot_stream_quality", 60),
            robot_id=f"{self.robot_id}",
            phase_offset=phase_offset,
        )
        self._camera.start_backend_stream()
        return {
            "ok": True,
            "stream": self._camera.get_stream_status(),
        }

    def stop_camera_stream(self) -> Dict[str, Any]:
        """Stop continuous robot camera streaming."""
        self._ensure_initialized()
        self._camera.stop_backend_stream()
        return {
            "ok": True,
            "stream": self._camera.get_stream_status(),
        }

    # ------------------------------------------------------------------
    # Status callbacks
    # ------------------------------------------------------------------

    def set_on_status(self, cb: Callable[[Dict[str, Any]], None]) -> None:
        """Set callback for status updates (pushed to frontend)."""
        self._on_status = cb

    def reset_wait(self) -> None:
        """New robot task: start a fresh customer-wait budget."""
        if self._drive:
            self._drive.reset_wait()

    @property
    def waited_s(self) -> float:
        return self._drive.waited_s if self._drive else 0.0

    @property
    def blocked_reason(self) -> str:
        """Why the last drive gave up: "" | "customer_blocked" | "unreachable"."""
        return self._drive.blocked_reason if self._drive else ""

    def _on_robot_arrived(self) -> None:
        if self._drive and self._drive.blocked_reason:  # the drive gave up: a route must not carry on to the next leg
            self._route_queue = []
            self._navigating_route = False
            self.route_aborted = True
        # Continue route navigation if waypoints remain
        if self._navigating_route and self._route_queue:
            self._navigate_next_route_wp()
            return
        self._navigating_route = False
        if self._on_status:
            pos = self._drive.get_position() if self._drive else None
            self._on_status({
                "robot_id": self.robot_id,
                "event": "arrived",
                "position": list(pos[:3]) if pos else None,
                "yaw": pos[3] if pos else None,
                "state": "idle",
            })

    def _on_drive_status(self, x: float, y: float, z: float, yaw: float, state: str) -> None:
        if self._on_status:
            self._on_status({
                "robot_id": self.robot_id,
                "event": "status",
                "position": [x, y, z],
                "yaw": yaw,
                "state": state,
            })

    # ------------------------------------------------------------------
    # Direct input navigation
    # ------------------------------------------------------------------

    def move_forward(self, distance: float = 0.50) -> Dict[str, Any]:
        self._ensure_initialized()
        self._drive.move_forward(distance)
        return {"ok": True, "command": "forward", "distance": distance}

    def move_backward(self, distance: float = 0.50) -> Dict[str, Any]:
        self._ensure_initialized()
        self._drive.move_backward(distance)
        return {"ok": True, "command": "backward", "distance": distance}

    def turn_left(self, degrees: float = 90.0) -> Dict[str, Any]:
        self._ensure_initialized()
        self._drive.turn_left(degrees)
        return {"ok": True, "command": "turn_left", "degrees": degrees}

    def turn_right(self, degrees: float = 90.0) -> Dict[str, Any]:
        self._ensure_initialized()
        self._drive.turn_right(degrees)
        return {"ok": True, "command": "turn_right", "degrees": degrees}

    def stop(self) -> Dict[str, Any]:
        self._ensure_initialized()
        self._route_queue = []
        self._navigating_route = False
        self._drive.stop()
        return {"ok": True, "command": "stop"}

    def reset(self) -> Dict[str, Any]:
        """Stop the robot and teleport it back to its initial position."""
        self._ensure_initialized()
        self._route_queue = []
        self._navigating_route = False
        ok = self._drive.reset_position()
        return {"ok": ok, "command": "reset"}

    # ------------------------------------------------------------------
    # Coordinate / point navigation
    # ------------------------------------------------------------------

    def navigate_to_point(self, name: str) -> Dict[str, Any]:
        """Navigate to a named robot_* nav point."""
        self._ensure_initialized()
        # Cancel any in-progress route navigation
        self._route_queue = []
        self._navigating_route = False

        key = name.lower().strip().replace(" ", "_")
        if key not in self._nav_positions:
            return {"ok": False, "error": f"Unknown nav point: {key}"}

        point = self._nav_positions[key]
        loc = point["location"]
        yaw = point.get("yaw", None)
        # Ground plane is X,Y (indices 0, 1)
        ok = self._drive.navigate_to(loc[0], loc[1], target_yaw=yaw)
        return {"ok": ok, "destination": key}

    def navigate_to_coords(self, x: float, y: float, yaw: Optional[float] = None) -> Dict[str, Any]:
        """Navigate to arbitrary world coordinates on the XY ground plane."""
        self._ensure_initialized()
        self._route_queue = []
        self._navigating_route = False
        ok = self._drive.navigate_to(x, y, target_yaw=yaw)
        return {"ok": ok, "target": [x, y], "yaw": yaw}

    def return_to_base(self) -> Dict[str, Any]:
        """Navigate to the base of the robot"""
        self._ensure_initialized()
        # Rebuild the nav_mesh to avoid hitting trash (TODO Should be removed in the future since not applicable in reality)
        self.build_nav_mesh()
        self._route_queue = []
        self._navigating_route = False
        
        x, y, init_yaw = self._drive.get_base_position()
        carb.log_error(f"init_yaw: {init_yaw}")
        ok = self._drive.navigate_to(x, y, init_yaw)
        return {"ok": ok, "target": [x, y], "yaw": init_yaw}
    # ------------------------------------------------------------------
    # Route navigation
    # ------------------------------------------------------------------

    def navigate_route(self, route_name: str) -> Dict[str, Any]:
        """Execute a robot route (sequential waypoints)."""
        self._ensure_initialized()
        key = route_name.lower().strip().replace(" ", "_")
        if key not in self._routes:
            return {"ok": False, "error": f"Unknown route: {key}"}

        route = self._routes[key]
        waypoints = route.get("waypoints", [])
        if not waypoints:
            return {"ok": False, "error": "Route has no waypoints"}

        # Store waypoints and navigate to the first one.
        # Subsequent waypoints are triggered sequentially in _on_robot_arrived.
        self._route_queue = list(waypoints)
        self._navigating_route = True
        self.route_aborted = False
        self._navigate_next_route_wp()

        return {"ok": True, "route": key, "waypoint_count": len(waypoints)}

    def _navigate_next_route_wp(self) -> None:
        """Pop the next route waypoint and navigate to it."""
        if not self._route_queue:
            self._navigating_route = False
            return
        wp = self._route_queue.pop(0)
        loc = wp["location"]
        yaw = wp.get("yaw", None)
        carb.log_info(
            f"[RobotController] Route: navigating to waypoint "
            f"({loc[0]:.0f}, {loc[1]:.0f}), {len(self._route_queue)} remaining"
        )
        ok = self._drive.navigate_to(loc[0], loc[1], target_yaw=yaw)
        if not ok:
            # e.g. waypoint inside a no-go zone — stop the whole route instead
            # of leaving the UI waiting for an arrival that never comes.
            carb.log_warn(
                f"[RobotController] Route leg to ({loc[0]:.1f},{loc[1]:.1f}) failed — "
                f"aborting route"
            )
            self._route_queue = []
            self._navigating_route = False
            self.route_aborted = True
            if self._on_status:
                pos = self._drive.get_position() if self._drive else None
                self._on_status({
                    "robot_id": self.robot_id,
                    "event": "route_aborted",
                    "position": list(pos[:3]) if pos else None,
                    "yaw": pos[3] if pos else None,
                    "state": "idle",
                })
            return
        if self._drive.is_idle:
            # Already standing on this waypoint: nothing was queued, so no arrival callback will ever fire.
            self._on_robot_arrived()

    # ------------------------------------------------------------------
    # Await-able navigation (for automated workflows)
    # ------------------------------------------------------------------

    async def navigate_to_and_wait(
        self, x: float, y: float, target_yaw: Optional[float] = None, timeout: float = 120.0
    ) -> bool:
        """
        Navigate to (x, y) and block until the robot arrives or times out.

        Returns True if the robot arrived, False on timeout.
        """
        self._ensure_initialized()
        self._route_queue = []
        self._navigating_route = False

        arrived_event = asyncio.Event()
        original_on_arrive = self._drive._on_arrive

        def _on_arrive_signal():
            arrived_event.set()
            if original_on_arrive:
                original_on_arrive()

        self._drive.set_on_arrive(_on_arrive_signal)

        ok = self._drive.navigate_to(x, y, target_yaw=target_yaw)
        if not ok:
            self._drive.set_on_arrive(self._on_robot_arrived)
            return False

        try:
            await asyncio.wait_for(arrived_event.wait(), timeout=timeout)
            return True
        except asyncio.TimeoutError:
            carb.log_warn(f"[RobotController] navigate_to_and_wait timed out ({timeout}s)")
            return False
        finally:
            self._drive.set_on_arrive(self._on_robot_arrived)

    # ------------------------------------------------------------------
    # Shelf analysis routes
    # ------------------------------------------------------------------

    def get_shelf_analysis_routes(self) -> Dict[str, Dict[str, Any]]:
        """Return only routes with the robot_shelf_analysis_ prefix."""
        return {
            k: v for k, v in self._routes.items()
            if k.startswith(ROBOT_SHELF_ANALYSIS_PREFIX)
        }
    
    def get_incident_detection_routes(self) -> Dict[str, Dict[str, Any]]:
        """Return only routes with the robot_incident_detection_ prefix."""
        return {
            k: v for k, v in self._routes.items()
            if k.startswith(ROBOT_INCIDENT_DETECTION_PREFIX)
        }

    # ------------------------------------------------------------------
    # Camera
    # ------------------------------------------------------------------

    async def capture_frame_low_res(self, width: int = 250, quality: int = 50) -> Dict[str, Any]:
        """Take a snapshot from the robot's virtual camera."""
        self._ensure_initialized()
        frame = await self._camera.capture_frame_low_res(width=width, quality=quality)
        if frame:
            return {"ok": True, "frame": frame}
        return {"ok": False, "error": "Capture failed"}

    async def capture_frame_full_res(
        self, width: int = 400, height: int = 1000, quality: int = 90
    ) -> Dict[str, Any]:
        """Take a high-resolution snapshot (no thumbnail compression)."""
        self._ensure_initialized()
        frame = await self._camera.capture_frame_full_res(
            width=width, height=height, quality=quality
        )
        if frame:
            return {"ok": True, "frame": frame}
        return {"ok": False, "error": "Full-res capture failed"}

    # ------------------------------------------------------------------
    # Robot status
    # ------------------------------------------------------------------

    def is_busy(self) -> bool:
        """True while a route is in progress or the drive is still moving/queued."""
        return bool(self._navigating_route or (self._drive and not self._drive.is_idle))

    def get_status(self) -> Dict[str, Any]:
        """Return current robot state for the UI."""
        if not self._initialized or not self._drive:
            return {"initialized": False, "robot_id": self.robot_id}

        pos = self._drive.get_position()
        return {
            "robot_id": self.robot_id,
            "initialized": True,
            "state": self._drive.state_name,
            "is_idle": self._drive.is_idle,
            "queue_length": self._drive.queue_length,
            "position": list(pos[:3]) if pos else None,
            "yaw": pos[3] if pos else None,
            "nav_mesh_built": self._nav_mesh.is_built if self._nav_mesh else False,
        }

    # ------------------------------------------------------------------
    # Nav position presets (robot_* from shared nav_presets.json)
    # ------------------------------------------------------------------

    def get_nav_positions(self) -> Dict[str, Dict[str, Any]]:
        return self._nav_positions.copy()

    def reload_from_disk(self) -> None:
        """Reload nav positions and routes from disk (picks up external changes)."""
        try:
            from ..camera_navigation import get_camera_navigation
            nav = get_camera_navigation()
            # Reload the underlying camera navigation JSON files
            nav._load_custom_positions()
            nav._load_routes()
            nav._rebuild_positions()
        except Exception as e:
            carb.log_warn(f"[RobotController] Failed to reload camera navigation: {e}")
        self._load_nav_positions()
        self._load_routes()
        carb.log_info("[RobotController] Reloaded positions and routes from disk")

    def get_grid_data(self) -> Optional[Dict[str, Any]]:
        """Return grid data for frontend visualization (tagged with robot_id)."""
        if self._nav_mesh and self._nav_mesh.is_built:
            data = dict(self._nav_mesh.get_grid_data())
            data["robot_id"] = self.robot_id
            return data
        return None

    def _load_nav_positions(self) -> None:
        """Load robot_* entries from the shared nav_presets.json."""
        try:
            from ..camera_navigation import get_camera_navigation
            nav = get_camera_navigation()
            all_positions = nav.get_positions()
            self._nav_positions = {}
            for key, data in all_positions.items():
                if key.startswith(ROBOT_PREFIX):
                    loc = data.get("location", [0, 0, 0])
                    rot = data.get("rotation", [0, 0, 0])
                    # Nav presets store camera convention (+Y forward at rz=0).
                    # Robot model faces +X at rz=0.  Add 90° to convert.
                    yaw = (rot[2] + 90.0) if len(rot) > 2 else 0.0
                    self._nav_positions[key] = {
                        "location": list(loc),
                        "yaw": yaw,
                        "description": data.get("description", key),
                    }
            carb.log_info(
                f"[RobotController] Loaded {len(self._nav_positions)} robot nav positions "
                f"(robot_* prefix from nav_presets.json)"
            )
        except Exception as e:
            carb.log_error(f"[RobotController] Failed to load robot nav positions: {e}")

    # ------------------------------------------------------------------
    # Route presets (robot_* from shared nav_routes.json)
    # ------------------------------------------------------------------

    def get_routes(self) -> Dict[str, Dict[str, Any]]:
        return self._routes.copy()

    def _load_routes(self) -> None:
        """Load robot_* entries from the shared nav_routes.json."""
        try:
            from ..camera_navigation import get_camera_navigation
            nav = get_camera_navigation()
            all_routes = nav.get_all_routes()
            self._routes = {}
            for key, data in all_routes.items():
                if key.startswith(ROBOT_PREFIX):
                    raw_wps = data.get("waypoints", [])
                    converted_wps = []
                    for wp in raw_wps:
                        loc = wp.get("location", [0, 0, 0])
                        rot = wp.get("rotation", [0, 0, 0])
                        # Camera convention → robot convention: +90°
                        yaw = (rot[2] + 90.0) if len(rot) > 2 else 0.0
                        converted_wps.append({
                            "location": list(loc),
                            "yaw": yaw,
                        })
                    self._routes[key] = {"waypoints": converted_wps}
            carb.log_info(
                f"[RobotController] Loaded {len(self._routes)} robot routes "
                f"(robot_* prefix from nav_routes.json)"
            )
        except Exception as e:
            carb.log_error(f"[RobotController] Failed to load robot routes: {e}")

    # ------------------------------------------------------------------
    # Internals
    # ------------------------------------------------------------------

    def _ensure_initialized(self) -> None:
        if not self._initialized:
            self.initialize()


# ---------------------------------------------------------------------------
# Robot entry points.
#
# get_robot_controller() is THE entry point: it returns the FleetController —
# a single interface that spans the whole robot fleet.  It exposes the same
# per-robot commands as the old single-robot API (defaulting to the primary
# robot when no robot_id is given) plus fleet-wide helpers (init_all,
# shutdown_all, get_status_all, per-robot stream on/off).
#
# For a specific robot's controller directly, use get_robot_controller_by_id().
# ---------------------------------------------------------------------------
_controllers: Dict[str, RobotController] = {}


def get_robot_controller_by_id(robot_id: Optional[str] = None) -> RobotController:
    """
    Get or create the ``RobotController`` for ONE robot.

    Args:
        robot_id: A robot id (see resolve_robot_key).  None (or an unknown
                  id) resolves to the primary robot (first enabled entry).
    """
    key = resolve_robot_key(robot_id)
    if key is None:
        primary = get_primary_robot_id()
        if robot_id:
            carb.log_warn(f"[RobotController] Unknown robot_id '{robot_id}' — using primary '{primary}'")
        key = primary if primary else (list(ROBOT_CONFIG_DATA.keys())[0] if ROBOT_CONFIG_DATA else None)

    ctrl = _controllers.get(key)
    if ctrl is None:
        ctrl = RobotController(robot_id=key)
        _controllers[key] = ctrl
    return ctrl


def get_robot_controller():
    """
    Primary entry point — returns the **FleetController** (interface to all
    robots).

    The returned object spans the whole fleet: every command accepts an
    optional ``robot_id`` (defaulting to the primary robot), and fleet-wide
    helpers (``init_all``, ``shutdown_all``, ``get_status_all``, per-robot
    stream on/off) are available.  Under the hood each robot is driven by its
    own single ``RobotController`` (see get_robot_controller_by_id()).
    """
    # Lazy import to avoid a circular import (robot_fleet imports this module).
    from .robot_fleet import get_robot_fleet
    return get_robot_fleet()

