"""
robot_fleet.py — Multi-robot orchestration.

``FleetController`` is the single interface the extension / messaging / API
layers use to talk to the robot fleet.  It owns one ``RobotController`` per
configured robot and fronts all of them:

  • ``get_robot_controller()`` (in robot_controller.py) is the primary entry
    point and returns this ``FleetController``; the alias
    ``get_robot_fleet()`` returns the same singleton.
  • Every command can be routed to a specific robot via ``robot_id``
    (defaulting to the primary robot when omitted).
  • Under the hood each robot is driven by its own single
    ``RobotController`` instance (own drive controller, camera, nav-mesh
    view); use ``get_robot_controller_by_id()`` to reach one directly.

Responsibilities:
  • Instantiate + initialize every ``enabled`` robot from robot_config.json.
  • Stagger each robot's camera stream start so the offscreen renders don't
    all land on the same GPU frame.
  • Validate that each robot's prim + camera prim exist before spinning it up
    (a missing robot is logged and skipped, not fatal to the fleet).
  • Provide per-robot on/off streaming and aggregate status.

The primary robot (first enabled entry) is the default target when a caller
does not specify a robot_id — this keeps single-robot callers working.
"""

from typing import Any, Dict, List, Optional

import carb

from .robot_controller import (
    ROBOT_CONFIG_DATA,
    RobotController,
    get_enabled_robot_ids,
    get_primary_robot_id,
    get_robot_controller_by_id,
)
from .robot_nav_mesh import get_robot_nav_mesh_for

# Seconds to stagger between consecutive robots' stream starts.  At the
# default 0.5 fps stream cadence (2 s interval) this spreads two robots a
# quarter-interval apart, avoiding coincident offscreen renders.
_DEFAULT_STAGGER_SEC = 0.5


class FleetController:
    """Registry of per-robot controllers with fleet-wide lifecycle helpers."""

    def __init__(self) -> None:
        self._robots: Dict[str, RobotController] = {}
        self._stagger_sec: float = _DEFAULT_STAGGER_SEC
        self._backend_url: str = "http://localhost:8000"
        # Set once init_all has completed successfully for the current stage.
        # init_all is called from several places (extension on stage-open,
        # the messaging layer's lazy _init_robot on every robot command, the
        # API server) — without this flag the whole fleet re-inits on every
        # call, so it is idempotent: a second call is a no-op.
        self._fleet_initialized: bool = False

    # ------------------------------------------------------------------
    # Config
    # ------------------------------------------------------------------

    def set_backend_url(self, url: str) -> None:
        if url:
            self._backend_url = url.rstrip("/")

    def set_stagger_sec(self, sec: float) -> None:
        self._stagger_sec = max(0.0, float(sec))

    # ------------------------------------------------------------------
    # Prim validation
    # ------------------------------------------------------------------

    @staticmethod
    def _prim_exists(prim_path: str) -> bool:
        """Return True if *prim_path* resolves to a valid prim on the stage."""
        try:
            import omni.usd
            stage = omni.usd.get_context().get_stage()
            if not stage:
                return False
            prim = stage.GetPrimAtPath(prim_path)
            return bool(prim and prim.IsValid())
        except Exception as e:
            carb.log_warn(f"[RobotFleet] Prim existence check failed for {prim_path}: {e}")
            return False

    # ------------------------------------------------------------------
    # Per-robot access
    # ------------------------------------------------------------------

    def get_robot(self, robot_id: Optional[str] = None) -> Optional[RobotController]:
        """
        Get or lazily create + initialize the controller for *robot_id*.

        Starts that robot's camera stream if its config is enabled.  Returns
        None if the id is unknown/empty.
        """
        if robot_id is None:
            robot_id = get_primary_robot_id()
        if not robot_id:
            return None

        ctrl = self._robots.get(robot_id)
        if ctrl is None:
            if robot_id not in ROBOT_CONFIG_DATA:
                carb.log_warn(f"[RobotFleet] Unknown robot_id '{robot_id}' — returning None")
                return None
            ctrl = get_robot_controller_by_id(robot_id)
            self._robots[robot_id] = ctrl

        # Validate the robot's prims before spinning it up.
        cfg = ROBOT_CONFIG_DATA[robot_id]
        prim_path = cfg.get("robot_prim_path", "")
        if not self._prim_exists(prim_path):
            carb.log_error(
                f"[RobotFleet] Robot '{robot_id}' prim '{prim_path}' not found on stage — skipping init"
            )
            return ctrl
        if not self._prim_exists(prim_path + "/Camera"):
            carb.log_error(
                f"[RobotFleet] Robot '{robot_id}' camera prim '{prim_path}/Camera' not found — "
                f"navigation works but camera streaming will fail"
            )

        if not ctrl._initialized:
            # Initialize without auto-starting the stream: the stream is started
            # explicitly (staggered) by init_all, or on-demand by a caller, so
            # the phase offset is always honoured.
            ctrl.initialize(start_stream=False)

        return ctrl

    def resolve(self, robot_id: Optional[str] = None) -> Optional[RobotController]:
        """
        Resolve a robot id to a controller.  None/unknown ids fall back to the
        primary robot (backward compatibility for messages that omit robot_id).
        """
        if robot_id and robot_id in ROBOT_CONFIG_DATA:
            return self.get_robot(robot_id)
        primary = get_primary_robot_id()
        if robot_id and robot_id != primary:
            carb.log_warn(f"[RobotFleet] Unknown robot_id '{robot_id}' — falling back to primary '{primary}'")
        return self.get_robot(primary)

    def all_robots(self) -> Dict[str, RobotController]:
        return dict(self._robots)

    def get_robot_ids(self) -> List[str]:
        return list(self._robots.keys())

    # ------------------------------------------------------------------
    # Fleet lifecycle
    # ------------------------------------------------------------------

    @staticmethod
    def _stage_is_loaded() -> bool:
        """Return True only when a real (non-anonymous) USD stage is open."""
        try:
            import omni.usd
            stage = omni.usd.get_context().get_stage()
            if stage is None or stage.GetRootLayer().anonymous:
                return False
            return True
        except Exception as e:
            carb.log_warn(f"[RobotFleet] Stage availability check failed: {e}")
            return False

    def init_all(self, backend_url: Optional[str] = None) -> None:
        """Create + initialize every enabled robot, staggering their streams.

        The fleet is USD-dependent (robot prims, camera prims, nav geometry),
        but the Kit app loads *before* the UI selects and loads a stage. If no
        stage is open yet this is a no-op; initialization is retried once the
        stage has opened (the extension triggers init_all on stage OPENED, and
        the messaging layer's lazy init calls this again on demand).

        Idempotent: once the fleet has been initialized for the current stage,
        subsequent calls (e.g. one per robot command from the messaging layer)
        return immediately without re-running the whole fleet loop.
        """
        if self._fleet_initialized:
            return
        if not self._stage_is_loaded():
            carb.log_warn(
                "[RobotFleet] USD stage not available — deferring robot init "
                "until a stage is loaded"
            )
            return

        if backend_url:
            self.set_backend_url(backend_url)

        enabled = [k for k, v in ROBOT_CONFIG_DATA.items() if v.get("enabled", True)]
        carb.log_warn(f"[RobotFleet] Initializing {len(enabled)} enabled robot(s): {enabled}")

        for idx, robot_id in enumerate(enabled):
            ctrl = self.get_robot(robot_id)
            if ctrl is None or not ctrl._initialized:
                continue
            # Reconfigure + (re)start the stream with a staggered phase so the
            # offscreen renders are spread across time.
            try:
                ctrl.start_camera_stream(
                    backend_url=self._backend_url,
                    phase_offset=idx * self._stagger_sec,
                )
            except Exception as e:
                carb.log_warn(f"[RobotFleet] Failed to start stream for '{robot_id}': {e}")

        self._fleet_initialized = True

    def shutdown_all(self) -> None:
        """Shut down every controller that was created and clear the shared grid."""
        for robot_id, ctrl in self._robots.items():
            try:
                ctrl.shutdown()
            except Exception as e:
                carb.log_warn(f"[RobotFleet] Error shutting down '{robot_id}': {e}")
        self._robots.clear()
        # Allow the next init_all (e.g. after the extension re-activates or a
        # new stage is loaded) to run the full initialization again.
        self._fleet_initialized = False
        # The shared stage obstacle grid is now stale (stage may have been
        # reloaded) — drop it so it is re-scanned on next use.
        try:
            from .robot_nav_mesh import rebuild_nav_meshes
            rebuild_nav_meshes()
        except Exception:
            pass
        carb.log_info("[RobotFleet] All robots shut down")

    # ------------------------------------------------------------------
    # Per-robot streaming on/off + aggregate status
    # ------------------------------------------------------------------

    def start_robot_stream(self, robot_id: Optional[str] = None) -> Dict[str, Any]:
        """Turn a single robot's camera stream on."""
        ctrl = self.resolve(robot_id)
        if ctrl is None:
            return {"ok": False, "error": "No robot available"}
        return ctrl.start_camera_stream(backend_url=self._backend_url)

    def stop_robot_stream(self, robot_id: Optional[str] = None) -> Dict[str, Any]:
        """Turn a single robot's camera stream off (other robots keep streaming)."""
        ctrl = self.resolve(robot_id)
        if ctrl is None:
            return {"ok": False, "error": "No robot available"}
        return ctrl.stop_camera_stream()

    def get_status_all(self) -> Dict[str, Any]:
        """Return per-robot status keyed by robot_id."""
        return {
            robot_id: ctrl.get_status()
            for robot_id, ctrl in self._robots.items()
        }

    # ------------------------------------------------------------------
    # Per-robot command proxies
    #
    # These mirror the single-robot RobotController API so that the fleet can
    # be used as a drop-in "interface to all robots": each call targets one
    # robot (by robot_id, defaulting to the primary).  Under the hood every
    # robot is still driven by its own single RobotController instance.
    # ------------------------------------------------------------------

    def _target(self, robot_id: Optional[str] = None) -> Optional[RobotController]:
        return self.resolve(robot_id)

    @staticmethod
    def _tag(result: Optional[Dict[str, Any]], robot_id: Optional[str]) -> Dict[str, Any]:
        """Attach the resolved robot_id to a response dict (status-only tagging)."""
        if isinstance(result, dict):
            target = result.get("robot_id") or robot_id
            if target:
                result["robot_id"] = target
        return result or {}

    # -- drive / direct input ----------------------------------------
    def move_forward(self, distance: float = 0.50, robot_id: Optional[str] = None) -> Dict[str, Any]:
        return self._target(robot_id).move_forward(distance)

    def move_backward(self, distance: float = 0.50, robot_id: Optional[str] = None) -> Dict[str, Any]:
        return self._target(robot_id).move_backward(distance)

    def turn_left(self, degrees: float = 90.0, robot_id: Optional[str] = None) -> Dict[str, Any]:
        return self._target(robot_id).turn_left(degrees)

    def turn_right(self, degrees: float = 90.0, robot_id: Optional[str] = None) -> Dict[str, Any]:
        return self._target(robot_id).turn_right(degrees)

    def stop(self, robot_id: Optional[str] = None) -> Dict[str, Any]:
        return self._target(robot_id).stop()

    def reset(self, robot_id: Optional[str] = None) -> Dict[str, Any]:
        return self._target(robot_id).reset()

    def stop_all(self) -> Dict[str, Any]:
        """Stop every robot in the fleet."""
        return {
            robot_id: ctrl.stop()
            for robot_id, ctrl in self._robots.items()
        }

    # -- navigation --------------------------------------------------
    def navigate_to_point(self, name: str, robot_id: Optional[str] = None) -> Dict[str, Any]:
        return self._target(robot_id).navigate_to_point(name)

    def navigate_to_coords(
        self, x: float, y: float, yaw: Optional[float] = None, robot_id: Optional[str] = None
    ) -> Dict[str, Any]:
        return self._target(robot_id).navigate_to_coords(x, y, yaw)

    def navigate_route(self, route_name: str, robot_id: Optional[str] = None) -> Dict[str, Any]:
        return self._target(robot_id).navigate_route(route_name)

    def return_to_base(self, robot_id: Optional[str] = None) -> Dict[str, Any]:
        return self._target(robot_id).return_to_base()

    async def navigate_to_and_wait(
        self,
        x: float,
        y: float,
        target_yaw: Optional[float] = None,
        timeout: float = 120.0,
        robot_id: Optional[str] = None,
    ) -> bool:
        return await self._target(robot_id).navigate_to_and_wait(
            x, y, target_yaw=target_yaw, timeout=timeout
        )

    # -- camera ------------------------------------------------------
    async def capture_frame_low_res(
        self, width: int = 250, quality: int = 50, robot_id: Optional[str] = None
    ) -> Dict[str, Any]:
        result = await self._target(robot_id).capture_frame_low_res(width=width, quality=quality)
        return self._tag(result, robot_id)

    async def capture_frame_full_res(
        self, width: int = 400, height: int = 1000, quality: int = 90, robot_id: Optional[str] = None
    ) -> Dict[str, Any]:
        result = await self._target(robot_id).capture_frame_full_res(
            width=width, height=height, quality=quality
        )
        return self._tag(result, robot_id)

    def get_camera_stream_status(self, robot_id: Optional[str] = None) -> Dict[str, Any]:
        return self._target(robot_id).get_camera_stream_status()

    # -- status / nav data -------------------------------------------
    def get_status(self, robot_id: Optional[str] = None) -> Dict[str, Any]:
        return self._target(robot_id).get_status()

    def build_nav_mesh(self, robot_id: Optional[str] = None) -> Dict[str, Any]:
        return self._target(robot_id).build_nav_mesh()

    def build_nav_mesh_all(self) -> Dict[str, Any]:
        """Rebuild the shared obstacle grid and re-inflate every robot's view.

        Used by the "Build Nav Mesh" button when no specific robot is targeted:
        one stage scan, then per-robot C-space inflation (each robot's radius).
        """
        from .robot_nav_mesh import rebuild_nav_meshes
        rebuild_nav_meshes()  # drop shared base + views → force a fresh scan
        results: Dict[str, Any] = {}
        for robot_id in get_enabled_robot_ids():
            cfg = ROBOT_CONFIG_DATA.get(robot_id, {})
            robot_radius = float(cfg.get("robot_radius", 0.50))
            try:
                mesh = get_robot_nav_mesh_for(robot_id, cell_size=0.10, robot_radius=robot_radius)
                ok = mesh.sync_from_stage()
                # Keep the controller's drive controller in sync (if created).
                ctrl = self._robots.get(robot_id)
                if ctrl is not None:
                    ctrl._nav_mesh = mesh
                    if ctrl._drive is not None:
                        ctrl._drive._nav_mesh = mesh
                results[robot_id] = {"built": ok}
            except Exception as e:
                carb.log_warn(f"[RobotFleet] build_nav_mesh_all failed for '{robot_id}': {e}")
                results[robot_id] = {"built": False, "error": str(e)}
        return results

    def get_grid_data(self, robot_id: Optional[str] = None) -> Optional[Dict[str, Any]]:
        return self._target(robot_id).get_grid_data()

    def get_nav_positions(self, robot_id: Optional[str] = None) -> Dict[str, Dict[str, Any]]:
        return self._target(robot_id).get_nav_positions()

    def get_routes(self, robot_id: Optional[str] = None) -> Dict[str, Dict[str, Any]]:
        return self._target(robot_id).get_routes()

    def get_shelf_analysis_routes(self, robot_id: Optional[str] = None) -> Dict[str, Dict[str, Any]]:
        return self._target(robot_id).get_shelf_analysis_routes()

    def get_incident_detection_routes(self, robot_id: Optional[str] = None) -> Dict[str, Dict[str, Any]]:
        return self._target(robot_id).get_incident_detection_routes()

    def reload_from_disk(self, robot_id: Optional[str] = None) -> None:
        self._target(robot_id).reload_from_disk()

    def set_on_status(
        self,
        cb,
        robot_id: Optional[str] = None,
    ) -> None:
        self._target(robot_id).set_on_status(cb)


# Singleton
_fleet: Optional[FleetController] = None


def get_robot_fleet() -> FleetController:
    """Get or create the process-wide fleet manager."""
    global _fleet
    if _fleet is None:
        _fleet = FleetController()
    return _fleet
