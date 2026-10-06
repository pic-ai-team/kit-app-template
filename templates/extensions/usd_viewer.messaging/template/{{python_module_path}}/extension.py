# SPDX-FileCopyrightText: Copyright (c) 2024 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: LicenseRef-NvidiaProprietary
#
# NVIDIA CORPORATION, its affiliates and licensors retain all intellectual
# property and proprietary rights in and to this material, related
# documentation and any modifications thereto. Any use, reproduction,
# disclosure or distribution of this material and related documentation
# without an express license agreement from NVIDIA CORPORATION or
# its affiliates is strictly prohibited.

import asyncio

import omni.ext
import omni.usd

from .stage_loading import LoadingManager
from .stage_management import StageManager
from .custom_messaging import CustomMessageManager  # ADD THIS IMPORT
from .usd_spawner import _cfg as _usd_cfg
from .api_server import start_api_server, stop_api_server
from .cctv_capture import get_cctv_capture
from .sim.sim_sync import SimSync
from .robots.robot_controller import get_robot_controller
import carb

def _stage_is_loaded() -> bool:
    """Return True only when a real (non-anonymous) USD stage is open.

    The Kit app boots with an empty stage; the UI only later selects a stage
    and the loading pipeline opens it. USD-dependent components (the robot
    fleet: prims, cameras, nav geometry) must not be created until that
    happens.
    """
    stage = omni.usd.get_context().get_stage()
    if stage is None or stage.GetRootLayer().anonymous:
        return False
    return True


# Any class derived from `omni.ext.IExt` in top level module (defined in
# `python.modules` of `extension.toml`) will be instantiated when extension
# gets enabled and `on_startup(ext_id)` will be called. Later when extension
# gets disabled on_shutdown() is called.
class Extension(omni.ext.IExt):
    """This extension manages creating the loading, stage, and custom
    messaging managers"""  # UPDATED DOCSTRING

    def on_startup(self):
        """This is called every time the extension is activated."""
        # Internal messaging state
        self._loading_manager: LoadingManager = LoadingManager()
        self._stage_manager: StageManager = StageManager()
        self._custom_manager: CustomMessageManager = CustomMessageManager(
            agent_backend_url=_usd_cfg.get("backend_url", "http://localhost:8000"),
        )
        # Expose manager instance for the API server to access
        from . import custom_messaging as _cm_mod
        _cm_mod._manager_instance = self._custom_manager

        # Tier 2 sync: pull backend sim state onto the stage, execute pushed robot tasks
        self._sim_sync = SimSync(lambda: getattr(self._custom_manager, "_usd_spawner", None))
        self._sim_sync.start()

        # Start API HTTP server (allows agent backend to capture frames directly)
        asyncio.ensure_future(start_api_server(port=8100))

        # The robot fleet is USD-dependent, but this extension starts before
        # any stage has been loaded (the UI selects + loads the stage later).
        # Defer fleet initialization until the stage event stream reports
        # OPENED with a non-anonymous root layer — then create all
        # USD-dependent components exactly once.
        self._robot_fleet = get_robot_controller()
        self._robot_init_done = False
        self._stage_event_sub = omni.usd.get_context().get_stage_event_stream().create_subscription_to_pop(
            self._on_stage_event
        )
        # Covers the case where a stage was already open before this
        # extension started (e.g. re-activation after on_shutdown).
        if _stage_is_loaded():
            self._init_robot_fleet()

    def _on_stage_event(self, event) -> None:
        """Initialize the robot fleet once, when a real stage has opened."""
        if self._robot_init_done:
            return
        if event.type == int(omni.usd.StageEventType.OPENED) and _stage_is_loaded():
            self._init_robot_fleet()

    def _init_robot_fleet(self) -> None:
        """Create the fleet + all per-robot components (once per startup)."""
        if self._robot_init_done:
            return
        self._robot_init_done = True
        carb.log_info("[Extension] Stage loaded — initializing robot fleet")
        # Initialize the robot fleet (get_robot_controller() returns the
        # FleetController — one controller + staggered camera stream per
        # enabled robot in robot_config.json).
        backend_url = _usd_cfg.get("backend_url", "http://localhost:8000")
        self._robot_fleet.set_backend_url(backend_url)
        self._robot_fleet.init_all(backend_url=backend_url)

    def on_shutdown(self):
        """This is called every time the extension is deactivated. It is used to
        clean up the extension state."""
        # Resetting the state.
        if self._loading_manager:
            self._loading_manager.on_shutdown()
            self._loading_manager = None
        if self._stage_manager:
            self._stage_manager.on_shutdown()
            self._stage_manager = None
        # ADD THESE LINES FOR CUSTOM MANAGER CLEANUP
        if self._custom_manager:
            self._custom_manager.on_shutdown()
            self._custom_manager = None
        if getattr(self, "_sim_sync", None):
            self._sim_sync.stop()
            self._sim_sync = None
        # Stop API server and cleanup capture resources
        asyncio.ensure_future(stop_api_server())
        get_cctv_capture().shutdown()
        # Shut down robot fleet (all per-robot controllers + streams)
        if self._robot_fleet:
            self._robot_fleet.shutdown_all()
            self._robot_fleet = None
        self._robot_init_done = False
        if getattr(self, "_stage_event_sub", None):
            self._stage_event_sub = None