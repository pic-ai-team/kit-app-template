"""
FireIncidentManager — programmatically creates Omniverse Flow fire effects on the USD stage.

Flow prim structure per incident (all four share the same layer integer):
  /World/FireIncidents/FireIncident_<id>/    ← Xform root, move this to reposition
    flowSimulate                              ← physics / simulation settings
    flowOffscreen                             ← colormap + off-screen volume render
    flowRender                                ← composites volume into RTX frame
    flowEmitterSphere                         ← particle emission source

NOTE: USD type names (FlowSimulate, FlowEmitterSphere, etc.) are registered by the
omni.flowusd extension. If the stage rejects them, verify the exact type strings
against your installed omni.flowusd version — they may use an "Omni" prefix.

Message flow (routed via custom_messaging.py):
  Browser → Kit:  "fireIncidentRequest"  { action: "trigger"|"extinguish"|"list",
                                           incident_id, screen_x/y, position?, severity? }
  Kit → Browser:  "fireIncidentResponse" { result: "ok"|"error", incident_id, position?, message }
  Kit → Browser:  "fireAlert"            { incident_id, position, severity, timestamp }
  Kit → Browser:  "fireCleared"          { incident_id }

  Browser → Kit:  "fireAdjustRequest"    { incident_id, radius?, temperature?, fuel?, smoke?, velocity_up? }
  Kit → Browser:  "fireAdjustResponse"   { result, incident_id, message }
"""

import asyncio
import time
from typing import Any, Dict, Optional, Tuple

import carb
import omni.usd
from carb.eventdispatcher import get_eventdispatcher
from pxr import Gf, Sdf, Usd, UsdGeom

# ---------------------------------------------------------------------------
# Stage constants
# ---------------------------------------------------------------------------
_FLOW_ROOT = "/World/FireIncidents"
_MAX_INCIDENTS = 5

# ---------------------------------------------------------------------------
# Default fire appearance / physics parameters — tune these to taste
# ---------------------------------------------------------------------------
_FIRE_CFG = {
    # Emitter (0.10 m radius = 20 cm wide fire base)
    "emitter_radius":            0.30,
    "emitter_temperature":       2.0,    # Initial ignition heat; combustion generates the rest
    "emitter_fuel":              1.5,    # Primary driver of flame height in Flow combustion
    "emitter_smoke":             50,    # Additional base smoke
    "emitter_couple_temp":       10.0,
    "emitter_couple_fuel":       2.0,   # Fast fuel injection so flame core stays solid
    "emitter_couple_smoke":      20.0,
    "emitter_velocity_up":       0.5,    # Gentle updraft (m/s); buoyancy handles the rest
    "emitter_couple_velocity":   2.0,
    "emitter_allocation_scale":  1.0,
    # Simulation & Combustion (1.0 m/unit scale)
    "cell_size":                 0.02,   # Keep roughly at emitter_radius * 0.2
    "buoyancy_per_temp":         0.04,   # Scaled down for 1.0 m/unit to stop high-freq flickering
    "burn_per_temp":             4.0,    # Converts fuel into temperature (flame) + smoke
    "gravity_magnitude":         60.0,   # Downward gravity magnitude for Flow advection
    "smoke_fade":                2.0,    # How quickly smoke dissipates (units/sec)
    "vorticity_constant_mask":   5.0,    # Flame curl / turbulence detail
    # Rendering (1.0 m/unit scale)
    "raymarch_attenuation":      0.8,    # Optical density (0.5 - 2.0 makes meter-scale fire visible)
}


class FireIncidentManager:
    """Manages Flow fire effects on the USD stage."""

    def __init__(self):
        # incident_id → { layer_id, prim_path, position, severity, timestamp }
        self._active: Dict[str, Dict[str, Any]] = {}
        # Layer IDs start at 100 to avoid collision with other Flow presets
        self._next_layer = 100

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def trigger_fire(
        self,
        incident_id: str,
        position: Gf.Vec3d,
        severity: str = "high",
        fire_params: Optional[Dict[str, Any]] = None,
    ) -> Tuple[bool, str]:
        if incident_id in self._active:
            return False, f"Incident '{incident_id}' already active"
        if len(self._active) >= _MAX_INCIDENTS:
            return False, f"Max concurrent fires ({_MAX_INCIDENTS}) reached"

        stage = omni.usd.get_context().get_stage()
        if not stage:
            return False, "No USD stage available"

        layer_id = self._next_layer
        self._next_layer += 1
        root_path = f"{_FLOW_ROOT}/FireIncident_{incident_id}"

        self._enable_flow_prerequisites()

        try:
            self._create_flow_prims(stage, root_path, position, layer_id, overrides=fire_params)
        except Exception as exc:
            carb.log_error(f"[FireIncidentManager] Failed to create Flow prims: {exc}")
            return False, str(exc)

        self._ensure_timeline_playing()

        record = {
            "layer_id": layer_id,
            "prim_path": root_path,
            "position": [position[0], position[1], position[2]],
            "severity": severity,
            "timestamp": int(time.time()),
        }
        self._active[incident_id] = record

        carb.log_info(
            f"[FireIncidentManager] triggered: id={incident_id} pos={list(position)} layer={layer_id}"
        )

        # Broadcast alert
        get_eventdispatcher().dispatch_event(
            "fireAlert",
            payload={
                "incident_id": incident_id,
                "position": {"x": position[0], "y": position[1], "z": position[2]},
                "severity": severity,
                "timestamp": record["timestamp"],
            },
        )
        return True, root_path

    def extinguish_fire(self, incident_id: str) -> Tuple[bool, str]:
        if incident_id not in self._active:
            return False, f"Incident '{incident_id}' not found"

        record = self._active.pop(incident_id)
        stage = omni.usd.get_context().get_stage()
        if stage:
            prim = stage.GetPrimAtPath(record["prim_path"])
            if prim.IsValid():
                stage.RemovePrim(Sdf.Path(record["prim_path"]))
                carb.log_info(f"[FireIncidentManager] extinguished: id={incident_id}")

        get_eventdispatcher().dispatch_event(
            "fireCleared",
            payload={"incident_id": incident_id},
        )
        return True, f"Incident '{incident_id}' extinguished"

    def adjust_fire(
        self,
        incident_id: str,
        radius: Optional[float] = None,
        temperature: Optional[float] = None,
        fuel: Optional[float] = None,
        smoke: Optional[float] = None,
        velocity_up: Optional[float] = None,
    ) -> Tuple[bool, str]:
        if incident_id not in self._active:
            return False, f"Incident '{incident_id}' not found"

        stage = omni.usd.get_context().get_stage()
        if not stage:
            return False, "No USD stage"

        root_path = self._active[incident_id]["prim_path"]
        emit_path = f"{root_path}/flowEmitterSphere"
        sim_path = f"{root_path}/flowSimulate"

        emit_prim = stage.GetPrimAtPath(emit_path)
        if not emit_prim.IsValid():
            return False, f"Emitter prim not found at {emit_path}"

        # Disable emitter so Flow sees a clean boundary on re-enable
        _attr(emit_prim, "enabled", False, Sdf.ValueTypeNames.Bool)

        if radius is not None:
            r_val = float(radius)
            _attr(emit_prim, "radius", r_val, Sdf.ValueTypeNames.Float)
            sim_prim = stage.GetPrimAtPath(sim_path)
            if sim_prim.IsValid():
                _attr(sim_prim, "densityCellSize", max(0.005, r_val * 0.2), Sdf.ValueTypeNames.Float)
        if temperature is not None:
            _attr(emit_prim, "temperature", float(temperature), Sdf.ValueTypeNames.Float)
        if fuel is not None:
            _attr(emit_prim, "fuel", float(fuel), Sdf.ValueTypeNames.Float)
        if smoke is not None:
            _attr(emit_prim, "smoke", float(smoke), Sdf.ValueTypeNames.Float)
        if velocity_up is not None:
            _attr(emit_prim, "velocity",
                  Gf.Vec3f(0.0, 0.0, float(velocity_up)),
                  Sdf.ValueTypeNames.Float3)

        # Re-enable with new params
        _attr(emit_prim, "enabled", True, Sdf.ValueTypeNames.Bool)

        self._ensure_timeline_playing()

        # forceClear kills existing in-flight particles for immediate visual change
        sim_prim = stage.GetPrimAtPath(sim_path)
        if sim_prim.IsValid():
            _attr(sim_prim, "forceClear", True, Sdf.ValueTypeNames.Bool)
            asyncio.ensure_future(self._reset_force_clear(sim_path))

        carb.log_info(
            f"[FireIncidentManager] adjusted {incident_id}: "
            f"radius={radius}, temp={temperature}, fuel={fuel}, "
            f"smoke={smoke}, vel_up={velocity_up}"
        )
        return True, "Parameters applied — fire refreshed"

    @staticmethod
    async def _reset_force_clear(sim_path: str) -> None:
        try:
            import omni.kit.app
            await omni.kit.app.get_app().next_update_async()
        except Exception:
            pass
        stage = omni.usd.get_context().get_stage()
        if stage:
            prim = stage.GetPrimAtPath(sim_path)
            if prim.IsValid():
                _attr(prim, "forceClear", False, Sdf.ValueTypeNames.Bool)

    def extinguish_all(self) -> Tuple[bool, str]:
        """Extinguish all active fire incidents."""
        ids = list(self._active.keys())
        for incident_id in ids:
            self.extinguish_fire(incident_id)
        return True, f"Extinguished {len(ids)} fire(s)"

    def list_active(self) -> Dict[str, Dict[str, Any]]:
        return dict(self._active)

    def on_shutdown(self) -> None:
        for incident_id in list(self._active.keys()):
            self.extinguish_fire(incident_id)

    # ------------------------------------------------------------------
    # USD / Flow prim creation
    # ------------------------------------------------------------------

    def _create_flow_prims(
        self,
        stage: Usd.Stage,
        root_path: str,
        position: Gf.Vec3d,
        layer_id: int,
        overrides: Optional[Dict[str, Any]] = None,
    ) -> None:
        cfg = dict(_FIRE_CFG)
        if overrides:
            _PARAM_MAP = {
                "radius": "emitter_radius",
                "temperature": "emitter_temperature",
                "fuel": "emitter_fuel",
                "smoke": "emitter_smoke",
                "velocity_up": "emitter_velocity_up",
            }
            for ui_key, cfg_key in _PARAM_MAP.items():
                if ui_key in overrides:
                    cfg[cfg_key] = float(overrides[ui_key])
            # Automatically scale cell_size with radius so large fires don't exhaust voxel blocks
            if "radius" in overrides:
                cfg["cell_size"] = max(0.005, cfg["emitter_radius"] * 0.2)

        up_vel = (Gf.Vec3f(0.0, 0.0, cfg["emitter_velocity_up"]))
        gravity_vec = (Gf.Vec3f(0.0, 0.0, -cfg["gravity_magnitude"]))

        # Root Xform
        root_prim = UsdGeom.Xform.Define(stage, root_path)
        UsdGeom.XformCommonAPI(root_prim.GetPrim()).SetTranslate(position)

        # ── 1. FlowSimulate + Advection/Combustion + Vorticity ───────────────
        sim_path = f"{root_path}/flowSimulate"
        sim = stage.DefinePrim(sim_path, "FlowSimulate")
        _attr(sim, "layer",           layer_id,         Sdf.ValueTypeNames.Int)
        _attr(sim, "densityCellSize", cfg["cell_size"], Sdf.ValueTypeNames.Float)
        _attr(sim, "forceSimulate",   True,             Sdf.ValueTypeNames.Bool)

        # Advection & combustion parameters (critical for 1.0 m/unit scale)
        adv = stage.DefinePrim(f"{sim_path}/advection", "FlowAdvectionCombustionParams")
        _attr(adv, "buoyancyPerTemp", cfg["buoyancy_per_temp"], Sdf.ValueTypeNames.Float)
        _attr(adv, "burnPerTemp",     cfg["burn_per_temp"],     Sdf.ValueTypeNames.Float)
        _attr(adv, "gravity",         gravity_vec,              Sdf.ValueTypeNames.Float3)

        # Smoke channel fade rate so smoke doesn't fill the entire bounding box
        adv_smoke = stage.DefinePrim(f"{sim_path}/advection/smoke", "FlowAdvectionCombustionParams")
        _attr(adv_smoke, "fade", cfg["smoke_fade"], Sdf.ValueTypeNames.Float)

        # Vorticity (controls flame curl and prevents flat laminar flicker)
        vort = stage.DefinePrim(f"{sim_path}/vorticity", "FlowVorticityParams")
        _attr(vort, "constantMask", cfg["vorticity_constant_mask"], Sdf.ValueTypeNames.Float)

        # ── 2. FlowOffscreen + HDR Fire Colormap ─────────────────────────────
        off_path = f"{root_path}/flowOffscreen"
        off = stage.DefinePrim(off_path, "FlowOffscreen")
        _attr(off, "layer", layer_id, Sdf.ValueTypeNames.Int)

        # Explicit HDR fire colormap (maps low temp -> dark smoke, high temp -> HDR orange/yellow)
        cmap = stage.DefinePrim(f"{off_path}/colormap", "FlowRayMarchColormapParams")
        rgba_points = [
            Gf.Vec4f(0.0154, 0.0177, 0.0154, 0.004902),  # Clear air
            Gf.Vec4f(0.0350, 0.0350, 0.0350, 0.500000),  # Dark grey/black smoke
            Gf.Vec4f(0.0350, 0.0350, 0.0350, 0.500000),  # Dense smoke transition
            Gf.Vec4f(1.0000, 0.1594, 0.0134, 0.800000),  # Deep red/orange flame edge
            Gf.Vec4f(13.530, 2.9900, 0.1259, 0.800000),  # Bright HDR orange flame body
            Gf.Vec4f(78.000, 39.000, 6.1000, 0.700000),  # Intense HDR yellow/white core
        ]
        _attr(cmap, "rgbaPoints", rgba_points, Sdf.ValueTypeNames.Float4Array)

        # ── 3. FlowRender + RayMarch Attenuation ─────────────────────────────
        ren_path = f"{root_path}/flowRender"
        ren = stage.DefinePrim(ren_path, "FlowRender")
        _attr(ren, "layer", layer_id, Sdf.ValueTypeNames.Int)

        # Scale raymarch opacity for meter-sized volumes
        raymarch = stage.DefinePrim(f"{ren_path}/rayMarch", "FlowRayMarchParams")
        _attr(raymarch, "attenuation", cfg["raymarch_attenuation"], Sdf.ValueTypeNames.Float)

        # ── 4. FlowEmitterSphere ─────────────────────────────────────────────
        emit = stage.DefinePrim(f"{root_path}/flowEmitterSphere", "FlowEmitterSphere")
        _attr(emit, "enabled",               True,                            Sdf.ValueTypeNames.Bool)
        _attr(emit, "layer",                 layer_id,                        Sdf.ValueTypeNames.Int)
        _attr(emit, "radius",                cfg["emitter_radius"],           Sdf.ValueTypeNames.Float)
        _attr(emit, "radiusIsWorldSpace",    True,                            Sdf.ValueTypeNames.Bool)
        _attr(emit, "temperature",           cfg["emitter_temperature"],      Sdf.ValueTypeNames.Float)
        _attr(emit, "fuel",                  cfg["emitter_fuel"],             Sdf.ValueTypeNames.Float)
        _attr(emit, "smoke",                 cfg["emitter_smoke"],            Sdf.ValueTypeNames.Float)
        _attr(emit, "coupleRateTemperature", cfg["emitter_couple_temp"],      Sdf.ValueTypeNames.Float)
        _attr(emit, "coupleRateFuel",        cfg["emitter_couple_fuel"],      Sdf.ValueTypeNames.Float)
        _attr(emit, "coupleRateSmoke",       cfg["emitter_couple_smoke"],     Sdf.ValueTypeNames.Float)
        _attr(emit, "coupleRateVelocity",    cfg["emitter_couple_velocity"],  Sdf.ValueTypeNames.Float)
        _attr(emit, "velocity",              up_vel,                          Sdf.ValueTypeNames.Float3)
        _attr(emit, "allocationScale",       cfg["emitter_allocation_scale"], Sdf.ValueTypeNames.Float)


    @staticmethod
    def _enable_flow_prerequisites() -> None:
        try:
            import omni.kit.app
            mgr = omni.kit.app.get_app().get_extension_manager()
            if not mgr.is_extension_enabled("omni.flowusd"):
                mgr.set_extension_enabled_immediate("omni.flowusd", True)
                carb.log_info("[FireIncidentManager] Enabled omni.flowusd extension")
            else:
                carb.log_info("[FireIncidentManager] omni.flowusd already enabled")
        except Exception as exc:
            carb.log_warn(f"[FireIncidentManager] Could not enable omni.flowusd: {exc}")

        try:
            import carb.settings as _cs
            _cs.get_settings().set("/rtx/flow/enabled", True)
            carb.log_info("[FireIncidentManager] RTX Flow rendering enabled")
        except Exception as exc:
            carb.log_warn(f"[FireIncidentManager] Could not enable RTX Flow setting: {exc}")

    @staticmethod
    def _ensure_timeline_playing() -> None:
        try:
            from omni.timeline import get_timeline_interface
            tl = get_timeline_interface()
            if not tl.is_playing():
                tl.play()
                carb.log_info("[FireIncidentManager] Started timeline for Flow simulation")
        except Exception as exc:
            carb.log_warn(f"[FireIncidentManager] Could not start timeline: {exc}")


# ---------------------------------------------------------------------------
# Helper
# ---------------------------------------------------------------------------
def _attr(prim: Usd.Prim, name: str, value: Any, type_name: Sdf.ValueTypeName) -> None:
    attr = prim.GetAttribute(name)
    if not attr.IsValid():
        attr = prim.CreateAttribute(name, type_name)
    attr.Set(value)
