"""Static config and data for UsdSpawner: usd_config.json, the asset library, warehouse crate slots and the persisted
rotation/scale corrections. Imported (and re-exported) by usd_spawner.py; nothing here touches the USD stage."""
import json
import os
import re

import carb

# ---------------------------------------------------------------------------
# Hardcoded asset library — keys are canonical names the agent can reference.
# Paths should be absolute, relative to the Kit app root, or Omniverse URLs.
# The agent backend resolves natural-language names ("recycle bin") to a key
# in this dict and sends it via metadata.usd_path.
# ---------------------------------------------------------------------------
# ---------------------------------------------------------------------------
# Config — load paths from usd_config.json (sits next to this file).
# Edit usd_config.json to point at the correct USD directory for your machine.
# ---------------------------------------------------------------------------
_CONFIG_PATH = os.path.join(os.path.dirname(__file__), "usd_config.json")
try:
    with open(_CONFIG_PATH) as _f:
        _cfg = json.load(_f)
except Exception as _cfg_err:
    carb.log_warn(f"[UsdSpawner] Could not load usd_config.json: {_cfg_err} — using built-in defaults")
    _cfg = {}

_USD_BASE         = _cfg.get("usd_base",         "/home/aicenter/adrian/local-omniverse/omniverse-vs-agent-backend/assets/usd")
_USD_ASSETS       = _cfg.get("usd_assets",       "/home/aicenter/adrian/local-omniverse/omniverse-vs-agent-backend/assets/usd")
_INVENTORY_FILE   = _cfg.get("inventory_file",   "/home/aicenter/adrian/local-omniverse/omniverse-vs-agent-backend/assets/asset_list_shop_already.json")
_STAGE_PRIMS_FILE = _cfg.get("stage_prims_file", "/home/aicenter/adrian/local-omniverse/omniverse-vs-agent-backend/assets/stage_prims.json")
_shelf_rowS_FILE  = _cfg.get("shelf_rows_file",  "/home/aicenter/adrian/local-omniverse/omniverse-vs-agent-backend/assets/shelf_rows.json")

# ---------------------------------------------------------------------------
# Incident spawn zones — rectangles on the ground plane (floor level) where
# incident objects (trash, spills, fire) can be randomly placed.
# Each zone is (x_min, x_max, z_min, z_max) for Y-up stages, in meters.
# These should be aisle / open-floor areas, NOT inside shelves.
# Edit or extend this list to match your store layout.
# ---------------------------------------------------------------------------
_INCIDENT_SPAWN_ZONES: list[tuple[float, float, float, float]] = _cfg.get("incident_spawn_zones",
[
    [-0.80, -0.20, -2.00, 10.00], # Main aisle
    [-6.20, -5.10, -1.80, 14.00] # Drinks aisle
])

carb.log_info(f"[UsdSpawner] Using incident spawn zones: {_INCIDENT_SPAWN_ZONES}")

# Incident asset keys — maps incident type name → asset key in ASSET_LIBRARY
INCIDENT_ASSETS: dict[str, str] = {
    "trash":  "trash",
    "spill":  "spilled_coffee",
}

# ---------------------------------------------------------------------------
# Warehouse crate configuration (visual side only — the backend tracks items, not crates).
# Crates are programmatic UsdGeom.Cube prims under CRATE_ROOT, each tagged with custom data
# unit_count / location ("dock"|"normal"|"robot"). A crate holds anonymous items (no SKU): at a location
# there are ceil(items there / crate_packing()) crates, so the same crate means the same unit count everywhere.
# ---------------------------------------------------------------------------
# Parent prim for crate prims Kit spawns.
CRATE_ROOT = "/World/Crates"
WAREHOUSE_CRATE_CAPACITY: int = int(_cfg.get("crate_capacity", 10))          # items/crate until the first state pull (see crate_packing)
WAREHOUSE_CRATE_SIZE = _cfg.get("warehouse_crate_size", [0.55, 0.40, 0.40])  # fallback cube [len, width, height], meters (x,y,z)
WAREHOUSE_CRATE_SLOTS: dict = _cfg.get("warehouse_crate_slots", {"dock": [], "normal": []})
for _loc, _slots in WAREHOUSE_CRATE_SLOTS.items():  # a repeated position is one physical slot: _next_free_slot sees it as taken
    _dup = len(_slots) - len({tuple(s[:3]) for s in _slots})
    if _dup:
        carb.log_warn(f"[UsdSpawner] warehouse_crate_slots['{_loc}']: {_dup} of {len(_slots)} slots repeat a position, only {len(_slots) - _dup} are usable")
WAREHOUSE_CRATE_ROTATIONS: dict = _cfg.get("warehouse_crate_rotations", {})  # location -> yaw degrees about the up (z) axis


WAREHOUSE_CAPACITY: dict[str, int] = {}
def set_warehouse_capacity(caps: dict | None) -> None:
    if caps:
        WAREHOUSE_CAPACITY.update({k: int(v) for k, v in caps.items()})


def crate_packing() -> int:
    """Items per crate, one number for the whole building (a crate keeps its size when it moves dock -> storage).

    max over locations of ceil(backend capacity / slot count), so full stock fits every location's slots. Keep
    capacity == slots x this (WarehouseConfig) or the roomier location shows empty slots when full. Until the first
    state pull we fall back to crate_capacity.
    """
    per_slot = {loc: -(-WAREHOUSE_CAPACITY[loc] // len(slots)) for loc, slots in WAREHOUSE_CRATE_SLOTS.items()
                if slots and WAREHOUSE_CAPACITY.get(loc)}
    return max(per_slot.values()) if per_slot else WAREHOUSE_CRATE_CAPACITY


_crate_usd_file = _cfg.get("warehouse_crate_usd_file", "")  # relative to usd_base, like ASSET_LIBRARY entries
WAREHOUSE_CRATE_USD: str = (_crate_usd_file if os.path.isabs(_crate_usd_file)
                            else os.path.join(_USD_BASE, _crate_usd_file)) if _crate_usd_file else ""

# Where a carried crate sits: it is re-created under `prim` with this local pose (translate in m, yaw in deg about z),
# so it moves with the robot without any per-frame follow.
_mount = _cfg.get("warehouse_robot_cargo_mount") or {}

try:
    CARGO_MOUNT_PRIM: str = _mount["prim"]
    CARGO_MOUNT_TRANSLATE: list = _mount["translate"]
    CARGO_MOUNT_YAW: float = float(_mount.get("yaw", 0.0))
except (KeyError, ValueError, TypeError) as err:
    carb.log_error(f"[USD_SPAWNER] Invalid/missing warehouse cargo mount config: {err}")
    raise ValueError(err)

def _round_slot_position(pos) -> tuple:
    return (round(pos[0], 3), round(pos[1], 3), round(pos[2], 3))


# slot position -> the robot stop that reaches it (optional 4th element of a slot, e.g. "normal1")
_SLOT_STOP: dict = {_round_slot_position(s): s[3] for slots in WAREHOUSE_CRATE_SLOTS.values() for s in slots if len(s) > 3}


def slot_stop(location: str, pos) -> str:
    """Robot stop for a crate slot; locations whose slots carry no tag are their own stop ('dock')."""
    return _SLOT_STOP.get(_round_slot_position(pos), location)


# Crates currently riding on the warehouse robot: {path on the robot: {asset_key, units, location, pos}},
# where location/pos is the slot they were taken from (for _put_crate).
_warehouse_cargo: dict = {}

ASSET_LIBRARY: dict[str, str] = {
    **{k: f"{_USD_BASE}/{f}" for k, f in [
        # Incidents
        ("spilled_coffee",           "Spilled_Coffee.usdz"),
        ("trash",                    "Trash.usdz"),
        # Tea & Milk Tea
        ("lipton_milktea",           "Lipton_Milktea.usdz"),
        ("lipton_iced_tea",          "Lipton_Fruit_Iced_Tea.usdz"),
        ("nittotea_milktea",         "NittoTea_Royal_Milktea.usdz"),
        ("freshdel_strawberry_tea",  "FreshDelight_Strawberry_MilkTea.usdz"),
        ("freshdel_coco_tea",        "FreshDelight_Coco_MilkTea.usdz"),
        ("dezheng_oolong_tea",       "De_Zheng_Roasted_Oolong_Milk_Tea.usdz"),
        ("afternoon_cream_milktea",  "AfternoonTeaTime_Heavy_Cream_Milktea.usdz"),
        ("afternoon_jasmine_tea",    "AfternoonTeaTime_Heavy_Cream_Jasmine_Milktea.usdz"),
        ("real_leaf_green_tea",      "Real_Leaf_Green_Tea_Gyokuro.usdz"),
        ("real_leaf_green_tea_pet",  "Real_Leaf_Green_Tea_Gyokuro_PET580.usdz"),
        ("chai_li_won_green_tea",    "Chai_Li_Won_Taiwanese_Green_Tea_PET975.usdz"),
        ("maixiang_black_tea",       "MaiXiang_Black_Tea_TP375.usdz"),
        ("yuancui_black_tea",        "yuancui_black_tea.usdz"),
        ("jasmine_guava_green_tea",  "JasmineTeaGarden_Guava_Lemon_Greentea.usdz"),
        ("jasmine_apple_black_tea",  "JasmineTeaGarden_Apple_Black_tea.usdz"),
        ("honey_apple_orange_tea",   "Honey_Apple_Orange_GreyTea.usdz"),
        ("green_drink",              "green_drink.usdz"),
        # Soy Milk & Oat
        ("uni_soymilk",              "Uni_Sunshine_SoyMilk.usdz"),
        ("uni_brownrice_milk",       "Uni_Sunshine_BrownRiceMilk.usdz"),
        ("kuangchuan_black_soymilk", "KuangChuan_Sugarfree_BlackSoyMilk.usdz"),
        ("kuangchuan_soymilk",       "KuangChuan_Milk_SoyMilk.usdz"),
        ("fuhang_soymilk",           "FuHang_SoyMilk_Unsweetened.usdz"),
        ("kuangchuan_soymilk_357",   "Kuang_Chuan_Unsweetened_SoyMilk_357ml.usdz"),
        ("quaker_soymilk_oat",       "Quaker_SoyMilkOatdrink.usdz"),
        ("agv_milk_oat",             "A_G_V_MilkOatdrink.usdz"),
        ("agv_honey_oat",            "A_G_V_HoneyOatdrink.usdz"),
        ("agv_milk_peanut",          "AGV_Milk_Peanut_Can340.usdz"),
        ("g_nut_milk",               "g_nut_milk.usdz"),
        # Juice & Yogurt
        ("jinjin_asparagus_juice",   "JinJin_Asparagus_Juice.usdz"),
        ("guava_mixed_juice",        "Fresh_Picked_Orchard_Guava_Mixed_Juice.usdz"),
        ("pomi_fruit_veg_juice",     "Pomi_Oneday_Fruit_Vegetable_Juice.usdz"),
        ("ab_strawberry_yogurt",     "ab_strawberry_yogurt.usdz"),
        # Sports & Water
        ("pocari_sweat",             "A_Pocari_Sweat_PET580.usdz"),
        ("supersup_sports_drink",    "A_SuperSup_Sports_Drink_PET590.usdz"),
        ("heysong_fin_drink",        "A_HeySong_FIN_Supply_Drink_PET580.usdz"),
        ("staycool_charcoal_water",  "StayCool_Alkaline_Bamboo_Charcoal_Water_PET700.usdz"),
        ("uni_h2o_water",            "UNI_H2O_Pure_Water_PET600.usdz"),
        ("ufc_coconut_water",        "UFC_Refresh_CoconutWater.usdz"),
        # Snacks (primary)
        ("pringles_cheese",          "Pringles_Cheese_Flavor_Potato_Chips.usdz"),
        ("pringles_bbq",             "Pringles_Charcoal_BBQ_Flavor_Large.usdz"),
        ("pringles_pizza",           "Pringles_Pizza_Flavor_Large.usdz"),
        ("pringles_lobster",         "Pringles_Spicy_Stir-Fried_Garlic_Lobster_Flavor_Potato_Chips.usdz"),
        ("cheetos_double_cheese",    "Cheetos_Double_Cheese_Flavor_Corn_Stick.usdz"),
        ("guai_guai_coconut",        "Guai_Guai_Coconut_Flavor_Large.usdz"),
        # Noodles
        ("uni_minced_meat_noodle",   "Uni_Noodles_Minced_Meat_Flavor_Bowl.usdz"),
        ("uni_braised_beef_noodle",  "Uni_Noodles_Green_Onion_Braised_Beef_Flavor_Bowl.usdz"),
        ("manhan_beef_noodles",      "A_ManHan_Green_Onion_Braised_Beef_Noodles.usdz"),
        ("grab_beef_veg_noodle",     "Grab_Cup_Noodles_Beef_and_Vegetable_Flavor.usdz"),
        ("grab_pork_spinach_noodle", "Grab_Cup_Noodles_Minced_Pork_and_Spinach_Flavor.usdz"),
        ("ramen_do_miso",            "Ramen_Do_Japanese_Miso_Flavor.usdz"),
        ("ramen_do_tonkatsu",        "Ramen_Do_Japanese_Tonkatsu_Flavor.usdz"),
        ("ahq_red_pepper_noodle",    "A_Ah_Q_Cup_Noodles_Red_Pepper_Beef_Flavor.usdz"),
        ("ahq_seafood_noodle",       "Ah_Q_Cup_Noodles_Fresh_Seafood_Flavor.usdz"),
        ("double_bang_satay_noodle", "Double_Bang_Satay_Hotpot_Soup_Noodles.usdz"),
        ("weili_soybean_noodle",     "A_Wei_Li_Fried_Soybean_Paste_Noodles_Bowl.usdz"),
        ("yidu_beef_noodle",         "Yidu_Zan_Aged_Jar_Beef_Noodles.usdz"),
        # Food
        ("royal_deli_braised_egg",   "Royal_Deli_Shian_Farm_Fragrant_Braised_Egg_White_Diced.usdz"),
        ("taiwanese_braised_veg",    "Taiwanese_Braised_Dish_Seasonal_Vegetables.usdz"),
        ("manhan_garlic_sausages",   "ManHan_Mini_Sausages_Garlic_Flavor.usdz"),
        # Props (primary)
        ("recycle_bin",              "recycle-bin.usdz"),
        ("shelf",                    "shelf.usdz"),
        ("crate",                    "crate.usdz"),
        ("container",                    "container.usdz"),
    ]},
    **{k: f"{_USD_BASE}/{f}" for k, f in [
        # 7-Eleven CSV: alcoholic_beverages
        ("bar_beer",                   "bar_beer.usdz"),
        ("Heineken_beer",              "Heineken_beer.usdz"),
        ("taiwan_beer",                "taiwan_beer.usdz"),
        ("yebisu_beer",                "yebisu_beer.usdz"),
        # 7-Eleven CSV: beverages
        ("asparagus_juice",            "asparagus_juice.usdz"),
        ("Bce_juice",                  "Bce_juice.usdz"),
        ("black_milk_tea",             "black_milk_tea.usdz"),
        ("coca_cola_original_taste_special_edition","coca_cola_original_taste_special_edition.usdz"),
        ("coke_original_flavor_can",   "coke_original_flavor_can.usdz"),
        ("creamy_caffe",               "creamy_caffe.usdz"),
        ("extra_dark_roast",           "extra_dark_roast.usdz"),
        ("heysong_can",                "heysong_can.usdz"),
        ("konjac_drink",               "konjac_drink.usdz"),
        ("master_dark_roast",          "master_dark_roast.usdz"),
        ("mikku",                      "mikku.usdz"),
        ("monster",                    "monster.usdz"),
        ("mon_passion_latte",          "mon_passion_latte.usdz"),
        ("mon_passion_mocha",          "mon_passion_mocha.usdz"),
        ("MrBrown_coffee",             "MrBrown_coffee.usdz"),
        ("nescafe",                    "nescafe.usdz"),
        ("no_sugar_soymilk",           "no_sugar_soymilk.usdz"),
        ("oatside",                    "oatside.usdz"),
        ("oatside_coffee_latte",       "oatside_coffee_latte.usdz"),
        ("orangeade",                  "orangeade.usdz"),
        ("ovaltine",                   "ovaltine.usdz"),
        ("pepsi",                      "pepsi.usdz"),
        ("powerbomb_energy_drink",     "powerbomb_energy_drink.usdz"),
        ("premium_milk_tea",           "premium_milk_tea.usdz"),
        ("pure_coconut_juice_can",     "pure_coconut_juice_can.usdz"),
        ("redbull",                    "redbull.usdz"),
        ("red_tea_drink",              "red_tea_drink.usdz"),
        ("smart_c_oshi_oshi",          "smart_c_oshi_oshi.usdz"),
        ("sprite_can",                 "sprite_can.usdz"),
        ("uni_fresh_milk",             "uni_fresh_milk.usdz"),
        ("vitali_drink",               "vitali_drink.usdz"),
        ("Yogu_yogu",                  "Yogu_yogu.usdz"),
        # 7-Eleven CSV: conserved_food
        ("canned_pork_curry",          "canned_pork_curry.usdz"),
        ("canned_vegetables",          "canned_vegetables.usdz"),
        ("roast_eel_can",              "roast_eel_can.usdz"),
        ("valda_candy",                "valda_candy.usdz"),
        # 7-Eleven CSV: fresh_food
        ("banana",                     "banana.usdz"),
        ("beef_tap_burrito",           "beef_tap_burrito.usdz"),
        ("cheese_ham_and_egg_sandwich","cheese_ham_and_egg_sandwich.usdz"),
        ("croissant",                  "croissant.usdz"),
        ("fresh_fruit",                "fresh_fruit.usdz"),
        ("goldilocks_butter_cake_slice","goldilocks_butter_cake_slice.usdz"),
        ("grilled_mentaiko_and_salmon","grilled_mentaiko_and_salmon.usdz"),
        ("lee_kum_kee_sauce",          "lee_kum_kee_sauce.usdz"),
        ("lee_kum_kee_spicy_sauce",    "lee_kum_kee_spicy_sauce.usdz"),
        ("salmon_and_salmon_rice",     "salmon_and_salmon_rice.usdz"),
        ("spiced_ham_and_cheese_sandwich","spiced_ham_and_cheese_sandwich.usdz"),
        ("yoghurt_6g",                 "yoghurt_6g.usdz"),
        # 7-Eleven CSV: instant_noodles
        ("prince_noodles_bowl",        "prince_noodles_bowl.usdz"),
        # 7-Eleven CSV: snacks
        ("chips_ahoy",                 "chips_ahoy.usdz"),
        ("choco_rolls",                "choco_rolls.usdz"),
        ("hi_chew_bubble_gum",         "hi_chew_bubble_gum.usdz"),
        ("mango_jelly",                "mango_jelly.usdz"),
        ("meiji_cocoa95",              "meiji_cocoa95.usdz"),
        ("milk_peanut_soup",           "milk_peanut_soup.usdz"),
        ("pocky",                      "pocky.usdz"),
        ("pringles_original_mini",     "pringles_original_mini.usdz"),
        ("pudding",                    "pudding.usdz"),
        # 7-Eleven CSV: utility
        ("anti_bacterial_wipes",       "anti_bacterial_wipes.usdz"),
        ("cerave",                     "cerave.usdz"),
        ("gillette",                   "gillette.usdz"),
        ("pomade",                     "pomade.usdz"),
        ("umbrella_blue",              "umbrella_blue.usdz"),
        ("umbrella_gray",              "umbrella_gray.usdz"),

    ]},
    **{k: f"{_USD_ASSETS}/{f}" for k, f in [
        # Snacks (USD-Assets)
        ("lays_bags",                "Lays_Bags.usdz"),
        ("lays_cheddar",             "Lays_Cheddar.usdz"),
        ("lays_chile_limon",         "Lays_Chile_Limon.usdz"),
        ("lays_classic",             "Lays_Classic.usdz"),
        ("lays_dill_pickle",         "Lays_Dill_Pickle.usdz"),
        ("lays_flaming_hot",         "Lays_Flaming_Hot.usdz"),
        ("lays_sweet_bbq",           "Lays_Sweet_BBQ.usdz"),
        ("doritos_blue_cool_ranch",  "Doritos_blue_cool_ranch.usdz"),
        ("doritos_nacho",            "Doritos_Nacho.usdz"),
        ("doritos_flaming_hot",      "Doritos_Flamin_Hot_Nacho.usdz"),
        ("doritos_blazin_buffalo_ranch", "Doritos_Blazin_Buffalo_Ranch.usdz"),
        ("doritos_bags",             "Doritos_bags.usdz"),
        ("doritos_bbq",              "Doritos_bbq.usdz"),
        ("doritos_nacho_cheese",     "Doritos_Nacho_Cheese.usdz"),
        ("cheetos_flaming_hot",      "Cheetos_Flaming_Hot.usdz"),
        ("cheetos_puffs",            "Cheetos_Puffs.usdz"),
        ("cheetos_cheddar_jalapeno", "Cheetos_Cheddar_Jalapeno.usdz"),
        ("calbee_chips",             "Calbee_Chips.usdz"),
        ("calbee_hot_spicy_potato_chips", "Calbee_Hot__Spicy_Potato_Chips.usdz"),
        ("calbee_potato_chips_pizza", "Calbee_Potato_Chips_Pizza.usdz"),

        # Props (USD-Assets)
        ("wine_bottles",             "Wine_bottles.usdz"),
        ("liquor_bottles",           "Liquor_bottles.usdz"),
    ]},
}


# ---------------------------------------------------------------------------
# Inventory file — persists spawned prims across extension reloads/restarts.
# Format: { "/World/prim_path": { "asset_key": "...", "asset_name": "...",
#                                 "usd_path": "...", "position": [x,y,z] } }
# ---------------------------------------------------------------------------

# Brand groups: brand prefix → list of asset keys with that prefix.
# e.g. "pringles" → ["pringles_cheese","pringles_bbq","pringles_pizza","pringles_lobster"]
# Enables "delete all pringles" to match every pringles variant.
_BRAND_GROUPS: dict = {}
for _k in ASSET_LIBRARY:
    _parts = _k.split("_")
    for _n in range(1, len(_parts)):
        _prefix = "_".join(_parts[:_n])
        _BRAND_GROUPS.setdefault(_prefix, []).append(_k)
_BRAND_GROUPS = {k: v for k, v in _BRAND_GROUPS.items() if len(v) > 1}



# ---------------------------------------------------------------------------
# Persistent rotation corrections (saved/loaded from JSON)
# ---------------------------------------------------------------------------
# Per-asset spawn rotation corrections.
# Some USDZ assets are authored with a non-standard "up" axis and appear
# "fallen" when spawned.  These corrections are composed on top of any
# world-rotation inherited from the replaced prim.
#
# Format: prim_name → (axis_vec3, angle_degrees)
# The rotation is applied as: effective_rot = inherited_rot * correction_rot
#
# How to find the right correction:
#   Inspect the spawned item's bbox.  If X-span >> Y-span the asset is
#   authored X-up → rotate +90° around Z to stand it upright (X→Y).
#   If Y-span >> Z-span but item looks tilted, try ±90° around X or Y.
# Per-asset spawn rotation corrections.
# Each entry is a LIST of (axis_vec3, angle_degrees) applied in order.
# Corrections are composed on top of any world-rotation inherited from the replaced prim.
#
# How to find the right values:
#   1. After a replace, select the spawned prim in the Kit viewport.
#   2. Press R to activate the rotate gizmo.  Spin around Y to fix face direction.
#   3. Read the resulting xformOp:orient quaternion in the Properties panel.
#   4. Convert or just try ±90° / 180° around Y until it faces the shelf correctly.
#
# Correction 1 — stand up:  -90° around Z maps X-axis (long axis) → -Y (vertical).
# Correction 2 — face fix:   rotate around Y to point the front face toward the aisle.
#   Try 0, 90, -90, or 180 degrees.  Change only this value while iterating.

# JSON file lives alongside this module so edits survive extension reloads.
# Format: { "prim_name": { "euler_x": 0, "euler_y": 90, "euler_z": -90 } }
_ROTATION_CORRECTIONS_PATH = os.path.join(os.path.dirname(__file__), "rotation_corrections.json")


def _load_rotation_corrections() -> dict:
    """Load saved Euler rotation corrections from JSON, return empty dict on failure."""
    try:
        if os.path.exists(_ROTATION_CORRECTIONS_PATH):
            with open(_ROTATION_CORRECTIONS_PATH, "r") as f:
                data = json.load(f)
            carb.log_info(f"[UsdSpawner] Loaded rotation_corrections.json ({len(data)} entries)")
            return data
    except Exception as exc:
        carb.log_warn(f"[UsdSpawner] Could not load rotation_corrections.json: {exc}")
    return {}


def _save_rotation_corrections(corrections: dict) -> None:
    """Persist rotation corrections dict to JSON file."""
    try:
        with open(_ROTATION_CORRECTIONS_PATH, "w") as f:
            json.dump(corrections, f, indent=2)
        carb.log_info(f"[UsdSpawner] Saved rotation_corrections.json ({len(corrections)} entries)")
    except Exception as exc:
        carb.log_warn(f"[UsdSpawner] Could not save rotation_corrections.json: {exc}")


# ---------------------------------------------------------------------------
# Persistent scale corrections (saved/loaded from JSON)
# ---------------------------------------------------------------------------
# Format: { "prim_name": { "scale_x": 1.0, "scale_y": 1.0, "scale_z": 1.0 } }
# When a key exists here it is applied as a scale op on the outer Xform.
_SCALE_CORRECTIONS_PATH = os.path.join(os.path.dirname(__file__), "scale_corrections.json")


def _load_scale_corrections() -> dict:
    """Load saved scale corrections from JSON, return empty dict on failure."""
    try:
        if os.path.exists(_SCALE_CORRECTIONS_PATH):
            with open(_SCALE_CORRECTIONS_PATH, "r") as f:
                data = json.load(f)
            carb.log_info(f"[UsdSpawner] Loaded scale_corrections.json ({len(data)} entries)")
            return data
    except Exception as exc:
        carb.log_warn(f"[UsdSpawner] Could not load scale_corrections.json: {exc}")
    return {}


def _save_scale_corrections(corrections: dict) -> None:
    """Persist scale corrections dict to JSON file."""
    try:
        with open(_SCALE_CORRECTIONS_PATH, "w") as f:
            json.dump(corrections, f, indent=2)
        carb.log_info(f"[UsdSpawner] Saved scale_corrections.json ({len(corrections)} entries)")
    except Exception as exc:
        carb.log_warn(f"[UsdSpawner] Could not save scale_corrections.json: {exc}")


# Reverse map: USD filename stem → asset key.
# e.g. "NittoTea_Royal_Milktea" → "nittotea_milktea"
# Used to scan stage for prims matching a given asset key.
_STEM_TO_KEY: dict = {}
_KEY_TO_STEM: dict = {}
for _k, _fp in ASSET_LIBRARY.items():
    _stem = os.path.splitext(os.path.basename(_fp))[0]
    _STEM_TO_KEY[_stem] = _k
    _STEM_TO_KEY[_stem.replace("-", "_")] = _k
    _KEY_TO_STEM[_k] = _stem
_STEM_TO_KEY_LOWER: dict[str, str] = {k.lower(): v for k, v in _STEM_TO_KEY.items()}


def _custom_data(prim, key: str, default=""):
    """prim customData lookup. GetCustomDataByKey takes only the key in this USD build (no default)."""
    v = prim.GetCustomDataByKey(key)
    return default if v is None else v


def _resolve_prim_key(prim_name: str) -> str | None:
    """Map a stage prim name (with optional numeric suffix) to an asset_key."""
    base = re.sub(r"_\d+$", "", prim_name)

    # First allow direct asset-key prim names used by spawned items, e.g.
    # /World/pringles_bbq_10 -> pringles_bbq.
    for candidate in (
        prim_name,
        base,
        prim_name.replace("-", "_"),
        base.replace("-", "_"),
    ):
        if candidate in ASSET_LIBRARY:
            return candidate
        lower_candidate = candidate.lower()
        if lower_candidate in ASSET_LIBRARY:
            return lower_candidate

    return (
        _STEM_TO_KEY.get(prim_name)
        or _STEM_TO_KEY.get(base)
        or _STEM_TO_KEY.get(prim_name.replace("-", "_"))
        or _STEM_TO_KEY.get(base.replace("-", "_"))
        or _STEM_TO_KEY_LOWER.get(prim_name.lower())
        or _STEM_TO_KEY_LOWER.get(base.lower())
        or _STEM_TO_KEY_LOWER.get(prim_name.replace("-", "_").lower())
        or _STEM_TO_KEY_LOWER.get(base.replace("-", "_").lower())
    )


def _gap_cluster(
    floors: list[tuple[str, float]], tolerance: float
) -> list[list[tuple[str, float]]]:
    """Gap-based clustering (ascending sort) — splits where consecutive gap > tolerance."""
    floors = sorted(floors, key=lambda x: x[1])
    clusters: list[list[tuple[str, float]]] = []
    cur: list[tuple[str, float]] = [floors[0]]
    for path, z in floors[1:]:
        if z - cur[-1][1] <= tolerance:
            cur.append((path, z))
        else:
            clusters.append(cur)
            cur = [(path, z)]
    clusters.append(cur)
    return clusters
