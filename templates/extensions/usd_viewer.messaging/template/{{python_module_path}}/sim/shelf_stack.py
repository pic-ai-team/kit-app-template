"""Pure shelf-slot math for stackable items (no omni/pxr imports, so it is testable outside Kit).

Fill order is back -> front, then layer (bottom -> top), then column along the width direction;
delete order is its exact reverse (front-most row, top layer, last column), so a stack never gets a hole.
"""


def layers(clearance: float, item_h: float, stackable: bool) -> int:
    """How many items fit on top of each other in `clearance` m."""
    return max(1, int(clearance / item_h + 1e-6)) if stackable and item_h > 0 else 1


def zone_layout(groups, target_key, shelf_width, margin=0.02):
    """Where `target_key` sits along a shelf. groups = [(asset_key, item_w, facings)] left to right.

    Product groups are spread evenly over the shelf (no padding at either end). Returns (start offset, facings, zone width),
    or None when the products do not fit, or `target_key` is not on the shelf."""
    widths = [w * f + margin * (f - 1) for _, w, f in groups]
    free = max(0.0, shelf_width - sum(widths))
    if free <= 0.0:
        return None
    gap = free / max(1, len(groups) - 1)
    offset = 0.0
    for (key, _, facings), width in zip(groups, widths):
        if key == target_key:
            return offset, facings, width
        offset += width + gap
    return None


def grid_slots(anchor, width_dir, depth_dir, zone_start, facings, item_w, item_d, item_h, depth_rows, n_layers, elev_off, margin=0.02):
    """Slots of one shelf zone in fill order. depth_dir points back -> front, so row 0 is the back."""
    slots = []
    for row in range(depth_rows):
        d = row * (item_d + margin) + item_d / 2.0
        for layer in range(n_layers):
            for col in range(facings):
                w = zone_start + col * (item_w + margin) + item_w / 2.0
                slots.append({"pos": (anchor[0] + width_dir[0] * w + depth_dir[0] * d,
                                      anchor[1] + width_dir[1] * w + depth_dir[1] * d,
                                      anchor[2] + elev_off + layer * item_h),
                              "row_index": row})
    return slots


def delete_key(pos, width_dir, depth_dir):
    """max() of this over a shelf zone's items is the one to delete next: front-most, top-most, last column."""
    return (round(pos[0] * depth_dir[0] + pos[1] * depth_dir[1], 3), round(pos[2], 3), round(pos[0] * width_dir[0] + pos[1] * width_dir[1], 3))


if __name__ == "__main__":  # python shelf_stack.py
    assert layers(0.24, 0.11, True) == 2 and layers(0.24, 0.11, False) == 1 and layers(0.24, 0.30, True) == 1
    assert layers(0.24, 0.08, True) == 3  # 3 * 0.08 == 0.24 despite float noise
    assert zone_layout([("a", 0.1, 2), ("b", 0.2, 1), ("c", 0.1, 1)], "a", 1.0) == (0.0, 2, 0.1 * 2 + 0.02)
    start, f, w = zone_layout([("a", 0.1, 2), ("b", 0.2, 1), ("c", 0.1, 1)], "c", 1.0)
    assert abs(start + w - 1.0) < 1e-9 and f == 1  # last group ends flush with the shelf end
    assert zone_layout([("a", 0.6, 1), ("b", 0.6, 1)], "a", 1.0) is None  # does not fit
    assert zone_layout([("a", 0.5, 1)], "a", 1.0) == (0.0, 1, 0.5)  # single product: no division by zero
    assert zone_layout([("a", 0.5, 1)], "x", 1.0) is None
    wd, dd = (-1.0, 0.0, 0.0), (0.0, 1.0, 0.0)  # rack_5B
    s = grid_slots((0.0, 0.0, 1.0), wd, dd, 0.0, 2, 0.1, 0.1, 0.1, 2, 2, 0.5)
    assert len(s) == 8
    assert [x["row_index"] for x in s] == [0] * 4 + [1] * 4  # back row first
    assert [round(x["pos"][2], 3) for x in s[:4]] == [1.5, 1.5, 1.6, 1.6]  # layer 0 across, then layer 1
    assert s[0]["pos"][1] < s[4]["pos"][1]  # row 0 is further back along depth_dir
    keys = [delete_key(x["pos"], wd, dd) for x in s]
    assert max(keys) == keys[-1] and sorted(keys) == keys  # delete order is the exact reverse of fill order
    wd, dd = (1.0, 0.0, 0.0), (0.0, -1.0, 0.0)  # rack_6A: depth runs towards -y
    s = grid_slots((0.0, 0.0, 0.0), wd, dd, 0.0, 2, 0.1, 0.1, 0.1, 2, 2, 0.0)
    keys = [delete_key(x["pos"], wd, dd) for x in s]
    assert sorted(keys) == keys and max(keys) == keys[-1]
    print("shelf_stack ok")
