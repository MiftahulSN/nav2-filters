# Passable Filter Parameters

Nav2 costmap filter plugin that **clears all cost in designated passable zones**, allowing the robot to navigate through areas blocked by LIDAR-detected obstacles and static map walls.

Works with masks exported by [SLAM Map Editor](https://github.com/MiftahulSN/slam-map-editor).

## How It Works

`PassableFilter` runs **after all other costmap layers** (static, obstacle, inflation). Wherever the mask marks a passable zone, the filter overwrites the costmap cell to `FREE_SPACE` (cost 0).

```
Costmap2D Update Cycle
──────────────────────
1. static_layer    → marks walls/edges as occupied
2. obstacle_layer  → marks LIDAR hits as obstacles
3. inflation_layer → inflates obstacle costs outward
4. passable_filter → CLEARS cost in passable zones ← runs last, wins
```

The filter reuses Nav2's `CostmapFilterInfo` + `MapServer` mask pipeline. It subscribes to a `CostmapFilterInfo` topic for metadata, then to an `OccupancyGrid` mask topic. On each costmap tick, cells where the mask is free (OG `0`) are cleared to `FREE_SPACE`.

## Mask Encoding

| PGM Pixel | OccupancyGrid (trinary mode) | Filter Action |
|:---:|:---:|---|
| `254` (white) | `0` (free) | **Clear to `FREE_SPACE`** |
| `0` (black) | `100` (occupied) | Do nothing |

`passable_mask.yaml` uses default `mode: trinary` — no special YAML settings needed.

> The SLAM Map Editor "Download Passable Only" export produces masks already encoded correctly.

## Files

- `config/params_passable.yaml` — Nav2 parameter file (2 nodes: mask server + filter info server)
- `config/plugins_passable.xml` — pluginlib manifest

## Nav2 Plugin Configuration

Add the passable filter to your costmap plugins list and configure it:

```yaml
global_costmap:
  global_costmap:
    ros__parameters:
      filters: ["keepout_filter", "passable_filter"]
      passable_filter:
        plugin: "passable_filter::PassableFilter"
        enabled: true
        filter_info_topic: "/passable_costmap_filter_info"

local_costmap:
  local_costmap:
    ros__parameters:
      filters: ["keepout_filter", "passable_filter"]
      passable_filter:
        plugin: "passable_filter::PassableFilter"
        enabled: true
        filter_info_topic: "/passable_costmap_filter_info"
```

## Safety Considerations

- **Keep passable zones narrow** > oversized zones clear obstacle detection in unintended areas.
- **Dynamic obstacles are also cleared** > a person in a passable zone will not be detected.
- **Collision monitor** > consider enabling with a tight stop polygon (~0.25m) as a safety net.

## ROS 2 Topics

| Topic | Type | Description |
|---|---|---|
| `/passable_costmap_filter_info` | `nav2_msgs/CostmapFilterInfo` | Filter metadata |
| `/passable_filter_mask` | `nav_msgs/OccupancyGrid` | Passable zone mask grid |
