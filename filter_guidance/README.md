# Guidance Filter

Nav2 costmap filter plugin that **raises cost around guidance zones** to make the global planner prefer guidance paths without blocking alternatives.

Works with masks exported by [SLAM Map Editor](https://github.com/MiftahulSN/slam-map-editor).

## How It Works

`GuidanceFilter` creates a "cost valley" by BFS-dilating guidance zone cells outward by `buffer_radius` steps, then applying `surround_cost` to the buffer zone. The planner sees low cost in guidance zones and slightly higher cost around them — preferring guidance paths while still able to deviate.

```
Without guidance:          With guidance filter:
                           
0  0  0  0  0  0          0  0  0  0  0  0
0  0  0  0  0  0          0  5  5  5  5  0   ← buffer zone (cost raised)
0  0  0  0  0  0          0  5  0  5  0  0   ← guidance line (cost unchanged)
0  0  0  0  0  0          0  5  5  5  5  0   ← buffer zone (cost raised)
0  0  0  0  0  0          0  0  0  0  0  0
```

**Global costmap only** — the local costmap is left untouched so the controller can react to dynamic obstacles freely.

### Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `buffer_radius` | `int` | `5` | BFS expansion steps around guidance zones |
| `surround_cost` | `int` | `5` | Cost value applied to buffer zone cells |

At 0.05m resolution, `buffer_radius: 5` = 0.25m on each side of the guidance line.

## Mask Encoding

| PGM Pixel | OccupancyGrid (trinary mode) | Filter Action |
|:---:|:---:|---|
| `254` (white) | `0` (free) | Guidance zone — cost unchanged |
| `0` (black) | `100` (occupied) | Non-guidance — may become buffer zone |

`guidance_mask.yaml` uses default `mode: trinary` — no special YAML settings needed.

## Files

- `config/params_guidance.yaml` — Nav2 parameter file (2 nodes: mask server + filter info server)
- `config/plugins_guidance.xml` — pluginlib manifest

## Nav2 Plugin Configuration

Add the guidance filter to your **global costmap** only:

```yaml
global_costmap:
  global_costmap:
    ros__parameters:
      filters: ["guidance_filter"]
      guidance_filter:
        plugin: "guidance_filter::GuidanceFilter"
        enabled: true
        filter_info_topic: "/guidance_costmap_filter_info"
        buffer_radius: 5
        surround_cost: 5
```

## ROS 2 Topics

| Topic | Type | Description |
|---|---|---|
| `/guidance_costmap_filter_info` | `nav2_msgs/CostmapFilterInfo` | Filter metadata |
| `/guidance_filter_mask` | `nav_msgs/OccupancyGrid` | Guidance zone mask grid |
