# Nav2 Costmap Filters

Custom and configured Nav2 costmap filter plugins for the Unitree Go2, designed to work with masks exported by [SLAM Map Editor](https://github.com/MiftahulSN/slam-map-editor).

## Packages

| Package | Type | Purpose | Costmap |
|---|---|---|---|
| [`filter_passable`](filter_passable/) | Custom plugin | Clears all cost in designated passable zones | Global + Local |
| [`filter_guidance`](filter_guidance/) | Custom plugin | Raises surrounding cost to guide planner through preferred paths | Global only |
| [`filter_keepout`](filter_keepout/) | Config only | Nav2 built-in KeepoutFilter — blocks navigation in restricted zones | Global + Local |
| [`filter_speed`](filter_speed/) | Config only | Nav2 built-in SpeedFilter — enforces speed limits per zone | Global **or** Local |

## Filter Execution Order

Filters run after the standard costmap layers. Order matters — later filters can override earlier ones:

```
1. static_layer    → loads map
2. obstacle_layer  → processes LIDAR scans
3. inflation_layer → inflates obstacle costs
4. keepout_filter  → adds cost in restricted zones
5. passable_filter → clears cost in passable zones (overrides everything above)
6. guidance_filter → raises cost around guidance paths (global only)
```

## Combined Configuration Example

```yaml
global_costmap:
  global_costmap:
    ros__parameters:
      filters: ["keepout_filter", "passable_filter", "guidance_filter"]
      keepout_filter:
        plugin: "nav2_costmap_2d::KeepoutFilter"
        enabled: true
        filter_info_topic: "/keepout_costmap_filter_info"
      passable_filter:
        plugin: "passable_filter::PassableFilter"
        enabled: true
        filter_info_topic: "/passable_costmap_filter_info"
      guidance_filter:
        plugin: "guidance_filter::GuidanceFilter"
        enabled: true
        filter_info_topic: "/guidance_costmap_filter_info"
        buffer_radius: 5
        surround_cost: 5

local_costmap:
  local_costmap:
    ros__parameters:
      filters: ["keepout_filter", "passable_filter"]
      keepout_filter:
        plugin: "nav2_costmap_2d::KeepoutFilter"
        enabled: true
        filter_info_topic: "/keepout_costmap_filter_info"
      passable_filter:
        plugin: "passable_filter::PassableFilter"
        enabled: true
        filter_info_topic: "/passable_costmap_filter_info"
```

## Build

```bash
cd /path/to/ros2_ws
colcon build --packages-select \
  passable_filter \
  guidance_filter
source install/setup.bash
```

`filter_keepout` and `filter_speed` are config-only packages — they contain parameter files for Nav2 built-in filters and don't need compilation.

## Mask Workflow

1. Create or edit zones in [SLAM Map Editor](https://github.com/MiftahulSN/slam-map-editor)
2. Export masks (keepout, passable, guidance, speed) — each as PGM + YAML
3. Launch the corresponding mask server and filter info server nodes with the exported YAML
4. The filter plugins subscribe to the mask topics and apply their logic on each costmap tick

All masks use `mode: trinary` by default except speed masks which require `mode: scale`.

## Workspace Structure

```
src/
├── filter_passable/          # Custom plugin — clears passable zones
│   ├── include/
│   ├── src/
│   └── config/
├── filter_guidance/          # Custom plugin — guides planner via cost valley
│   ├── include/
│   ├── src/
│   └── config/
├── filter_keepout/           # Config — Nav2 built-in keepout filter
│   └── params_keepout.yaml
├── filter_speed/             # Config — Nav2 built-in speed filter
│   └── params_speed.yaml
└── README.md
```
