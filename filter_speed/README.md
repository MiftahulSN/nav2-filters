# Speed Filter Parameters

Nav2 built-in speed filter configuration for masks exported by [SLAM Map Editor](https://github.com/MiftahulSN/slam-map-editor).

## Mask Encoding

Greyscale encoding where **darker = more restriction**.

| PGM Pixel | Speed Limit | OccupancyGrid (scale mode) | Calculated Speed |
|:---:|---|:---:|---|
| `255` (white) | No restriction | `0` | `0 × -1 + 100 = 100%` |
| `128` (grey) | 50% max speed | `~50` | `50 × -1 + 100 = 50%` |
| `0` (black) | Fully stopped | `100` | `100 × -1 + 100 = 0%` |

`speed_mask.yaml` **must** use:
```yaml
mode: scale
occupied_thresh: 1.0
free_thresh: 0.0
```

The SLAM Map Editor exports `speed_mask.yaml` with these settings automatically.

## Files

- `params_speed.yaml` — Nav2 parameter file (2 nodes)

## Nav2 Plugin Configuration

Add the speed filter to your costmap plugins list and configure the controller server. **NOTE** that you only need to choose option 1 or option 2, **not** both global & local costmap.

### option 1 : global 

```yaml
global_costmap:
  global_costmap:
    ros__parameters:
      filters: ["speed_filter"]
      speed_filter:
        plugin: "nav2_costmap_2d::SpeedFilter"
        enabled: True
        filter_info_topic: "/speed_costmap_filter_info"
        speed_limit_topic: "/speed_limit"

controller_server:
  controller_server:
    ros__parameters:
      speed_limit_topic: "/speed_limit"
```

### option 2 : local

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      filters: ["speed_filter"]
      speed_filter:
        plugin: "nav2_costmap_2d::SpeedFilter"
        enabled: True
        filter_info_topic: "/speed_costmap_filter_info"
        speed_limit_topic: "/speed_limit"

controller_server:
  controller_server:
    ros__parameters:
      speed_limit_topic: "/speed_limit"
```

