# Keepout Filter Parameters

Nav2 built-in keepout filter configuration for masks exported by [SLAM Map Editor](https://github.com/MiftahulSN/slam-map-editor).

## Mask Encoding

| PGM Pixel | OccupancyGrid (trinary mode) | Meaning |
|:---:|:---:|---|
| `0` | `100` | Keepout zone (blocked) |
| `254` | `0` | Free (passable) |

`keepout_mask.yaml` uses default `mode: trinary` — no special YAML settings needed.

## Files

- `params_keepout.yaml` — Nav2 parameter file (2 nodes)

## Nav2 Plugin Configuration

Add the keepout filter to your costmap plugins list and configure it:

```yaml
global_costmap:
  global_costmap:
    ros__parameters:
      filters: ["keepout_filter"]
      keepout_filter:
        plugin: "nav2_costmap_2d::KeepoutFilter"
        enabled: True
        filter_info_topic: "/keepout_costmap_filter_info"

local_costmap:
  local_costmap:
    ros__parameters:
      filters: ["keepout_filter"]
      keepout_filter:
        plugin: "nav2_costmap_2d::KeepoutFilter"
        enabled: True
        filter_info_topic: "/keepout_costmap_filter_info"
```
