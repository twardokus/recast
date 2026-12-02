# Example channel maps

Small channel maps in the CSV format that the simulator's `spatial-replay` channel model reads (`--channel-model spatial-replay --channel-map-csv <file>`). They show the format and exercise the replay path. They are not used by any result in `paper-results/`, which uses the built-in stochastic channel.

| File | Contents | Use |
|---|---|---|
| `deterministic_spatial_smoke_channel_map.csv` | Two free-space links on a 10 m grid, in the deterministic backend's local frame | Runs as is with `experiments/configs/deterministic.conf`; see "Channel Models" in the top-level README |
| `bailey_free_space_smoke_channel_map.csv` | 40 free-space links sampled from a SUMO road network | Format reference |
| `bailey_sionna_one_link_smoke_channel_map.csv` | One link ray traced with stock Sionna RT on the same network | Format reference |

The two `bailey_*` maps are in SUMO coordinates of the Bailey network named in their headers, which is not part of this release. They were made with `tools/generate_sionna_channel_map.py`, which builds a map for any SUMO network and matching Sionna scene; it needs Sionna RT, and a GPU is recommended.

Each file starts with `#` metadata lines (cell size, coordinate frame, and for SUMO maps the scene origin and source network), followed by one row per directed link between grid cells: whether the packet is delivered, distance, path gain, RSS, SINR, and packet success probability. At run time, each transmission uses the row for the sender's and receiver's nearest cells; a cell pair missing from the map counts as not delivered.
