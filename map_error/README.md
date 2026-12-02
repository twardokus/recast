# Map-error study (Fig. 5)

Scripts for the map-error study in the paper (Fig. 5). The study measures how errors in the digital twin's building map (removed, resized, moved, or re-materialed buildings) change V2V link quality and the safety outcome of the mined conflict scenarios. The same scenarios are simulated on the original map and on each perturbed map, with the same seeds.

**This study cannot be run from this repository alone.** Its first two stages need the Unity project and a GPU, and their outputs (the study package that `fig5.py` reads) are not included. The scripts document how Fig. 5 was produced. They are not part of `paper-results/` or the artifact evaluation.

## Pipeline

1. **Build the maps** (needs the Unity project, available from the authors upon request).
   - `pipeline/pick_targets.py` finds, for each mined scenario, the building that blocks the most sightlines between the two conflicting approaches.
   - `pipeline/make_perturbations.py` writes the study's map-error variants as a plan.
   - `unity_scene.py` generates the map around a junction with Unity in batch mode, applies each variant, and exports every map as a ray-tracing scene.
2. **Ray trace channel maps** (needs Sionna RT and a GPU; about 2 min per scene on an RTX 4060 Ti).
   - `ray_trace.py` traces every scene into a channel map for the simulator's `spatial-replay` channel model (see [sionna-testing/](../sionna-testing/README.md) for the format).
   - `pipeline/channel_map.py` is the shared channel-map backend. `pipeline/rt_selfcheck.py` and `pipeline/radio_figures.py` check an exported scene and draw before/after radio maps.
   - `pipeline/analyze.py` compares link-level received power between each perturbed map and the original.
3. **Simulate and plot** (CPU only).
   - `pipeline/sim_specs.py` writes an `experiments/run_experiments.py` spec that runs the junction's scenarios on the original, free-space, and every perturbed channel map.
   - `pipeline/sim_metrics.py` and `pipeline/analyze_sim.py` add link metrics to the runs and pair every perturbed-map run with the original-map run of the same scenario and seed.
   - `pipeline/report_figures.py` and `pipeline/package_junction.py` collect the per-junction results into a study package.
   - `fig5.py` draws Fig. 5 from that package (`map_error_study/`, holding `all_junctions/` and `junctions/`).

Each script's docstring gives its usage, inputs, and outputs. Besides the experiment runner's dependencies, the scripts use NumPy, Matplotlib, Shapely, pyproj, SciPy, and Pillow. Stages 1 and 2 also need psutil, Sionna RT, and Mitsuba.
