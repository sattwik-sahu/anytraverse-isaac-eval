# Change the prompts

The **init prompt** is AnyTraverse's starting preferences. Each world has one in `params/experiment.yaml`,
based on its surfaces and obstacles:

```yaml title="params/experiment.yaml"
worlds:
  w5_scrubland_windy:
    pair: [s1, g1]
    init_prompt: "dirt: 1; gravel: 1; sand: 1; bush: -1; tree: -1; boulder: -1; rock: -1"
  # ...

# used by worlds that have no init_prompt of their own
init_prompt: "trail: 1; grass: 1; dirt: 1; tree: -1; rock: -1; water: -1"
```

## Format

`"<what>: <weight>; <what>: <weight>; …"`

- `<what>`: a short noun phrase (`dry grass`, `forest floor`, `snow`).
- `<weight>`: `-1` (never drive on) to `1` (drive on); `0` neutral.
- One quoted YAML string, pairs separated by `;`.

## Change one world

Edit its `init_prompt`; the next run uses it. Nothing to rebuild.

```yaml
  w6_snow_conifer:
    pair: [s1, g1]
    init_prompt: "snow: 1; packed snow: 1; trail: 1; tree: -1; rock: -1; log: -1; ice: -1; water: -1"
```

## Use the same prompt everywhere

Delete the `init_prompt:` lines under `worlds:`; all worlds then use the global one.

!!! warning "Change prompts before the study, not during it"
    Runs with different prompts aren't comparable (each record stores its prompt). Fix them, commit, then hand out.

!!! info "What the worlds contain"
    From `assets/worlds/<world>/nav/metadata.json` (`counts`). Naming the main surfaces means fewer early HOCs.

| World | Main surfaces | Obstacles |
|---|---|---|
| w1 subtropical wet | forest floor 75 %, wet grass 13 %, mud 12 % | trees, shrubs, logs, rocks, water |
| w2 woodland dry | dry grass 62 %, dry soil 34 %, cracked soil, gravel | trees, boulders, rocks, logs |
| w3 foothills | compact soil 59 %, grass 40 %, gravel | trees, junipers, boulders, rocks |
| w4 forest trail fog | forest floor 83 %, mud 14 % | trees, saplings, shrubs, logs |
| w5 scrubland | dry soil 56 %, gravel 32 %, sand 12 % | thorn trees, boulders, rocks, shrubs |
| w6 snow conifer | fresh snow 70 %, wind snow 19 %, rocky snow 6 % | trees, saplings, rocks, logs, frozen ponds |
