# Change the prompts

The **init prompt** is AnyTraverse's starting preferences. Every world starts with the same one, because the paper
assumes almost no prior knowledge. The scene history fills up through your operator calls.

```yaml title="params/experiment.yaml"
init_prompt: "ground: 1"
```

## Format

`"<what>: <weight>; <what>: <weight>; …"`

- `<what>`: a short noun phrase (`dry grass`, `forest floor`, `snow`).
- `<weight>`: `-1` (never drive on) to `1` (drive on); `0` neutral.
- One quoted YAML string, pairs separated by `;`.

## Change it

Edit `init_prompt`; the next run uses it. Nothing to rebuild. A single world can have its own:

```yaml
worlds:
  w6_snow_conifer:
    pair: [s1, g1]
    init_prompt: "ground: 1; snow: 1"
```

!!! warning "Change prompts before the study, not during it"
    Runs with different prompts aren't comparable (each record stores its prompt). Fix them, commit, then hand out.

!!! info "What the worlds contain"
    From `assets/worlds/<world>/nav/metadata.json` (`counts`). Useful when you answer calls.

| World | Main surfaces | Obstacles |
|---|---|---|
| w1 subtropical wet | forest floor 75 %, wet grass 13 %, mud 12 % | trees, shrubs, logs, rocks, water |
| w2 woodland dry | dry grass 62 %, dry soil 34 %, cracked soil, gravel | trees, boulders, rocks, logs |
| w3 foothills | compact soil 59 %, grass 40 %, gravel | trees, junipers, boulders, rocks |
| w4 forest trail fog | forest floor 83 %, mud 14 % | trees, saplings, shrubs, logs |
| w5 scrubland | dry soil 56 %, gravel 32 %, sand 12 % | thorn trees, boulders, rocks, shrubs |
| w6 snow conifer | fresh snow 70 %, wind snow 19 %, rocky snow 6 % | trees, saplings, rocks, logs, frozen ponds |
