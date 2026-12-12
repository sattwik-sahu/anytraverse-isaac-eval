# Change the prompts

AnyTraverse starts every experiment from an **init prompt**: the preferences it uses before any human answer.
Each world has its own, picked from what the world contains (its surfaces and obstacles), in
`params/experiment.yaml`:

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

- `<what>`: a short noun phrase the vision-language model understands (`dry grass`, `forest floor`, `snow`).
- `<weight>`: from `-1` (never drive on it) to `1` (drive on it). `0` is neutral.
- Pairs are separated by `;`. The whole prompt is one quoted YAML string.

## Change one world

Edit its `init_prompt` and save. The next run of that world uses it; nothing else to rebuild.

```yaml
  w6_snow_conifer:
    pair: [s1, g1]
    init_prompt: "snow: 1; packed snow: 1; trail: 1; tree: -1; rock: -1; log: -1; ice: -1; water: -1"
```

## Use the same prompt everywhere

Delete the `init_prompt:` lines under `worlds:`. Every world then falls back to the global `init_prompt`.

!!! warning "Change prompts before the study, not during it"
    Each run record stores the prompt it used (`init_prompt` in `data/runs/*.json`), but runs with different
    prompts aren't comparable. Decide on the prompts, commit them, and then let the evaluators run.

!!! info "What the worlds contain"
    `assets/worlds/<world>/nav/metadata.json` → `counts.surface_fraction` lists each world's ground materials
    and their share, and `counts` the obstacle types (trees, boulders, logs, shrubs, …). A prompt that names the
    main surfaces leads to fewer early HOCs.

| World | Main surfaces | Obstacles |
|---|---|---|
| w1 subtropical wet | forest floor 75 %, wet grass 13 %, mud 12 % | trees, shrubs, logs, rocks, water |
| w2 woodland dry | dry grass 62 %, dry soil 34 %, cracked soil, gravel | trees, boulders, rocks, logs |
| w3 foothills | compact soil 59 %, grass 40 %, gravel | trees, junipers, boulders, rocks |
| w4 forest trail fog | forest floor 83 %, mud 14 % | trees, saplings, shrubs, logs |
| w5 scrubland | dry soil 56 %, gravel 32 %, sand 12 % | thorn trees, boulders, rocks, shrubs |
| w6 snow conifer | fresh snow 70 %, wind snow 19 %, rocky snow 6 % | trees, saplings, rocks, logs, frozen ponds |
