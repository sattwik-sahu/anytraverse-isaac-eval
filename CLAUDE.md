# CLAUDE.md

Behavioral guidelines to reduce common LLM coding mistakes. Merge with project-specific instructions as needed.

**Tradeoff:** These guidelines bias toward caution over speed. For trivial tasks, use judgment.

## 1. Think Before Coding

**Don't assume. Don't hide confusion. Surface tradeoffs.**

Before implementing:
- State your assumptions explicitly. If uncertain, ask.
- If multiple interpretations exist, present them - don't pick silently.
- If a simpler approach exists, say so. Push back when warranted.
- If something is unclear, stop. Name what's confusing. Ask.

## 2. Simplicity First

**Minimum code that solves the problem. Nothing speculative.**

- No features beyond what was asked.
- No abstractions for single-use code.
- No "flexibility" or "configurability" that wasn't requested.
- No error handling for impossible scenarios.
- If you write 200 lines and it could be 50, rewrite it.

Ask yourself: "Would a senior engineer say this is overcomplicated?" If yes, simplify.

## 3. Surgical Changes

**Touch only what you must. Clean up only your own mess.**

When editing existing code:
- Don't "improve" adjacent code, comments, or formatting.
- Don't refactor things that aren't broken.
- Match existing style, even if you'd do it differently.
- If you notice unrelated dead code, mention it - don't delete it.

When your changes create orphans:
- Remove imports/variables/functions that YOUR changes made unused.
- Don't remove pre-existing dead code unless asked.

The test: Every changed line should trace directly to the user's request.

## 4. Goal-Driven Execution

**Define success criteria. Loop until verified.**

Transform tasks into verifiable goals:
- "Add validation" → "Write tests for invalid inputs, then make them pass"
- "Fix the bug" → "Write a test that reproduces it, then make it pass"
- "Refactor X" → "Ensure tests pass before and after"

For multi-step tasks, state a brief plan:
```
1. [Step] → verify: [check]
2. [Step] → verify: [check]
3. [Step] → verify: [check]
```

Strong success criteria let you loop independently. Weak criteria ("make it work") require constant clarification.

---

**These guidelines are working if:** fewer unnecessary changes in diffs, fewer rewrites due to overcomplication, and clarifying questions come before implementation rather than after mistakes.

---

# Project rules (isaaclab_experiments)

- Source of truth for design: `docs/PRD.md`. Update it when a decision changes; do not deviate silently.
- Important design decisions are asked to the maintainer first, with the consequences of each option.
- Evaluators need two commands: `pixi run build` (once, and after pulling changes) and `pixi run eval`. `eval` never
  builds anything (maintainer decision 2026-12-13). `pixi run sim` is optional: it keeps a robot + world open, and `eval`
  joins it (maintainer decision 2026-12-20). Loading (`session.py`) stays separate from experiments (`experiment.py`). Never add other steps an evaluator must run by hand.
- Big binaries (USD/USDZ, meshes, policies, images under `assets/`) go through Git LFS (see `.gitattributes`).
- Rosbags (`data/bags/`) are never committed. Per-run metadata (`data/runs/*.json`) is.
- Commit small, on `feat/*` branches, merge to `main`. Commit messages: `type(scope): summary`.
- Code: Python ≥3.12 with type hints + Google-style docstrings; C++ follows the upstream package style.
