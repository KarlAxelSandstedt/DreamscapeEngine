---
name: code-review-engine
description: Review the current uncommitted engine changes for bugs,
  simplicity, physics determinism, performance and documentation quality, and
  report ranked findings without fixing them. Use when asked to review,
  check or commit-check the working tree.
---

# Engine code review

## Scope
The uncommitted changes: `git diff HEAD` plus untracked source files
(`git status --short`; skip editor swap files and agent_notes/). Read every
changed function in full, its callers, and the relevant agent_notes/ design
doc. Review only the changes and what they break; report other problems you
notice separately, as "outside the change".

## Criteria
Check every change against all six, in this order.

1. Bug-free.
   - The bug classes in the bug-hunt skill.
   - Every return path: ProfZoneEnd, rewound streams and restored arenas
     on Try failures, freed heap memory.
   - No side effects or error handling inside ds_Assert, Breakpoint or Log;
     Log format strings match their arguments.
   - Allocation rules (AGENTS.md "Memory"): mem optional, (arena,
     NOT_GROWABLE) or (NULL, GROWABLE/NOT_GROWABLE).
2. Simple.
   - New functions, files or abstractions the task didn't ask for (AGENTS.md
     API rule 1): flag them, don't approve them silently.
   - Duplication that a nearby existing function covers; dead code.
   - Matches the surrounding idiom, naming conventions and parameter order
     (allocator, outputs, inputs; serialization: mem, ss, outputs, inputs).
3. Deterministic physics (AGENTS.md "Determinism"). Physics output must not
   depend on:
   - thread scheduling: job completion order, which worker ran what, atomic
     counters feeding simulation data, float sums whose order depends on
     threads;
   - randomness (RNG use inside the tick without RngPushState/RngPopState);
   - wall-clock time;
   - memory addresses (sorting or hashing by pointer), uninitialized memory
     or struct padding that is hashed, compared or serialized raw;
   - compiler choices: FMA contraction, fast-math, intrinsics with
     differing precision, the C math library.
   State that is carried between ticks (caches, warm starts, frame data)
   must be part of the serialized snapshot (agent_notes/
   physics_serialization_design.txt).
4. High-performance.
   - Per-tick or per-pair paths: allocations, redundant transforms or
     recomputation, O(n^2) loops, poor memory access patterns.
   - Claims need numbers: say "suspected" unless measured.
5. Documented enough for agents and humans.
   - New or changed public functions have a header comment: what it does,
     failure behaviour, ownership/lifetime of outputs, preconditions.
   - Comments follow AGENTS.md "Comments": short, only what a reader would
     otherwise get wrong, multi-line format.
6. Documentation correct.
   - Every comment and header doc touched by the change, or describing
     changed code, still matches the code: parameters, order, return values,
     failure states, units.
   - Stale comments next to changed lines; design docs in agent_notes/ that
     the change made wrong (report; update agent_notes/ only if asked).

## Verify
- Build in build_agent/ (incremental; follow the build hygiene rules: kill
  own leftovers, nice, -j2, timeout -k, announce durations over a minute).
- Run the existing scratch harnesses that cover the changed code.
- Physics changes: run the snapshot/determinism check on the cheap scene
  (pyramid_layers 30 -> 6, restore afterwards); memory changes: ASan.
- Say which criteria were only checked by reading.

## Report
Ranked, most severe first; no fixes applied. Per finding:
1. Criterion (1-6), location (file:line, function), one-sentence statement.
2. Why, with the math if needed; confirmed (how) or by reading.
3. Suggested fix, in a sentence or a short snippet.
End with a one-line verdict per criterion (OK / findings / not checked).
Never stage or commit; the owner decides what gets fixed and by whom.
