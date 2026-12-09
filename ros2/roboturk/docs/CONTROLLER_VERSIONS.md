# Controller versions in Hoca

In **Match setup → Practice**, select a controller release independently for Blue and Yellow. The installed families are **Hoca Team**, **Hoca Local**, and **Hoca Coordinated**. Hoca Team includes the original **v1.0.0** and the pass-handoff candidate **v1.1.0**. Game mode uses Hoca Team v1.0.0 for both teams. The selected playbook and passing preference remain match settings.

The [controller catalog](controller-versions.json) gives each release an ID, parent, introduction commit, trigger, changes by layer, dependencies, and links to recorded moments when available. **Controller history** displays the descriptive change title and release notes. The earlier Relay Outlet release appears as **Hoca Lab v1.0.0**, with Relay outlet as its title and its original ID and commit retained.

```mermaid
flowchart LR
    Release["Controller release"] --> Strategy["Strategy and team playbook"]
    Strategy --> Play["5v5 plays and restart handoffs"]
    Play --> Roles["Role allocation and interception"]
    Play --> Skills["Motion and ball skills"]
    Release --> Parent["Parent release and introducing commit"]
    Release --> Evidence["Trigger match and replay frame"]
```

## What a match records

Each Hoca-launched match writes `controller-versions.json` beside its recording. It captures both release records, the source build, and hashes of the world and policy inputs. The full Git commit identifies the source across branches. The build number is the first-parent commit count and is meaningful within one line of development. A local working copy has a separate change digest. Match setup keeps the strategies, seed, motion limits, and runtime options in `spec.json`. The match menu shows the recorded versions and telemetry clip exports carry the same record. Use a committed checkout for a reproducible comparison.

The match's **Coach → Controllers** and **Base controller** pickers list installed implementations and tested releases saved on this Hoca server, with the highest numeric version first. Update time breaks ties. The selected team's recorded release is selected by default even when another entry has a higher version. The history and coaching form show the dates alongside the chosen release. Hoca runs a saved candidate's pinned Git commit in a detached worktree. Both teams share the trial build. Exact mid-match checkpoint restoration and separate runtime builds per team are future work.

Git versions the full controller and its dependencies. Each saved release has a readable `name-vX.Y.Z-commit.json` and matching Markdown report in the Hoca sessions directory under `decision-timelines/controllers`. Source files keep stable names. The [Relay Outlet v1.0.0 release note](controller-releases/relay-outlet-v1.0.0.md) shows the trigger, the sequence, and the comparison with the original pass.

The scoreboard shows the controller name and version for both teams. For a candidate continuation, it displays the proposed release or the candidate build commit. The build is also visible in match settings.

### Pass selection and receiver handoff

A team can pin `pass_evaluator` in its 5v5 `team_strategies` entry. Hoca Team v1.0.0 and Hoca Local default to `ranked-v1`. Hoca Coordinated defaults to `coordinated-v1`. The experimental `motion-aware-v1` considers a deeper supporting receiver, estimates the lane gap from observed player motion, and screens for space at the receiving point.

Hoca Team v1.1.0 uses the motion-aware evaluator and coordinates the pass in the play layer. It assigns the selected teammate **Pass outlet** and keeps that receiver while the carrier protects the ball and lines up. The carrier releases when aligned, the receiver is in position facing the ball, and the lane is clear. The preparation can last up to 1.65 seconds and cancels if possession is lost or the lane becomes unsafe. The existing reception behavior takes over when the flat pass launches.

Run all three versions from a saved Blue possession frame, with the recorded Yellow controller fixed. B1's pass in match `9cda44b067a3` begins at frame 92. Add a fresh-output directory to run the 24-start panel after the recorded case.

```sh
PYTHONPATH=src/roboturk_core:src/roboturk_ros python scripts/compare_pass_evaluators.py \
  runs/controller-version-sessions 9cda44b067a3 92 \
  --fresh-output runs/pass-handoff-panel --fresh-seed 39104000 --fresh-starts 24
```

The harness compares the observed opening poses, velocities, ball state, score, and direction for all three runs at each start. All use the same opponent, settings, and software build. Hoca adds the recorded trials to **Watching**. Open **Compare pass evaluators** to review the choice, assignment, release, and outcome or to see the **Fresh matched starts** summary. The original trial reconstructs simulator state from the recording and uses local restarts.

In **Opening pass**, each row seeks to its frame and highlights the robots involved. Expand a pass event or evaluator pick to see the score and rejection reason for each receiver. The fresh panel scores the first pass by the opening carrier. A completion requires the intended receiver to be the first other robot to establish possession within 2.5 seconds and before another kick or restart. Interceptions use the same window. Median release time counts the launches that actually occurred.

In the B1 replay, Ranked completed a pass to B4. Motion-aware initially picked B3 and later kicked to B4, where the ball deflected. Hoca Team v1.1.0 assigned B3 at 0:03.68, kicked to B3 at 0:04.28, and B3 established possession at 0:05.72.

| Blue controller | Completed / attempted | Intercepted | Lost before release | Median release |
| --- | ---: | ---: | ---: | ---: |
| Ranked | 9/24 | 7 | 0 | 0.82 s |
| Motion-aware | 13/24 | 1 | 0 | 0.94 s |
| Pass handoff | 14/21 | 1 | 3 | 0.88 s |

Each row covers the same 24 eight-second Webots starts against Hoca Team v1.0.0 on Yellow. The handoff completed six of eight starts in the layout with two blocked forward lanes. Motion-aware completed four and Ranked completed one in that layout. The [per-start comparison report](../media/match-viewer/pass-handoff-comparison.json) includes the pinned build, exact seeds, outcomes, and contacts.

### Versioned pass modules

**Hoca Team v1.2.0 · Flat or chip** keeps the pass-handoff play and pins two module IDs in the catalog's `roboturk.controller_definition.v1` record. `ranked-v1` proposes the receiver and target, including outlets with a blocked ground lane. `flat-or-chip-v1` selects the release. It prefers a reachable flat pass with at least 0.20 m of ground-lane clearance. If the lane is blocked, it checks loft clearance, the landing area and the kick limit. The play reserves the receiver, rechecks the release while the robots prepare, and can hold possession if neither release qualifies. The selected release and receiver evaluation are recorded on the actual kick event. Open **Why flat?** or **Why chip?** in the expanded pass event in Hoca.

The two [flat](../media/match-viewer/replays/pass-release-flat/) and [chip](../media/match-viewer/replays/pass-release-chip/) Webots demonstrations start with B1 in possession and B2 facing it. They use the same seed, Blue v1.2.0, and Yellow v1.0.0. Only Y1's lateral starting position changes. With Y1 0.65 m off the lane, B1 passed flat at 2.24 m/s and B2 secured it at 1.84 s. With Y1 in the lane, B1 chipped at 4.27 m/s and 38°, and B2 secured it at 1.08 s. These are staged starts. Each archive includes its starting state and source build for reproduction.

**Hoca Team v1.2.1 · Versioned pass connections** uses the same modules and rules. The `roboturk.controller_definition.v2` format names the calling play, slot, installed module and connection revision for each link. The play resolves both configured links when the match starts. Hoca records the definition alongside each team's release and shows the links in **Coach → Controllers → Controller history**.

Use v1.2.1 or a later wired release as a coaching base when changing a connection. Copy its definition into the draft's `candidate.json` as `controller_definition`, update the module for the affected slot, and increment that connection's `revision`. The release continues to record the parent and the exact wiring replayed. See the [coaching workflow](DECISION_CHANGES.md#coach-a-moment).

### Pre-kick losses

The handoff lost three opening possessions before it could pass. Each loss followed multiple receiver setups and cancellations as Y1 closed on the carrier. The follow-up reruns those three archived Webots openings against the same Yellow controller. It requires identical initial samples for all variants and an exact match to each archived v1.1.0 trajectory.

- **Earlier shielding** starts retreating farther from the defender, based on observed closing motion. The carrier continues shielding during gaps between receiver assignments.
- **Earlier abort** drops an unready pass if extrapolating 0.32 seconds puts the nearest defender within 0.48 m of the ball. The carrier retreats with the roller on before it considers another pass. An immediately ready pass still needs the original lane and receiving checks.

Use the run directory from the original panel to reproduce the comparison and register it in Hoca.

```sh
PYTHONPATH=src/roboturk_core:src/roboturk_ros python scripts/compare_pass_pressure.py \
  runs/controller-version-sessions runs/pass-handoff-final-39104000
```

Open **Compare pre-kick losses** in any of the registered trials to switch cases, jump between versions, and see who controlled the ball at the original loss time. The comparison uses three selected failures and an eight-second window. It measures recovery from those starts. A trial that keeps possession without kicking is counted as zero completed passes.

| Archived start | v1.1.0 opening | Earlier shielding | Earlier abort |
| --- | --- | --- | --- |
| 39104010 | Y1 took the ball at 2.64 s | B3 passed to B4 at 3.00 s. B4 secured it at 4.00 s | B3 kept possession for the full trial |
| 39104013 | Y1 took the ball at 2.16 s | Blue's keeper gained control at 6.60 s before any pass | B1 kept possession for the full trial |
| 39104022 | Y1 took the ball at 5.48 s | Y1 took the ball at 4.52 s | B3 kept possession for the full trial |

Earlier abort produced zero kicks in these replays. Earlier shielding completed one opening pass and conceded one earlier turnover. The [per-case report](../media/match-viewer/pass-pressure-comparison.json) records the exact starts, selected outlets, turnovers, and Hoca trial IDs.

## Connect a change to its evidence

Use [a decision change request](DECISION_CHANGES.md) to open a candidate branch from a replay moment and work out the version bump from the final scope.

1. Save the parent recording and the decision frame. Add a stable moment ID to the catalog with the frame, time, seed, archive path, and coaching question. Confirm that the link opens on the correct frame.
2. Create a candidate release record with the parent release, the affected layers, and the dependencies affected by the change. Keep the original release record alongside it. Commit the candidate code and link its introduction commit from the catalog.
3. Compare the candidate with the baseline on the same fresh starts, swap team colors, and save the comparison with the release IDs and source build. Record outcomes such as possession retained, completed passes, goals, and body contacts.
4. Use a validated candidate as the next baseline. Archive rejected candidates and the evidence behind the decision when those results will help future experiments.

The first proposal, **Yellow's crowded outlet**, opens the full recorded match at frame 90 (3.60 s). The [source archive](../media/match-viewer/replays/38727045-interception) contains 3,411 Webots frames. All 34 samples in the coaching export match within the export's rounding precision, and the recorded pass agrees with the export. The source match report is linked in the catalog. The archived match predates the build stamp. This moment is evidence for a future alternative-outlet experiment.

The matched native benchmark accepts catalog IDs and writes both the exact selections and the build into `comparison.json`.

```sh
python scripts/benchmark_five_decisions.py runs/version-comparison \
  --baseline team-wide@1.0.0 --challenger coordinated@1.0.0 --starts 4
```

In the [first versioned comparison](../media/match-viewer/controller-version-smoke.json), Webots verified the same opening on seed `38728000`. Coordinated ran as each color in two 12-second games. It recorded one win, one draw, three completed passes from four attempts, and no body contacts. The team-wide self-play baseline ended 0–0. This is a smoke check of the version and comparison workflow on one seed.
