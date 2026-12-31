# Hoca

Hoca is the RoboTurk coaching studio. Watch or replay a Webots match, inspect role changes, and mark moments with a coaching note for a future drill.

![Hoca with the field, horizontal team assignments, and the match event timeline](preview.png)

## Start a live match

Run this from the RoboTurk stack root in the project's Python environment. Use the Webots and AutoRef setup in the [project README](../../README.md#watch-the-official-referee-control-a-5v5-match).

```sh
python scripts/role_viewer.py --setup media/match-viewer/match-spec.json runs/viewer-sessions
```

Open [Hoca match setup](http://127.0.0.1:8765/). Use **Match timing** to choose one period or two halves and set the playing time per period before launch. Both modes use the SSL Game Controller and TIGERs AutoRef for 5v5 Webots play. The session saves a replay under its `run/viewer.html` path. Use `--port` to pick a different port and Ctrl-C to stop the service. Set `"realtime": true` in the preset to also show the native Webots window.

Set `ROBOTURK_RUNTIME` to the installed runtime directory if it lives outside `../runtime`. Put `webots` on `PATH` and keep the compiled AutoRef observer under `runs/autoref-v1`.

Open setup at the address printed by the viewer service. The `scripts/role_viewer/setup.html` template offers a link to the default live address when opened from disk. Saved match URLs under the same session directory reopen as replays after a service restart.

### Review a saved match

Open **Saved matches** from setup or a match. Search by date, match ID, or controller version. **Replay from start** opens the original Webots recording at kickoff. Select an event or pause and use **Resume** to return to that frame and robot later. Use **Coach** to attach another event to the team's draft. The original replay stays available.

Keep the same session directory when restarting Hoca. Each launch writes its UTC creation time and mode to `<id>/match.json`. The library displays local time, with estimates for older games taken from the original setup file. The launch spec, controller snapshots, role frames, positions, actions and referee data stay in the session directory. The viewer reconstructs the match from telemetry. No video capture or new simulation is required. Only complete matches through full time appear in the list. Trials and interrupted runs stay separate.

`<id>/review.json` stores the last paused or selected frame and robot independently of the match and its controller drafts. Opening a match from the beginning or viewing a branch leaves this position alone. Freeform review notes remain in the current browser's local storage.

If another teammate takes possession while the intended receiver still has the Receiver role, the event list marks the takeover. Expand the original pass to jump directly to that frame and highlight both players. The marker uses recorded possession, so a deflection alone does not count.

| Mode | Match setup |
| --- | --- |
| Practice | Choose each team's decision controller, playbook, and passing preference. The four top-bar sliders control all ten robots. |
| Game | Choose your team color. Both teams use the Balanced playbook and fixed limits. |

The gear opens the match menu. Its status shows whether the viewer is following a live simulation or playing recorded footage. **Match setup** returns to the screen for configuring the next match. Set **Speed**, **Turn**, **Accel**, and **Kick** there before kickoff, or use the gear to edit them during live Practice. Changes take effect for both teams on the next control tick that reads them. The gear shows the recorded limits when reviewing a replay. Game and replay controls are read-only.

| Setting | Practice range | Game |
| --- | ---: | ---: |
| Planar top speed | 0.5–5 m/s | 3 m/s |
| Top rotation | 1–16 rad/s | ±8 rad/s |
| Acceleration and braking | 0.5–10 m/s² | 5 m/s² |
| Flat kick speed | 0.5–10 m/s | 6.5 m/s |

Practice starts with the Game limits. The open-play planner uses the selected speed and acceleration for travel and braking. Clear, lined-up shots request the selected kick speed. Passes keep their reception-tuned speeds, and restarts, close challenges, and ball control still use slower approaches. The SSL rulebook sets the 6.5 m/s ball-speed cap. The 5 m/s² drive setting comes from RoboTurk's motion model. [SSL ball-speed rule](https://robocup-ssl.github.io/ssl-rules/sslrules.html#_ball_speed) · [RoboTurk drive and kicker tests](../ssl-physics/README.md#drive-and-kicker)

Under the field, each team shows its defended goal and the current **Mode → Play → Current step**. The lineup reads across the robots, with each ID above its role, behavior, and explanation. Collapse either lineup to keep the team decision visible while hiding its robots. On narrow screens you can scroll the lineup sideways. The defended goal follows the teams when they change ends. Team and player filters control which robots the viewer draws.

Click any number of robot IDs in the lineups to show their movement targets and kicks. Use the layers icon in either tinted lineup to switch the whole team's overlays on or off. Solid trails show flat kicks. Dotted, raised trails show chips. The trail clears when the kick ends or a new kick starts. The goal-mouth marker and crossing speed stay visible briefly after the trail clears. Use the match events to revisit a kick or goal. Goal-line markers record a physical crossing. The scoreboard uses the referee's decision. Older replays can still show assigned movement targets.

When a field player can meet an opposing ground pass, the team switches to **Intercept the pass** and assigns that player **Interceptor**. The team decision shows the predicted time to reach the ball. [Matched Webots comparison](../pass-interception/README.md)

Open the **ⓘ** beside **Field** to see the overlay legend. The latest recorded kick and replay time share a row under the field, above the scrubber. Passes are labeled as flat, chip, spin, or reverse-spin passes using recorded launch data. The same label appears in the event feed and linked steps. The kick readout stays visible until another kick and includes launch speed, rotation or loft when present, and goal-line measurements when recorded. If a kick trace detects a deflection, the readout and expanded event show it as a later outcome. Use the speed selector next to **Play** to replay at 0.25× to 2× in quarter-speed steps. You can switch rates during playback. Live following runs at the simulator's pace.

In a saved match, turn on **1 s forecast** to compare the selected robot's recorded path, the straight-line forecast, and the learned forecast. **Blue view** and **Yellow view** show the effect of knowing that team's plans. Older exports can show the original Kalman comparison. The readout gives the endpoint errors. After a live match finishes, **Review forecasts** reopens it as a saved match. [Clean Webots benchmark and example](../../docs/TEAM_FORECAST.md)

### Follow the decision graph

Select **Hoca’s mind** beside **Match events** during live play or replay. The graph follows the field clock. Pick Blue or Yellow, then a robot in the graph or on the field. The team plan branches into five assignments. The selected row leads to that robot's travel, turn, dribbler duty and kick commands. Open **Decision details** for available pass evaluations, the assignment rule, role target and measured speed.

Mint lines mark differences from about half a second earlier. Gray italics mean Hoca used a role's usual task because the recording has no specific behavior. A dash means a reading is unavailable. Amber rings flag a teammate takeover while the old receiver is still assigned. The solid ring follows the confirmed holder and the dashed ring identifies the intended receiver.

Use the arrows inside the graph to step through one robot’s role and behavior changes, including single-frame kicks. The arrows under the field still use the match markers. For example, append `?mind=1&robot=B2&frame=1166&rate=0.25` to a recording URL to start paused on that frame at quarter speed.

The diagram groups telemetry by level. The play and step come from the controller’s [play description](../../src/roboturk_core/roboturk/five_strategy.py). The graph shows active assignments and available evidence. It cannot recover unlogged decisions, policy internals or individual wheel signals.

### Find and coach a match moment

**Match events** summarizes each moment on one row, newest first, up to the current playhead. Click a row to pause there and expand its recorded decisions, role changes, or kick details. Click it again to collapse it. **Find a moment** searches the entire recorded portion of the match for a robot, play, event, or time. Use **Markers** to filter by team or show possession, team decisions, robot role assignments, recorded match events, and coaching notes. Choose a time from the dropdown or use **‹** and **›** under the field to jump between matching markers. **Go live** catches up. Possession markers follow confirmed control across touches and passes. A pass in flight keeps its own launch marker.

Expand a pass to see **Linked events** when the recording ties it to an interception assignment or confirmed possession. Select a step to pause on its frame and highlight the robots on the pitch and in the lineups. The pass stays open while you move through its steps, including those hidden by the timeline filters. Links follow the intended receiver's assignment and stop at a new kick or restart.

After the match, use **Add note** at any frame to bookmark an observation or suggest a different tactic. Saved notes stay with that replay in the current browser. **Export moment** opens a clip around the bookmark, with two seconds of context on each side where available. Adjust the endpoints before downloading if the outcome takes longer to develop. Share the JSON with the AI as a coaching example.

Use **Coach a play** to propose a coordinated response for two to five teammates. Pick the team, write one shared objective, and describe each selected robot's action. Hoca shows the recorded role alongside each robot ID and saves the proposal at the review frame. **Export moment** includes the proposal as `review.coaching_play`, with the team, objective, and players' IDs, recorded roles, and requested actions. Free-text notes and proposals can coexist on the same frame. Proposals are coaching examples for later drills.

### Football terms for coaching a play

| Level | Question | Hoca example |
| --- | --- | --- |
| Team mode | What is the team trying to do? | Attack, defend, recover a loose ball, or execute a restart. |
| Play | How are we doing it together? | Build the attack, press and cover, or intercept the pass. |
| Role | What is this robot's job here? | Carrier, receiver, winger, anchor, presser, cover, marker, screen, interceptor, or keeper. |
| Behavior | What should that robot do now? | Lead a teammate with a pass, cushion the ball, get open, cut a lane, or close down the carrier. |

An **outlet** is an available pass to a teammate. The **wingers** offer width and the **anchor** stays behind the ball as an outlet and as protection against a turnover. On defense the **presser** closes down the carrier, **cover** protects the space behind the presser, a **marker** tracks a specific opponent, and a **screen** protects a route through space. An **interceptor** moves to meet a traveling ball. The **keeper** protects the goal. Hoca assigns these jobs as play develops.

Start with **two teammates** timing a pass and first touch. With **three**, the first receiver can lay the ball off to a third runner. With **four**, add an anchor who gives the group a way to recycle possession. With **all five**, include keeper positioning and assign the field players' response to losing the ball. A defensive sequence can develop from press and cover to screening a lane, tracking an opponent, and coordinating with the keeper. [FIFA Training Centre's third-player combinations](https://www.fifatrainingcentre.com/en/game/game-analysis/in-possession/third-player-combinations.php)

Use the same referee state for the recorded and proposed play when running a drill. Compare possession after the first touch, where and when the team progresses the ball, and any fouls. Have robots protect passing lanes by positioning, with pushing and defense-area restrictions evaluated by the referee. [RoboCup SSL rules on fouls](https://robocup-ssl.github.io/ssl-rules/sslrules.html#_fouls)

### Export a training example

Open **Export clip** under the field. Scrub to a second or two before the decision and click **Mark start**. Scrub past the outcome and click **Mark end**. The buttons also use the current frame while following a live match. In the note, describe what you saw, what you wanted the robots to do, and which robots were involved. Click **Download JSON** to save the interval locally. A good clip captures both the lead-up and what happened after the decision. Attach the JSON when sharing an example.

The versioned JSON includes both endpoint frames, in-range match events, and the last preceding kick when present. A clip exported from Review also carries the focal frame and its markers in `review`. Each sample carries the source tick, the ball's XY position followed by robot XY/yaw triples in `robot_keys` order, and the recorded state. State includes ball height and velocity, possession, referee state, team plays and steps, role assignments and reasons, movement targets, commands, and resolved per-team limits when recorded. Ball velocity and measured robot velocity are in the world frame. The command vector is in the robot frame. Robot indices, such as `owner` or `pass_to`, refer to `robot_keys`. Older recordings may lack some fields, including full velocities and audit details.

## How a decision reaches the robots

```mermaid
flowchart TD
    Sense["Observe · robot poses, ball motion, referee state"] --> World["Interpret · possession, pass in flight, reachable interception"]
    World --> Team["Decide · playbook, team play, roles and targets"]
    Team --> Skill["Request · each robot’s movement and ball actions"]
    Skill --> Plan["Plan motion · routes, clearance and limits"]
    Plan --> Sim["Act · Webots moves robots and applies ball actions"]
    Sim -->|Next observation| Sense
    Team -.-> Hoca["Hoca · inspect roles, replay and annotate clips"]
    Sim -.-> Hoca
```

During open play, the controller updates every 40 ms. Roles and targets feed the skill commands, and observed possession or ball motion can change the team play on the next update. Kickoffs and other referee-controlled restarts route through their own set plays. The match uses simulated body motion. The [actuated four-wheel bench](../actuator-bench/README.md) validates wheel and striker control separately.

The current 5v5 controller combines explicit play and role rules with learned or fitted components such as pass ranking and receiving. A separate [2v2 experiment](../../docs/LEARNED_SKILL_STRATEGY.md) trained a selector over a bank of skills. Hoca can export the observation, decision, commands, and a coaching note for a chosen interval. Replaying the interval with an alternate coached decision is planned.

## Decision controllers

| Controller | Role assignment and ball decisions |
| --- | --- |
| Team-wide assignment | Minimize total lineup travel with a role-switch penalty. Use the playbook's pass and shot triggers. This is the Balanced benchmark controller. |
| Local Priority | Fill roles in order with the lowest-cost eligible player. Use the same ball decisions as Balanced. |
| Coordinated | Keep the minimum-cost assignment. Search for two complementary outlets, rank passes using observed defender motion, and carry when the available passing lanes are blocked. |

The decision controllers use the same Webots world, skills, motion planner, and referee. Each side can use its own controller with the same playbook and passing settings. The lineup identifies the controller, and the selected robot's inspector can show why Coordinated chose to pass, carry, or shoot. Both new controllers are rule-based and reuse the existing learned pass-ranking features and weights where applicable. [Matched Webots replay](../decision-controllers/README.md)

Practice offers versioned releases for each side. **Controller history** shows why each release was introduced, what it changes, and any linked replay moments. New matches record the selected versions and the Git build in the match menu and clip exports. [Controller catalog, dependencies, and comparison workflow](../../docs/CONTROLLER_VERSIONS.md)

The Python [`TeamController`](../../src/roboturk_core/roboturk/five_decision.py) interface accepts a world snapshot, eligible lineups, and the current active player. It returns a lineup, support targets, and a ball intent. On a kickoff, the serving controller chooses a teammate and a clear passing lane. The match assigns kickoff tasks and gates their execution on the referee state. In-process experiments can supply a separate controller instance for each color through `open_play(..., controllers=...)`. Register a named controller in `CONTROLLERS` and add its viewer label in `DECISION_CONTROLLERS` to expose it in Practice. [Team kickoff replay](../team-kickoff-pass/README.md)

Run the decision benchmark with the same kickoff state and motion settings for each controller, testing each challenger as Blue and Yellow against Balanced. The runner verifies identical initial poses and velocities, and saves goals, pass results, and body-contact counts with the underlying native match traces. It uses Webots and the local referee for fixed-duration runs.

```sh
python scripts/benchmark_five_decisions.py runs/decision-benchmark --starts 4 --seconds 25
```

### Planned boundary for independent teams

Today one Webots match supervisor maintains the shared play state and steps both teams. Independent teams would each own their tracking, decisions, roles, and commanded actions in a process that can run on another computer. One simulator host would load the two robot models, step physics, and expose a command endpoint per color. A model-specific actuator adapter would translate that team's motion, dribbler, flat kick, and chip requests into its own hardware controls.

```mermaid
flowchart LR
    Sim[Webots vision] --> Blue[Blue controller]
    Sim --> Yellow[Yellow controller]
    Ref[SSL Game Controller] --> Blue
    Ref --> Yellow
    Blue -->|Blue commands| B[Blue robot adapter]
    Yellow -->|Yellow commands| Y[Yellow robot adapter]
    B --> Sim
    Y --> Sim
    Sim -.-> Hoca[Hoca live and replay]
    Ref -.-> Hoca
    Blue -.->|Optional role and tactic trace| Hoca
    Yellow -.->|Optional role and tactic trace| Hoca
```

Teams would share time-stamped observations of the pitch and referee messages. Each side could also use its own robot feedback and history. Opponent plans and motor commands stay private to that opponent. The simulator accepts commands only for the sending side and stops its robots when that command stream times out. Hoca observes both feeds for review and would send coaching scenarios to a separate practice run. The league already defines shared observation feeds and separate simulator robot-control ports for Blue and Yellow. [SSL technical overview](https://ssl.robocup.org/technical-overview-of-the-small-size-league/)

## Initial 5v5 playbooks

| Strategy | On-ball attack play | Effect |
| --- | --- | --- |
| Balanced | Build the attack | Uses the existing two wing outlets, anchor, pass triggers, and shot range. |
| Wide build-up | Work the wings | Moves outlets farther apart and makes the carrier pass earlier. |
| Direct attack | Drive to goal | Pushes outlets upfield, favors carrying longer, and considers open shots from farther away. |

**Passing preference** adjusts when an eligible receiver is used relative to the selected playbook. The shot-opening requirement, receiver eligibility checks, referee restrictions, and motion planner still apply.

During open play a carrier can chip to its chosen teammate when an opponent blocks the flat pass and the predicted arc clears the players in the lane. The controller picks the launch speed for a bounce short of the receiver. Webots applies the upward velocity and simulates gravity, contact, and bounce. The receiver moves to its outlet while the ball is airborne. This is a rule-based skill.

The 2026 SSL rules cap ball speed at 6.5 m/s in 3D and disallow a normal goal if the ball exceeded 0.15 m after the scoring team's last touch. The penalty-kick and shoot-out procedures have separate scoring conditions. A robot may not use its dribbler to lift the ball or chip the ball over the field boundary. [Ball speed](https://robocup-ssl.github.io/ssl-rules/sslrules.html#_ball_speed) · [Scoring goals](https://robocup-ssl.github.io/ssl-rules/sslrules.html#_scoring_goals) · [Boundary crossing](https://robocup-ssl.github.io/ssl-rules/sslrules.html#_boundary_crossing) · [Dribbling device](https://robocup-ssl.github.io/ssl-rules/sslrules.html#_dribbling_device)

The CMDragons system selects team plays using applicability conditions and fills the play's robot roles dynamically. Its Skills, Tactics and Plays paper calls the coordinated actions *steps* in a sequence of role tactics. RoboTurk uses possession and referee state to select a play, and shows the observed step such as lining up a pass or receiving it. The initial strategy presets are rule-based and use the existing skill controllers. Full synchronized tactic sequences are a future extension. [Original STP paper](https://www.cs.cmu.edu/~mmv/papers/05STP-IEEE.pdf) · [CMDragons 2016 team description](https://ssl.robocup.org/wp-content/uploads/2019/01/2016_ETDP_CMDragons.pdf)

## Play a recording

[Download the goal replay](https://raw.githubusercontent.com/kadiru/metu-ros-pkg/master/ros2/roboturk/media/match-viewer/index.html) or the [blocked-lane chip replay](https://raw.githubusercontent.com/kadiru/metu-ros-pkg/master/ros2/roboturk/media/match-viewer/chip.html) and open it in a browser. Both are native Webots recordings. The chip replay starts with B1's pass over Y1 and B4 securing it shortly afterward.

```sh
python scripts/role_viewer.py runs/viewer-sessions/SESSION/run runs/viewer-sessions/SESSION/run/viewer.html
```

Older recordings with `roles.json.gz` and `positions.npz` also export. For older asymmetric limits, the gear menu shows Blue / Yellow values. Detailed assignment reasons and motion commands require a role audit. The team-plan visualization uses play data recorded by the current controller.
