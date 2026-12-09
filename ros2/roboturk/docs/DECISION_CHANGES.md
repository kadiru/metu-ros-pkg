# Decision change requests

A request describes what the team should do differently in a situation and what would count as a better result. The attached frame is evidence for the situation. The requested action can be one candidate to test alongside other ways of meeting the coaching objective.

For the crowded Y2 pass, the objective could be to keep possession and advance when the first receiver is under pressure. A candidate could have Y4 get open, Y2 score its passing options by how soon each receiver and defender can reach them, and Y4 cushion the pass. Those changes can span an interaction, the pass evaluator, and an individual receiving behavior. The comparable test is clean possession and progression against the same Blue controller on matched starts.

```mermaid
flowchart TD
    Replay["Replay frame and coaching request"] --> Candidate["Isolated candidate branch"]
    Candidate --> Strategy["Strategy · when to switch team plans or assign roles"]
    Strategy --> Interaction["Play and interaction · how teammates coordinate"]
    Interaction --> Behavior["Behavior · how each robot executes its action"]
    Candidate --> Tests["Compare with the baseline on matched starts"]
    Tests --> Release["Review results and record the release"]
```

## Coach a moment

1. Pause at an open-play frame and choose **Coach this moment** from the event or from **Coach → Moment**. The request opens in the coaching workspace beneath playback. Select Blue or Yellow and the recorded controller or an existing release. Describe what you observed, what you want to change, and how to judge the outcome. Adjust the evidence interval to include the lead-up and outcome.
2. **Create draft** queues a separate replay and a Git worktree for source edits. Playback stays on the main match at the selected frame so you can keep reviewing events. Choose the draft under **Watching** and use **Coach → Branches → Copy workspace path** when you're ready to edit. `docs/controller-changes/<request>/request.json` preserves the coaching request and evidence. `candidate.json` records the base commit, parent release, change plan, proposed version, and results. Edit the source and record the affected layers and dependencies in the change plan.
   On another event, select the same team and use **Add to draft**. The matching open draft is preselected. **Save to** also offers a new draft. Each later request keeps its own source frame, observations, desired change, and test criteria in `coaching-requests/` alongside the first request. The draft retains its original fork and Git worktree.
3. **Replay draft** runs the remainder of the match in Webots. Use **Watching** above the scrubber to switch between the main match and a trial, and **Compare match stats** for goals, passes, and shots after the fork. Hoca reconstructs the start from the recording and uses local restarts.
4. Review the next version, change title, summary, and changed files. **Save version** keeps the base controller's family name, increments the version, and files the editable title in the release history. The parent version, recorded match, source moment, and replay remain available. If the code changes after the run, replay it again before saving. **Discard draft** removes the draft from Hoca's trial picker while preserving the local worktree and replay.

Use `candidate.json`'s `change_plan.changes` for a short summary of the whole draft, and add `coaching_results` to attribute implemented changes to individual requests. Use lists of short descriptions keyed by `original` for the first request or by each later request's filename without `.json`. Hoca shows the summary above the newest-first history, marks requests without implementation details as pending, and saves the history with the released version. Open the parent link to follow the controller's earlier releases.

For a pass-handoff draft, `controller_definition` in `candidate.json` can replace the parent's wiring. Use the explicit format and increment the revision for each slot whose module changes. A wiring edit can be replayed and saved without changing Python files. Editing the wiring after a replay requires a new run before saving.

The B1 example is available at 0:03.68 in match `9cda44b067a3` with Blue's recorded controller selected. **Use B1 pass example** applies the Relay Outlet source change to the draft worktree. The resulting draft gives B1 a shielded turn and a pass back to B3 before B1 and B4 spread wide for a return pass.

Coaching requests mark their source frames on the scrubber and in Match events with one marker per coached team. **Filters → Coached moments** controls these markers. Trial replays show markers from the shared match up to their own fork.

**Download request** lets you hand the same package to a coding agent or run the local command from the RoboTurk stack. Use `--base` with a commit or ref to start from another code baseline. The default is the current checkout's committed HEAD.

```sh
python scripts/decision_changes.py create /path/to/hoca-change.json
```

## Watch a short trial

Select **Coach → Branches → Run Webots trial** once the candidate code is ready. Webots runs eight seconds using the candidate worktree and then waits in place. It starts from the recorded poses, velocities, score, and limits at an open-play decision frame. The branch shares the main match up to the fork and then shows the trial's own events. The playback controls and previous and next markers follow the game selected in **Watching**. **Branches → Return to fork** selects the main match and seeks the exact source frame. The score shows the controller name and release for each team. While watching the candidate, Hoca uses its proposed version or the Git commit if no version has been assigned.

## Use a controller in the match

The **i** button beside **Watching** opens the recorded controllers' release history. Select **Coach → Controllers** to pick Blue or Yellow and a saved release. **New draft** uses that release as the base, and **Replay rest of match** runs it to the end of regulation. After editing a coaching draft, select **Branches → Replay draft**. **Compare match stats** shows each side's goals, completed passes, and shots after the fork. A pass counts as complete if the intended receiver is the first other robot to establish possession within 2.5 seconds and before the next kick or restart.

The remainder reconstructs poses, velocities, ball state, identifiable possession, score, team ends, active playbooks and limits, and the remaining period clock from the source. It uses local restarts and starts a fresh kickoff for the second half. Exact Webots physics, controller memory, and the official referee's internal state require checkpoints beyond the recording. The two timelines share their recorded prefix and may differ in elapsed replay time because the branch advances the playing clock continuously. Use the comparison to inspect consequences in the reconstructed simulation.

**Branches → Continue with this controller** is also available for a paused eight-second preview. It resumes that Webots process as the match continuation and preserves the original timeline and Git checkout. A live Practice match hands off its simulator. Live Game mode keeps its fixed controllers.

## Continue from a short trial

Commit the candidate controller changes and run a preview of that commit. **Merge & continue** fast-forwards the local main branch to the tested commit, or verifies that main already includes it. If main has diverged, merge the tested commit before selecting the action. Hoca archives and ends the original simulator if it is still live. The candidate resumes in the same Webots process from the end of the preview. Viewers following the original match move to the live branch. You can still select the original recording to review it.

The branch reconstructs an open-play start and continues with the local match logic. Both teams run under the candidate build, so an edit to shared controller code may affect both teams. Use matched trials against a fixed opponent to judge a candidate's effectiveness. Exact restoration of the original match will require the controllers' internal state and the official referee state. Hoca stores the trial build and each run's raw Webots recording locally beside the timeline.

## Bump the highest layer changed

| Version field | What changed | Example from v1.0.0 |
| --- | --- | --- |
| Patch | Execution of an individual skill within the existing action contract | Cushion the first touch more reliably → **v1.0.1** |
| Minor | Coordination across robots within a play or interaction | Time the outlet run and release together, with a revised receiving skill → **v1.1.0** |
| Major | Team-wide strategy, play selection, or how roles are allocated across situations | Switch from a fixed presser assignment to choosing the press and cover as a unit → **v2.0.0** |

Classify the highest layer whose **decisions or behavior** change. Wiring several files together can support a lower-level change. A change that breaks an existing controller or skill interface takes a major bump as well. Keep runtime decision scoring separate from the evaluation used to compare versions. Report changes to the latter as changes to the test protocol and keep the comparison protocol fixed within a trial.

```sh
python scripts/decision_changes.py version 1.0.0 behavior interaction
```

A controller release pins the versions of the behaviors it uses. Record dependencies by component, interface, and the source commit or policy artifact used. Once the candidate has been tested, record the results, commit the changes with their source moment, and review them for promotion through the [controller catalog](CONTROLLER_VERSIONS.md).
