"use strict";

function createChoiceMenu(menu, choose) {
  const summary = menu.querySelector("summary");
  const value = summary.lastElementChild;
  const panel = menu.querySelector(".choice-menu-options");
  let options = [];
  let selected;
  let disabled;

  function setOptions(choices, initial) {
    menu.open = false;
    selected = choices.some(({ id }) => id === initial) ? initial : choices[0]?.id;
    options = choices.map(({ id, label }) => {
      const button = document.createElement("button");
      button.type = "button";
      button.textContent = label;
      button.addEventListener("click", () => {
        menu.open = false;
        summary.focus();
        if (id === selected) return;
        selected = id;
        updateSelection();
        choose(id);
      });
      return { id, label, button };
    });
    panel.replaceChildren(...options.map(({ button }) => button));
    updateSelection();
    setDisabled(options.length < 2);
  }

  function updateSelection() {
    value.textContent = options.find(({ id }) => id === selected)?.label ?? "—";
    for (const { id, button } of options) {
      const current = id === selected;
      button.toggleAttribute("data-selected", current);
      if (current) button.setAttribute("aria-current", "true");
      else button.removeAttribute("aria-current");
    }
  }

  function setDisabled(state) {
    if (disabled === state) return;
    disabled = state;
    summary.setAttribute("aria-disabled", String(state));
    summary.tabIndex = state ? -1 : 0;
    if (state) menu.open = false;
  }

  summary.addEventListener("click", (event) => {
    if (disabled) event.preventDefault();
  });
  menu.addEventListener("focusout", (event) => {
    if (event.relatedTarget && !menu.contains(event.relatedTarget)) menu.open = false;
  });
  menu.addEventListener("keydown", (event) => {
    if (disabled || !["ArrowDown", "ArrowUp"].includes(event.key)) return;
    event.preventDefault();
    const index = options.findIndex(({ button }) => button === document.activeElement);
    const step = event.key === "ArrowDown" ? 1 : -1;
    const next = index < 0 ? options.findIndex(option => option.id === selected)
      : (index + step + options.length) % options.length;
    menu.open = true;
    options[next]?.button.focus();
  });
  setDisabled(true);
  return { setOptions, setDisabled, focus: () => summary.focus(), get value() { return selected; } };
}

function createTimelineControls(match, currentFrame, currentRobot, timeText) {
  const timeline = match.decision_timeline;
  const onBranch = match.active_timeline === "branch";
  const variant = match.trial_variant || "";
  const endpoint = `timeline${variant ? `?trial=${variant}` : ""}`;

  function show(branch, frame, trial = variant, { coach = false, team, base, workspace = false } = {}) {
    const url = new URL(location.href);
    if (branch) url.searchParams.set("timeline", "branch");
    else url.searchParams.delete("timeline");
    if (trial) url.searchParams.set("trial", trial);
    else url.searchParams.delete("trial");
    if (coach) url.searchParams.set("coach", "1");
    else url.searchParams.delete("coach");
    if (coach && team) url.searchParams.set("team", team);
    else url.searchParams.delete("team");
    if (coach && base) url.searchParams.set("base", base);
    else url.searchParams.delete("base");
    if (workspace) url.searchParams.set("workspace", "branches");
    else url.searchParams.delete("workspace");
    url.searchParams.set("frame", frame);
    const robot = currentRobot();
    if (robot) url.searchParams.set("robot", robot);
    location.assign(url);
  }

  const byId = (id) => document.getElementById(id);
  const alternatives = new Map((match.alternate_trials ?? []).map(trial => [trial.variant, trial]));
  if (onBranch && !alternatives.has(variant)) alternatives.set(variant, timeline);
  const choices = [{ id: "main", label: "Main match" }];
  for (const [id, trial] of alternatives) {
    const team = trial.team === "blue" ? "Blue" : "Yellow";
    const kind = trial.archived || trial.draft_state === "discarded" ? "archived replay"
      : trial.promoted ? "continuation" : trial.draft_state === "editing" ? "draft"
      : ["remainder", "pass-comparison"].includes(trial.run_mode) ? "trial" : "preview";
    const prefix = `${team} · `;
    const name = trial.title.startsWith(prefix) ? trial.title.slice(prefix.length) : trial.title;
    choices.push({ id, label: `${team} ${kind} · ${name}` });
  }
  const watchMenu = createChoiceMenu(byId("watch-source"), (id) => {
    const target = alternatives.get(id);
    if (target) show(true, target.fork_tick, id);
    else show(false, Math.min(currentFrame(), timeline?.parent_last ?? currentFrame()));
  });
  watchMenu.setOptions(choices, onBranch ? variant : "main");

  if (timeline) {
    const run = byId("timeline-run");
    const remainder = byId("timeline-remainder");
    const draftReplay = byId("draft-replay");
    const draft = Boolean(timeline.draft_state);
    const promote = byId("timeline-promote");
    const use = byId("timeline-use");
    const watchTrial = byId("watch-trial");
    const status = byId("timeline-status");
    const feedback = byId("trial-feedback");
    document.getElementById("events-title").textContent = onBranch ? "Branch events" : "Match events";
    watchTrial.hidden = onBranch;
    watchTrial.addEventListener("click", () => show(true, timeline.fork_tick, variant, { workspace: true }));
    byId("branch-name").textContent = timeline.title;
    const forkLabel = `Fork at ${timeText(timeline.fork_time, 2)}`;

    function trialStatus(message, showFeedback = false) {
      status.textContent = `${forkLabel} · ${message}`;
      feedback.textContent = showFeedback ? message : "";
      feedback.hidden = !showFeedback;
    }

    function renderStatus(latest) {
      const labels = {
        ready: latest.resumable ? "Webots paused at the end of the trial" : "Recorded open-play trial",
        failed: "Webots trial failed. You can retry.",
        running: "Running Webots trial…", awaiting: "Awaiting a Webots trial",
        switching: "Ending the original match…", continuing: "Live on this branch", finished: "Branch match finished",
      };
      if (latest.run_mode === "remainder") {
        labels.running = "Replaying the rest of the match in Webots…";
        labels.finished = "Replay complete · Local restarts";
      }
      if (latest.run_mode === "pass-comparison") labels.finished = "Matched Webots trial complete";
      const queued = !onBranch && latest.draft_state === "editing" && latest.status === "awaiting";
      if (queued) {
        const count = 1 + (alternatives.get(variant)?.coaching_frames?.length ?? 0);
        labels.awaiting = `Draft has ${count} coaching ${count === 1 ? "note" : "notes"}. Open it from Watching.`;
      }
      if (latest.archived) labels[latest.status] = "Archived replay";
      trialStatus(labels[latest.status], queued || ["failed", "running", "switching"].includes(latest.status));
      run.textContent = latest.status === "ready" ? "Run again" : "Run Webots trial";
      run.disabled = ["running", "switching"].includes(latest.status);
      run.hidden = Boolean(latest.promoted || latest.archived) || draft || latest.run_mode === "pass-comparison";
      remainder.hidden = run.hidden;
      remainder.disabled = run.disabled;
      draftReplay.disabled = run.disabled;
      byId("draft-discard").disabled = run.disabled;
      const canUse = !draft && !latest.archived && onBranch && latest.resumable && latest.build && !latest.build.working_copy_sha256
        && !(match.alternate_trials ?? []).some(trial => trial.promoted);
      promote.hidden = !canUse || Boolean(timeline.selected_controller);
      use.hidden = !canUse || match.locked_game;
    }

    renderStatus(timeline);
    byId("timeline-reset").addEventListener("click", () => show(false, timeline.fork_tick));

    async function checkTrial() {
      try {
        const response = await fetch(endpoint);
        if (!response.ok) throw new Error();
        const { timeline: latest } = await response.json();
        if (!latest) throw new Error();
        if (["running", "switching", "continuing"].includes(latest.status)) setTimeout(checkTrial, 750);
        else if (onBranch && ["ready", "finished"].includes(latest.status)) {
          const workspace = !byId("coaching-workspace").hidden && !byId("branch-tools").hidden;
          show(true, timeline.fork_tick, variant, { workspace });
        }
        else renderStatus(latest);
      } catch {
        trialStatus("Could not check the Webots trial. Reload Hoca to reconnect.", true);
      }
    }

    async function startTrial(full) {
      run.disabled = remainder.disabled = draftReplay.disabled = true;
      if (draft) {
        byId("draft-publish").hidden = true;
        byId("draft-discard").disabled = true;
        byId("draft-feedback").textContent = "Starting Webots…";
      }
      try {
        const response = await fetch(endpoint, {
          method: "POST", headers: { "Content-Type": "application/json" },
          body: JSON.stringify(full ? { action: "run-remainder" } : {}),
        });
        const value = await response.json();
        if (!response.ok) throw new Error(value.error);
        if (draft) byId("draft-feedback").textContent = "Replaying the draft to the end of the match…";
        if (onBranch) {
          renderStatus(value);
          setTimeout(checkTrial, 750);
        } else show(true, timeline.fork_tick, variant, { workspace: true });
      } catch (error) {
        trialStatus(error.message || "Could not start the Webots trial.", true);
        run.disabled = remainder.disabled = draftReplay.disabled = false;
        if (draft) {
          byId("draft-discard").disabled = false;
          byId("draft-feedback").textContent = error.message;
          byId("draft-publish").hidden = !match.draft_details?.can_save;
        }
      }
    }
    run.addEventListener("click", () => startTrial(false));
    remainder.addEventListener("click", () => startTrial(true));
    if (draft && onBranch) {
      draftReplay.addEventListener("click", () => startTrial(true));
      const save = byId("draft-save");
      const discard = byId("draft-discard");
      async function concludeDraft(action) {
        draftReplay.disabled = save.disabled = discard.disabled = true;
        const feedback = byId("draft-feedback");
        feedback.textContent = action === "save-version" ? "Saving the tested controller…" : "Discarding draft…";
        try {
          const response = await fetch(endpoint, { method: "POST", headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ action, title: byId("draft-change-title").value }) });
          const result = await response.json();
          if (!response.ok) throw new Error(result.error);
          if (action === "save-version") show(true, currentFrame(), variant, { workspace: true });
          else show(false, timeline.fork_tick, "");
        } catch (error) {
          feedback.textContent = error.message;
          draftReplay.disabled = save.disabled = discard.disabled = false;
        }
      }
      byId("draft-publish").addEventListener("submit", (event) => {
        event.preventDefault();
        concludeDraft("save-version");
      });
      discard.addEventListener("click", () => concludeDraft("discard-draft"));
      byId("draft-copy").addEventListener("click", async () => {
        const feedback = byId("draft-feedback");
        try {
          await navigator.clipboard.writeText(timeline.worktree);
          feedback.textContent = "Draft workspace path copied.";
        } catch {
          feedback.textContent = timeline.worktree;
        }
      });
    }
    async function continueMatch(action) {
      use.disabled = promote.disabled = run.disabled = true;
      trialStatus(action === "continue" ? "Merging the tested commit and handing off Webots…"
        : "Continuing Webots with the tested controller…", true);
      try {
        const response = await fetch(endpoint, {
          method: "POST", headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ action }),
        });
        const value = await response.json();
        if (!response.ok) throw new Error(value.error);
        show(true, timeline.fork_tick);
      } catch (error) {
        trialStatus(error.message || "Could not continue the branch.", true);
        use.disabled = promote.disabled = run.disabled = false;
      }
    }
    promote.addEventListener("click", () => continueMatch("continue"));
    use.addEventListener("click", () => continueMatch("use-controller"));
    if (["running", "switching", "continuing"].includes(timeline.status)) setTimeout(checkTrial, 750);
  }

  return { open: (frame, trial) => show(true, frame, trial),
    keepWatchingMain: (frame, trial) => show(false, frame, trial),
    requestFromMain: (team, base) => show(false, Math.min(currentFrame(), timeline.parent_last),
      variant, { coach: true, team, base }) };
}
