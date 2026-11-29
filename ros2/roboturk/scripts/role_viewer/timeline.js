"use strict";

function createTimelineControls(match, currentFrame, currentRobot, timeText) {
  const timeline = match.decision_timeline;
  const onBranch = match.active_timeline === "branch";
  const variant = match.trial_variant || "";
  const endpoint = `timeline${variant ? `?trial=${variant}` : ""}`;
  let extend = () => {};

  function show(branch, frame, trial = variant, coach = false, team, base) {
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
    url.searchParams.set("frame", frame);
    const robot = currentRobot();
    if (robot) url.searchParams.set("robot", robot);
    location.assign(url);
  }

  if (timeline) {
    const byId = (id) => document.getElementById(id);
    const panel = byId("decision-timelines");
    const original = byId("main-timeline");
    const candidate = byId("candidate-timeline");
    const run = byId("timeline-run");
    const remainder = byId("timeline-remainder");
    const draftReplay = byId("draft-replay");
    const draft = Boolean(timeline.draft_state);
    const promote = byId("timeline-promote");
    const use = byId("timeline-use");
    const picker = byId("trial-picker");
    const status = byId("timeline-status");
    const feedback = byId("trial-feedback");
    panel.hidden = false;
    candidate.hidden = false;
    byId("trial-menu").hidden = false;
    original.setAttribute("aria-pressed", String(!onBranch));
    candidate.setAttribute("aria-pressed", String(onBranch));
    byId("candidate-title").textContent = timeline.title;
    candidate.title = timeline.title;
    document.getElementById("events-title").textContent = onBranch ? "Branch events" : "Match events";
    for (const trial of match.alternate_trials ?? []) {
      const duration = trial.draft_state === "editing" ? " · Draft"
        : trial.run_mode === "remainder" ? " · Full match" : " · Preview";
      picker.add(new Option(trial.title + duration, trial.variant));
    }
    picker.value = variant;
    byId("trial-picker-label").hidden = picker.options.length < 2;
    picker.addEventListener("change", () => show(true, currentFrame(), picker.value));
    const forkLabel = `Fork at ${timeText(timeline.fork_time, 2)}`;

    function trialStatus(message, showFeedback = false) {
      status.textContent = `${forkLabel} · ${message}`;
      feedback.textContent = showFeedback ? message : "";
      feedback.hidden = !showFeedback;
    }

    extend = (end) => {
      const scale = Math.max(timeline.parent_end, end, 0.04);
      panel.style.setProperty("--parent-end", `${100 * timeline.parent_end / scale}%`);
      panel.style.setProperty("--fork", `${100 * timeline.fork_time / scale}%`);
      panel.style.setProperty("--branch-end", `${100 * end / scale}%`);
    };

    function renderStatus(latest) {
      if (!match.telemetry_url || latest.status === "finished") extend(latest.trial_end);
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
      trialStatus(labels[latest.status], ["failed", "running", "switching"].includes(latest.status));
      byId("main-title").textContent = latest.promoted ? "Original match" : "Main match";
      run.textContent = latest.status === "ready" ? "Run again" : "Run Webots trial";
      run.disabled = ["running", "switching"].includes(latest.status);
      run.hidden = Boolean(latest.promoted) || draft;
      remainder.hidden = Boolean(latest.promoted) || draft;
      remainder.disabled = run.disabled;
      draftReplay.disabled = run.disabled;
      byId("draft-discard").disabled = run.disabled;
      const canUse = !draft && onBranch && latest.resumable && latest.build && !latest.build.working_copy_sha256
        && !(match.alternate_trials ?? []).some(trial => trial.promoted);
      promote.hidden = !canUse || Boolean(timeline.selected_controller);
      use.hidden = !canUse || match.locked_game;
    }

    renderStatus(timeline);
    original.addEventListener("click", () => {
      if (onBranch) show(false, Math.min(currentFrame(), timeline.parent_last));
    });
    candidate.addEventListener("click", () => {
      if (!onBranch) show(true, timeline.fork_tick);
    });
    byId("timeline-reset").addEventListener("click", () => show(false, timeline.fork_tick));

    async function checkTrial() {
      try {
        const response = await fetch(endpoint);
        if (!response.ok) throw new Error();
        const { timeline: latest } = await response.json();
        if (!latest) throw new Error();
        if (["running", "switching", "continuing"].includes(latest.status)) setTimeout(checkTrial, 750);
        else if (onBranch && ["ready", "finished"].includes(latest.status)) show(true, timeline.fork_tick);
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
        } else show(true, timeline.fork_tick);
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
          if (action === "save-version") show(true, currentFrame());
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
    requestFromMain: (team, base) => show(false, Math.min(currentFrame(), timeline.parent_last), variant, true, team, base),
    extend };
}
