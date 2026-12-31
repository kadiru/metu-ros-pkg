"use strict";

// Use the same pass window as the event log. During a pass the previous
// holder can persist in the possession filter for several frames.
function ballReadout(frame, keys, pass, robotName) {
  const receiver = frame.roles.indexOf("Receiver");
  const takeover = teammateTakeover(frame, pass, keys);
  const holder = keys[frame.owner] ? robotName(frame.owner) : null;
  const label = receiver >= 0 && keys[receiver] && !takeover ? "Pass to " + robotName(receiver)
    : holder ? holder + " in control" : frame.owner === null ? "Loose ball" : "—";
  return { label, takeover };
}

function commandReadout(audit) {
  const [vx, vy, turn, duty, kick] = audit?.command ?? [];
  const chip = kick > 0 && audit.kick_elevation > 0;
  const speed = value => Number.isFinite(value) ? value.toFixed(2) + " m/s" : "—";
  return {
    travel: Number.isFinite(vx) && Number.isFinite(vy) ? speed(Math.hypot(vx, vy)) : "—",
    turn: Number.isFinite(turn) ? (turn > 0 ? "↶ " : turn < 0 ? "↷ " : "") + Math.abs(turn).toFixed(2) + " rad/s" : "—",
    dribbler: Number.isFinite(duty) ? Math.round(duty * 100) + "%" : "—",
    kicker: chip ? "Chip " + Math.round(audit.kick_elevation * 180 / Math.PI) + "°" : "Kick",
    kick: kick === 0 ? "Off" : speed(kick),
  };
}

function shortTask(task) {
  const brief = {
    "Hold your formation position until the ball is in play.": "Hold formation",
    "Wait for the kickoff pass, then receive it.": "Wait for kickoff pass",
    "Wait for another robot to touch the ball.": "Wait for another touch",
    "Face the ball and prepare to receive": "Face ball to receive",
  };
  return brief[task] || task.replace(/\.$/, "");
}

// Index only observed changes, including one-tick kicks. Seeks (even backwards)
// and late-arriving live batches see the same boundaries as steady playback.
function createTaskHistory(frames, robotTask) {
  const history = new Map();
  return (robot, tick) => {
    if (!history.has(robot)) history.set(robot, { count: 0, changes: [] });
    const record = history.get(robot);
    const changes = record.changes;
    for (; record.count < frames.length; record.count++) {
      const frame = frames[record.count];
      const role = frame.roles[robot];
      const task = robotTask(frame, robot);
      const firing = frame.allocation?.[robot]?.command?.[4] > 0;
      const prior = changes.at(-1);
      if (!prior || prior.role !== role || prior.task !== task || firing !== prior.firing) {
        changes.push({ tick: record.count, role, task, firing });
      }
    }
    const index = changes.findLastIndex(change => change.tick <= tick);
    return { before: changes[index - 1], current: changes[index], after: changes[index + 1] };
  };
}

function createMindView({
  frames, keys, events, robotName, robotTask, roleName, roleColors, explain, refereeState, commandName,
  teamMode, replayTime, choose, seek, render, open,
}) {
  const el = id => document.getElementById(id);
  const panel = el("mind");
  const graph = el("mind-graph");
  const players = el("mind-players");
  const details = el("mind-reasons");
  const taskHistory = createTaskHistory(frames, robotTask);
  const teams = ["blue", "yellow"];
  const rows = new Map();
  let activeRobot;
  let previousTick;
  let nextTick;

  function setView(show) {
    panel.hidden = !show;
    el("review-tools").hidden = el("event-scroll").hidden = show;
    el("events-title").setAttribute("aria-pressed", String(!show));
    el("mind-toggle").setAttribute("aria-pressed", String(show));
    panel.closest(".workspace").toggleAttribute("data-mind", show);
  }
  setView(open);
  function switchView(show) {
    setView(show);
    if (location.protocol === "http:" || location.protocol === "https:") {
      const url = new URL(location.href);
      if (show) url.searchParams.set("mind", "1");
      else url.searchParams.delete("mind");
      history.replaceState(history.state, "", url);
    }
    render();
  }
  el("events-title").addEventListener("click", () => switchView(false));
  el("mind-toggle").addEventListener("click", () => switchView(true));
  for (const side of teams) {
    el("mind-" + side).addEventListener("click", () => {
      const sameNumber = keys.findIndex(([team, id]) => team === side && id === keys[activeRobot][1]);
      const robot = sameNumber >= 0 ? sameNumber : keys.findIndex(([team]) => team === side);
      if (robot >= 0) choose(robot);
    });
  }
  el("mind-prev").addEventListener("click", () => seek(previousTick));
  el("mind-next").addEventListener("click", () => seek(nextTick));

  function put(id, value) {
    const node = el("mind-" + id);
    const label = value || "—";
    if (node.textContent !== label) node.textContent = label;
    node.title = label;
  }

  function buildRows(team) {
    rows.clear();
    players.replaceChildren();
    keys.forEach(([color], robot) => {
      if (color !== team) return;
      const row = document.createElement("button");
      row.type = "button";
      const number = document.createElement("strong");
      number.textContent = robotName(robot);
      const role = document.createElement("span");
      const arrow = document.createElement("i");
      arrow.setAttribute("aria-hidden", "true");
      arrow.textContent = "→";
      const task = document.createElement("span");
      row.append(number, role, arrow, task);
      row.addEventListener("click", () => choose(robot));
      rows.set(robot, { row, role, task });
      players.append(row);
    });
    graph.dataset.team = team;
    for (const side of teams) {
      el("mind-" + side).disabled = !keys.some(([color]) => color === side);
      el("mind-" + side).setAttribute("aria-pressed", String(side === team));
    }
  }

  function evidence(frame, robot, tick, pass) {
    const items = [];
    const team = keys[robot][0];
    const audit = frame.allocation?.[robot];
    const play = frame.plays?.[teams.indexOf(team)];
    // A candidate receiver and a dispatched kick are different decisions.
    const choice = events.find(([at, , , , data]) => at === tick && data?.actor === robot && data.pass_evaluation)?.[4];
    if (frame.command) items.push(["Last referee call", commandName(frame.command)]);
    if (pass && keys[pass.actor]?.[0] === team) {
      items.push(["Open pass", robotName(pass.actor) + " → " + robotName(pass.receiver) + " · receiver still assigned"]);
    }
    if (choice) {
      const report = choice.pass_evaluation;
      items.push(["Pass option", [report.receiver, report.evaluator, report.reason].filter(Boolean).join(" · ")]);
      const release = choice.pass_release;
      if (release) items.push(["Release", [release.kind, release.module, release.reason].filter(Boolean).join(" · ")]);
    } else if (play?.reason && graph.hasAttribute("data-takeover")) {
      items.push(["Team note", play.reason]);
    }
    if (audit?.basis) items.push(["Assignment", explain(frame, frame.roles[robot], audit, team)]);
    if (!audit?.task && !(audit?.command?.[4] > 0)) items.push(["Behavior", "Only the role description is available."]);
    if (audit?.decision && audit.decision !== play?.reason && audit.decision !== choice?.pass_evaluation?.reason) {
      items.push(["Robot note", audit.decision]);
    }
    if (audit?.target?.length === 2 && audit.target.every(Number.isFinite)) {
      items.push(["Role target", audit.target.map(v => v.toFixed(2)).join(", ") + " m"]);
    }
    if (Number.isFinite(audit?.command?.[0]) && Number.isFinite(audit.command[1])) {
      const [x, y] = audit.command;
      items.push(["Robot axes", x.toFixed(2) + " m/s forward · " + y.toFixed(2) + " m/s left"]);
    }
    if (Number.isFinite(audit?.measured_speed)) items.push(["Measured", audit.measured_speed.toFixed(2) + " m/s"]);
    details.replaceChildren(...items.flatMap(([label, value]) => {
      const dt = document.createElement("dt"), dd = document.createElement("dd");
      dt.textContent = label;
      dd.textContent = value;
      return [dt, dd];
    }));
  }

  function update(tick, robot, pass, ball) {
    if (panel.hidden) return;
    const frame = frames[tick];
    graph.hidden = !frame || !keys[robot];
    el("mind-wait").hidden = !graph.hidden;
    if (graph.hidden) return;
    activeRobot = robot;
    const team = keys[robot][0];
    if (graph.dataset.team !== team) buildRows(team);
    const side = teams.indexOf(team);
    const plan = frame.plays?.[side];
    const phase = frame.phases?.[side];
    put("controller", el(team + "-controller").textContent);
    put("referee", refereeState(frame));
    put("ball", ball.label);
    put("mode", teamMode(phase));
    put("play", plan?.play);
    put("step", plan?.step);
    const split = ball.takeover && keys[pass.actor][0] === team;
    graph.toggleAttribute("data-takeover", split);
    // Show recent changes by match time, so that pausing freezes the highlights.
    let recent = tick;
    while (recent > 0 && frame.t - frames[recent - 1].t <= 0.48) recent--;
    const earlier = frames[recent];
    for (const [id, value] of [["mode", earlier.phases?.[side]], ["play", earlier.plays?.[side]?.play],
      ["step", earlier.plays?.[side]?.step]]) {
      const node = el("mind-" + id);
      const previous = id === "mode" ? teamMode(value) : value;
      node.parentElement.toggleAttribute("data-changed", Boolean(previous && previous !== node.textContent));
    }
    let remaining = rows.size;
    for (const [index, { row, role, task }] of rows) {
      remaining--;
      const raw = frame.roles[index];
      const assignment = roleName(raw) || "—";
      const behavior = robotTask(frame, index);
      const audit = frame.allocation?.[index];
      const recorded = Boolean(audit?.task || audit?.command?.[4] > 0);
      if (role.textContent !== assignment) role.textContent = assignment;
      const brief = shortTask(behavior);
      if (task.textContent !== brief) task.textContent = brief;
      row.toggleAttribute("data-changed", raw !== earlier.roles[index] || behavior !== robotTask(earlier, index));
      role.style.color = roleColors[raw] ?? "";
      task.classList.toggle("usual", !recorded);
      row.title = [robotName(index), assignment, behavior].join(" · ");
      row.setAttribute("aria-pressed", String(index === robot));
      if (index === robot) row.style.setProperty("--remaining", remaining);
      row.toggleAttribute("data-receiver", split && index === pass.receiver);
      row.toggleAttribute("data-holder", split && index === frame.owner);
    }
    const name = robotName(robot);
    const motion = frame.motion?.[robot];
    put("robot", name + " commands");
    el("mind-route").hidden = !motion;
    if (motion) put("route", "Motion · " + motion.replaceAll("_", " "));
    for (const [id, value] of Object.entries(commandReadout(frame.allocation?.[robot]))) put(id, value);

    const { before, current, after } = taskHistory(robot, tick);
    previousTick = before?.tick;
    nextTick = after?.tick;
    el("mind-prev").disabled = previousTick == null;
    el("mind-next").disabled = nextTick == null;
    put("since", name + " · Last change at " + replayTime(frames[current.tick].t, 2));
    put("change-label", !before ? "First recorded assignment" : current.role !== before.role
      ? (roleName(before.role) || "—") + " → " + (roleName(current.role) || "—")
      : before.task !== current.task ? shortTask(before.task) + " → " + shortTask(current.task)
      : current.firing ? "Kick commanded" : "Kick ended");
    const feedback = el("mind-feedback");
    feedback.textContent = split ? robotName(frame.owner) + " has the ball. " + robotName(pass.receiver)
      + " is still assigned to receive." : plan?.reason || "";
    feedback.title = feedback.textContent;
    if (details.parentElement.open) evidence(frame, robot, tick, pass);
  }
  details.parentElement.addEventListener("toggle", () => { if (details.parentElement.open) render(); });
  return { update, isOpen: () => !panel.hidden };
}
