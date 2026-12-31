"use strict";

const match = JSON.parse(document.getElementById("match-data").textContent);
const { frames = [], keys = [], positions = [], events = [] } = match;
const livePage = match.live === true;
const ownTeam = match.session?.team;
const kickFlightLimit = 2;
const kickResultWindow = 1.25;
const byId = (id) => document.getElementById(id);
const canvas = byId("pitch");
const pitchLabel = canvas.getAttribute("aria-label");
const ctx = canvas.getContext("2d");
const scrub = byId("scrub");
const playButton = byId("play");
const previousButton = byId("prev");
const nextButton = byId("next");
const liveButton = byId("go-live");
const clipToggle = byId("clip-toggle");
const clipPanel = byId("clip-panel");
const clipDownload = byId("clip-download");
const clipStatus = byId("clip-status");
const clipNote = byId("clip-note");
const changeCreate = byId("change-create");
const changeController = createChoiceMenu(byId("change-controller"), updateChangeController);
const branchControllers = match.branch_controllers ?? [];
const trialController = createChoiceMenu(byId("trial-controller"), showControllerReport);
const changeDraft = byId("change-draft");
const tryController = byId("try-controller");
const requestChangeButton = byId("review-change");
const coachingWorkspace = byId("coaching-workspace");
const coachToggle = byId("coach-toggle");
const coachingSections = [...byId("coaching-sections").querySelectorAll("button")];
const coachExample = byId("load-coach-example");
let coachingTrigger = null;
let draftId = null;
let useCoachExample = false;
const relayIntent = "B1 shields the ball while turning, passes back to B3, then B1 and B4 move wide for a return pass.";
let openCoaching = new URLSearchParams(location.search).get("coach") === "1";
const forecastToggle = byId("forecast-toggle");
const forecastSummary = byId("forecast-summary");
const forecastError = byId("forecast-error");
const forecastReplay = byId("forecast-replay");
const forecastViewpoint = byId("forecast-viewpoint");
const teamPaths = match.forecast?.team_paths;
const replayQuery = new URLSearchParams(location.search);
let requestedFrame = livePage && !match.active_timeline && replayQuery.has("frame")
  ? Number(replayQuery.get("frame")) : null;
if (!Number.isInteger(requestedFrame) || requestedFrame < 0) requestedFrame = null;
const requestedViewpoint = replayQuery.get("view");
const forecastLabel = teamPaths ? "Context + plans" : "Kalman";
byId("forecast-model-key").textContent = forecastLabel;
forecastViewpoint.hidden = !teamPaths;
forecastViewpoint.value = ["blue", "yellow"].includes(requestedViewpoint)
  ? requestedViewpoint : ownTeam ?? "blue";
const teams = {
  blue: { label: "Blue", solid: "#639bff", pale: "#bcd3ff", ink: "#0b264c" },
  yellow: { label: "Yellow", solid: "#f5cd58", pale: "#ffe5a1", ink: "#382c0a" },
};
const layout = { length: 9.9, width: 6.8 };
const phaseReasons = {
  Attack: "Its team is building an attack.",
  Defend: "The opponent has possession or a pass in flight.",
  Recover: "The ball is loose.",
};
const roleTasks = {
  Keeper: "Protect its own goal and collect loose balls in reach.",
  Chaser: "Reach the loose ball and bring it under control.",
  Presser: "Close down the opposing ball carrier.",
  Interceptor: "Meet the opposing pass and secure the ball.",
  Carrier: "Control the ball and advance the attack.",
  Receiver: "Move into the passing lane and bring the pass under control.",
  "Pass outlet": "Face the carrier and get into position before the pass.",
  "Spin outlet": "Hold the outlet for the spin pass.",
  "Left wing": "Offer an outlet on the left side of the attack.",
  "Right wing": "Offer an outlet on the right side of the attack.",
  Anchor: "Hold a deeper support position behind the ball.",
  Marker: "Track the opponent closest to this team's goal.",
  Screen: "Screen the route through the middle.",
  Cover: "Hold a deeper defensive position.",
  "Guard box": "Cover the return lane while the keeper plays the ball.",
  "Block outlet": "Cover the outlet from the opposing goal area.",
  Contain: "Drop goal-side and protect against the release.",
  Outlet: "Offer the keeper a passing option.",
  kickoff: "Drive to the assigned spot for kickoff.",
  Kickoff: "Put the centered ball back into play.",
  "Kickoff receiver": "Wait for the kickoff pass, then receive it.",
  "Kickoff support": "Hold a support position until the ball is in play.",
  "Stand clear": "Keep clear of the ball during the restart.",
  Pass: "Take the awarded free kick as a pass.",
  Receive: "Move into position for the free-kick pass.",
  hold: "Hold position for the referee.",
};
const roleActions = {
  Keeper: "Protect goal", Chaser: "Recover the ball", Presser: "Close down carrier",
  Interceptor: "Meet the pass", Carrier: "Carry the ball", Receiver: "Cushion the pass",
  "Pass outlet": "Prepare to receive",
  "Spin outlet": "Hold passing lane", "Left wing": "Offer an outlet", "Right wing": "Offer an outlet",
  Anchor: "Stay behind the ball", Marker: "Track an opponent", Screen: "Block the middle",
  Cover: "Protect space behind", "Guard box": "Cover the return lane", "Block outlet": "Cover the outlet",
  Contain: "Drop goal-side", Outlet: "Offer an outlet", kickoff: "Set up for kickoff",
  Kickoff: "Take kickoff", "Kickoff receiver": "Receive kickoff", "Kickoff support": "Hold formation",
  "Stand clear": "Keep clear", Pass: "Take the free kick", Receive: "Receive the free kick", hold: "Hold position",
};
const roleColors = {
  Keeper: "#b4b6f1", Chaser: "#84dec5", Presser: "#ffae94",
  Interceptor: "#73d4cb",
  Carrier: "#ace38c", Receiver: "#86d4fa", "Pass outlet": "#86d4fa", "Spin outlet": "#86d4fa", "Left wing": "#8cb0ff", "Right wing": "#b7a3f4",
  Anchor: "#c1d69f", Marker: "#efbf87", Screen: "#ebd18f", Cover: "#edb1a0",
  "Guard box": "#d0a9cf", "Block outlet": "#d9b29b", Contain: "#f8a19e", Outlet: "#97dfb2",
  kickoff: "#b8c7d5", Kickoff: "#9ec5e9", "Kickoff receiver": "#86d4fa", "Kickoff support": "#b7a3f4", "Stand clear": "#9daebc",
  Pass: "#9fcce6", Receive: "#95dcea", hold: "#a0afc4",
};
let frameIndex = match.intro?.frame ?? 0;
let sourceHeader = match;
let clipStart = null;
let clipEnd = null;
let clipReview = null;
let requestingChange = false;
let branchPending = false;
let selected = match.intro?.robot ?? 0;
let forecastEnabled = Boolean(match.forecast && replayQuery.get("forecast") === "1");
if (!livePage && replayQuery.has("frame")) {
  const frame = Number(replayQuery.get("frame"));
  if (Number.isInteger(frame) && frame >= 0 && frame < frames.length) frameIndex = frame;
} else if (forecastEnabled) {
  const valid = match.forecast.states.findIndex((row, index) => row && index >= frameIndex);
  if (valid >= 0) frameIndex = valid;
}
if (!livePage && replayQuery.has("robot")) {
  const robot = keys.findIndex((_, robot) => robotName(robot) === replayQuery.get("robot"));
  if (robot >= 0) selected = robot;
}
let initialLimits;
let limits;
let slidersEditable;
let lastSliderValues;
let limitWrites = Promise.resolve();
const pendingLimits = new Map();
const limitsByFrame = [];
let following = livePage && requestedFrame === null;
let finished = false;
let matchFailed = false;
let feedError = false;
let solo = false;
let playing = false;
let playbackRate = 1;
let playbackStart = 0;
let animationStart = 0;
let animationFrame = 0;
let canvasWidth = 0;
let canvasHeight = 0;
const teamEnabled = { blue: true, yellow: true };
const robotEnabled = [];
const overlayEnabled = new Set(match.intro?.overlays ?? []);
const lineup = [];
const teamPlans = {};
const filterButtons = [];
const teamButtons = {};
const motionControls = createLimitControls(byId("motion-limits"), match.limit_ranges, changeLimit);
const review = createMatchReview({
  frames, keys, positions, events, robotName, roleName, robotTask, timeText: replayTime, seek, render,
  selectedRobot: () => selected, openClip: openMomentClip,
  coachEvents: Boolean(match.setup_url && !match.active_timeline),
  coachedForks: (match.alternate_trials ?? []).filter(trial => trial.coached)
    .flatMap(trial => [trial.fork_tick, ...(trial.coaching_frames ?? [])].map(tick => ({
      team: trial.team, fork_tick: tick, title: trial.title,
    }))).filter(moment => !match.active_timeline || moment.fork_tick <= match.decision_timeline.fork_tick),
});
const timelineControls = createTimelineControls(
  match, () => frameIndex, () => keys[selected] && robotName(selected), replayTime,
);
const mind = createMindView({
  frames, keys, events, robotName, robotTask, roleName, roleColors, explain, refereeState, commandName,
  teamMode, replayTime, choose, seek, render, open: replayQuery.get("mind") === "1" || match.intro?.mind === true,
});

function robotName(index) {
  const [team, number] = keys[index];
  return `${team[0].toUpperCase()}${number}`;
}

function roleName(role) {
  if (role === "kickoff") return "Kickoff setup";
  if (role === "hold") return "Hold";
  return role;
}

function clockText(seconds) {
  const whole = Math.max(0, Math.ceil(seconds - 0.000001));
  return `${Math.floor(whole / 60)}:${String(whole % 60).padStart(2, "0")}`;
}

function replayTime(seconds, precision = 1) {
  const scale = 10 ** precision;
  const ticks = Math.round(seconds * scale);
  const minutes = Math.floor(ticks / (60 * scale));
  const wholeSeconds = String(Math.floor(ticks / scale) % 60).padStart(2, "0");
  const fraction = String(ticks % scale).padStart(precision, "0");
  return `${minutes}:${wholeSeconds}.${fraction}`;
}

function commandName(command) {
  if (!command) return "—";
  const names = { NORMAL_START: "Play", FORCE_START: "Force start", STOP: "Stop", HALT: "Halt" };
  if (command in names) return names[command];
  const match = command.match(/^(PREPARE_KICKOFF|DIRECT_FREE|BALL_PLACEMENT)_(BLUE|YELLOW)$/);
  if (match) {
    const action = { PREPARE_KICKOFF: "kickoff setup", DIRECT_FREE: "free kick", BALL_PLACEMENT: "ball placement" };
    return `${teams[match[2].toLowerCase()].label} ${action[match[1]]}`;
  }
  return command.toLowerCase().replaceAll("_", " ");
}

function refereeState(frame) {
  if (frame.mode === "halt") return "Halt";
  if (frame.mode === "running" && !frame.restricted_to) return "In play";
  if (frame.command === "NORMAL_START" && teams[frame.restricted_to]) {
    return teams[frame.restricted_to].label + " kickoff";
  }
  return frame.command ? commandName(frame.command) : frame.mode === "stop" ? "Stop" : "—";
}

function addLimitSample(frame) {
  limitsByFrame.push(frame.limits || limitsByFrame.at(-1) || initialLimits);
}

function goTo(index) {
  frameIndex = Math.max(0, Math.min(index, frames.length - 1));
  render();
}

// The original game has one review position. Watching a trial, following a live
// match or just opening a link should never overwrite the coach's place.
let reviewTimer;
let pendingReview;
let reviewWrite = Promise.resolve();
function rememberPosition() {
  if (!match.recording && !(match.setup_url && livePage && finished && !match.active_timeline)) return;
  if (!keys[selected] || !frames[frameIndex]) return;
  pendingReview = { frame: frameIndex, robot: robotName(selected) };
  clearTimeout(reviewTimer);
  reviewTimer = setTimeout(flushReview, 300);
}

function flushReview() {
  if (!pendingReview) return reviewWrite;
  const body = JSON.stringify(pendingReview);
  pendingReview = null;
  reviewWrite = reviewWrite.then(async () => {
    try {
      const response = await fetch("review", {
        method: "POST", headers: { "Content-Type": "application/json" }, body, keepalive: true,
      });
      byId("review-error").hidden = response.ok;
    } catch {
      byId("review-error").hidden = false;
    }
  });
  return reviewWrite;
}

window.addEventListener("pagehide", flushReview);

function seek(index, robot) {
  if (Number.isInteger(robot) && keys[robot]) selected = robot;
  requestedFrame = null;
  following = false;
  pause();
  goTo(index);
  rememberPosition();
}

function updateClipRange() {
  for (const [id, tick] of [["clip-start", clipStart], ["clip-end", clipEnd]]) {
    byId(id).textContent = tick === null ? "—" : replayTime(frames[tick].t);
  }
  const valid = clipStart !== null && clipEnd !== null && clipEnd > clipStart;
  const containsDecision = valid && clipReview && clipStart <= clipReview.tick && clipReview.tick <= clipEnd;
  const hasRequest = Boolean(containsDecision && byId("change-title").value.trim() && clipNote.value.trim());
  clipDownload.disabled = requestingChange ? !hasRequest : !valid;
  changeCreate.disabled = branchPending || !requestingChange || !hasRequest;
  if (requestingChange && !containsDecision) {
    clipStatus.textContent = "Keep the decision frame inside the evidence range.";
  } else if (requestingChange && !hasRequest) {
    clipStatus.textContent = "Enter a title and the decision you want the team to make.";
  } else if (valid) {
    const duration = frames[clipEnd].t - frames[clipStart].t;
    clipStatus.textContent = `${duration.toFixed(2)} s · ${clipEnd - clipStart + 1} samples`;
  } else {
    clipStatus.textContent = clipStart === null ? "Scrub or play to the start, then mark it."
      : clipEnd === null ? "Move to the end of the moment, then mark it."
      : "Mark an end after the start.";
  }
}

function showCoachingSection(section, trigger) {
  if (trigger && !coachingWorkspace.contains(trigger)) coachingTrigger = trigger;
  coachingWorkspace.hidden = false;
  coachToggle.setAttribute("aria-expanded", "true");
  for (const button of coachingSections) {
    const panel = byId(button.getAttribute("aria-controls"));
    const active = panel.id === section;
    button.setAttribute("aria-pressed", String(active));
    panel.hidden = !active;
  }
}

function closeCoaching() {
  coachingWorkspace.hidden = true;
  coachToggle.setAttribute("aria-expanded", "false");
  (coachingTrigger?.isConnected ? coachingTrigger : coachToggle).focus();
  coachingTrigger = null;
}

function showClipForm(requestChange, trigger) {
  requestingChange = requestChange;
  byId(requestChange ? "coach-request" : "clip-export").append(clipPanel);
  clipPanel.hidden = false;
  clipPanel.setAttribute("aria-label", requestChange ? "Coaching request" : "Export a telemetry clip");
  clipToggle.setAttribute("aria-expanded", String(!requestChange));
  byId("change-fields").hidden = !requestChange;
  changeCreate.hidden = !requestChange || !match.setup_url || location.protocol === "file:";
  clipDownload.textContent = requestChange ? "Download request" : "Download JSON";
  clipDownload.classList.toggle("primary", changeCreate.hidden);
  byId("clip-note-label").textContent = requestChange ? "Desired decision or outcome" : "Observation or suggested play";
  if (requestChange) showCoachingSection("moment-tools", trigger);
}

function openMomentClip(anchor, note, requestChange = false) {
  const trigger = document.activeElement;
  seek(anchor.tick);
  clipReview = anchor;
  clipStart = Math.max(0, frames.findLastIndex((frame) => frame.t <= anchor.time_s - 2));
  const end = frames.findIndex((frame) => frame.t >= anchor.time_s + 2);
  clipEnd = end < 0 ? frames.length - 1 : end;
  showClipForm(requestChange, trigger);
  if (requestChange) {
    const coachingPlay = anchor.coaching_play;
    byId("change-title").value = coachingPlay?.objective?.slice(0, 100) || `Decision at ${replayTime(anchor.time_s)}`;
    byId("change-team").value = anchor.team || coachingPlay?.team || keys[anchor.robot]?.[0] || "blue";
    byId("change-moment").textContent = replayTime(anchor.time_s, 2);
    byId("change-observed").value = (anchor.markers ?? []).map(marker => marker.label).filter(Boolean).join(" · ").slice(0, 4000);
    byId("change-acceptance").value = "";
    byId("change-controller-fields").hidden = changeCreate.hidden;
    draftId = crypto.randomUUID();
    useCoachExample = false;
    selectControllerForTeam(changeController, byId("change-team").value, anchor.baseController);
    selectCoachingDraft(Boolean(anchor.baseController));
    updateChangeController();
  }
  clipNote.value = note;
  updateClipRange();
  clipNote.focus();
}

function telemetryClip() {
  const matchId = location.pathname.match(/\/matches\/([a-f0-9]{12})\/$/)?.[1] ?? null;
  const eventData = ([tick, label, kind, team, details]) => (
    { tick, time_s: frames[tick]?.t ?? null, label, kind, team, details: details ?? null }
  );
  const previousKick = events.findLast(([tick, , , , details]) => tick < clipStart && details?.origin);
  const clip = {
    format: "roboturk.telemetry_clip.v1",
    source: {
      match_id: matchId,
      seed: sourceHeader.seed ?? null,
      sample_period_s: sourceHeader.dt ?? null,
      team_strategies: match.team_strategies ?? match.session?.strategies ?? null,
      ...(match.controller_versions && { controller_versions: match.controller_versions }),
      ...(match.replay_moment && { replay_moment: match.replay_moment }),
      ...(match.active_timeline && { branch: match.decision_timeline.branch, trial: match.decision_timeline.build }),
    },
    range: {
      start_tick: clipStart,
      end_tick: clipEnd,
      start_s: frames[clipStart].t,
      end_s: frames[clipEnd].t,
    },
    note: clipNote.value.trim(),
    robot_keys: keys,
    position_fields: { ball: ["x_m", "y_m"], robot: ["x_m", "y_m", "heading_rad"] },
    command_fields: ["forward_m_s", "left_m_s", "turn_rad_s", "dribbler", "kick_m_s"],
    samples: frames.slice(clipStart, clipEnd + 1).map((frame, offset) => {
      const tick = clipStart + offset;
      return { tick, position: positions[tick], state: { ...frame, limits: limitsByFrame[tick] ?? null } };
    }),
    preceding_kick: previousKick ? eventData(previousKick) : null,
    events: events.filter(([tick]) => clipStart <= tick && tick <= clipEnd).map(eventData),
  };
  if (clipReview && clipStart <= clipReview.tick && clipReview.tick <= clipEnd) {
    clip.review = clipReview;
  }
  return clip;
}

function decisionRequest(clip) {
  const team = byId("change-team").value;
  const base = changeController.value;
  const draft = changeDraft.value;
  return {
    format: "roboturk.decision_change_request.v1",
    title: byId("change-title").value.trim(),
    team,
    observation: byId("change-observed").value.trim(),
    intent: clip.note,
    acceptance: byId("change-acceptance").value.trim(),
    ...(!draft && base && base !== mainController(team)?.id && { controller_base: base }),
    ...(draft && { target_draft: draft }),
    draft_id: draftId,
    ...(useCoachExample && { example: "relay-outlet" }),
    evidence: clip,
  };
}

function selectCoachingDraft(preferNew = false) {
  const drafts = (match.alternate_trials ?? [])
    .filter(trial => trial.team === byId("change-team").value && trial.draft_state === "editing"
      && trial.variant && trial.coaching_frames)
    .sort((a, b) => (b.draft_created_at ?? "").localeCompare(a.draft_created_at ?? ""));
  changeDraft.replaceChildren(new Option("New draft", ""),
    ...drafts.map(draft => new Option(draft.title, draft.variant)));
  byId("change-draft-field").hidden = !drafts.length || changeCreate.hidden;
  changeDraft.value = !preferNew && !changeCreate.hidden
    ? (drafts.find(draft => draft.variant === match.trial_variant) ?? drafts[0])?.variant ?? ""
    : "";
}

function controllerDate(value) {
  return value ? new Date(value).toLocaleString([], { dateStyle: "medium", timeStyle: "short" }) : "Unrecorded";
}

function controllerDates(release) {
  return `Created ${controllerDate(release.created_at)} · Updated ${controllerDate(release.updated_at)}`;
}

function controllerName(release) {
  if (!release) return "Controller unrecorded";
  return release.version ? `${release.name} · v${release.version}` : release.name;
}

function mainController(team) {
  const release = match.controller_versions?.teams?.[team] ?? match.legacy_controllers?.[team];
  const saved = branchControllers.find(item => item.id === release?.id);
  return saved ? { ...release, ...saved } : release;
}

function selectControllerForTeam(picker, team, requested) {
  const current = mainController(team);
  const choices = branchControllers.map(release => ({
    id: release.id,
    label: `${controllerName(release)}${release.id === current?.id ? " · Current" : ""}`,
  }));
  const available = id => branchControllers.some(release => release.id === id);
  if (picker === changeController && !available(current?.id)) {
    choices.push({ id: "", label: current ? `${controllerName(current)} · Current` : "Current match build" });
  }
  const base = available(requested) ? requested : available(current?.id) ? current.id : "";
  picker.setOptions(choices, base);
}

function appendControllerReport(box, release) {
  const report = release.report ?? release;
  function line(tag, text) {
    const node = document.createElement(tag);
    node.textContent = text;
    box.append(node);
    return node;
  }
  line("h3", controllerName(release));
  line("p", controllerDates(release)).className = "label";
  if (report.title) line("p", report.title);
  if (release.commit) line("p", `Build ${release.commit.slice(0, 12)}`).className = "label";
  const parent = branchControllers.find(item => item.id === (release.parent_id ?? release.parent));
  const parentLink = controllerParentLink(parent);
  if (parentLink) box.append(parentLink);
  appendControllerWiring(box, release.definition);
  if (!report.coaching_notes?.length) {
    if (report.trigger) line("h4", report.trigger);
    if (report.description) line("p", report.description);
  }
  for (const [heading, items] of [["Change summary", report.changes],
    ["Observed", report.coaching_notes?.length ? [] : report.observations], ["Dependencies", report.depends_on]]) {
    if (!items?.length) continue;
    line("h4", heading);
    const list = line("ul", "");
    for (const item of items) {
      const bullet = document.createElement("li");
      bullet.textContent = item.description ?? item;
      list.append(bullet);
    }
  }
  appendCoachingNotes(box, report.coaching_notes);
  if (report.comparison?.branch) {
    const { main, branch } = report.comparison;
    const stats = branch.teams[release.team];
    line("h4", "Webots replay result");
    line("p", `${main ? `Main ${main.score.join("–")} · ` : ""}Draft ${branch.score.join("–")} · ${teams[release.team].label} completed ${stats.completed}/${stats.passes} passes and took ${stats.shots} shots.`);
  }
  const links = line("div", "");
  links.className = "controller-tools";
  for (const [label, url] of [["Original moment", report.source_url], ["Tested replay", report.replay_url]]) {
    if (!url) continue;
    const link = document.createElement("a");
    link.href = url;
    link.className = "setup-link";
    link.textContent = label;
    links.append(link);
  }
}

function appendControllerWiring(box, definition) {
  if (!definition) return;
  if (definition.modules) {
    const { pass_evaluator: evaluator, pass_release: selector } = definition.modules;
    const pins = document.createElement("p");
    pins.className = "label";
    pins.textContent = `Pass evaluator ${evaluator} · Release selector ${selector}`;
    box.append(pins);
    return;
  }
  if (!definition.connections?.length) return;
  const heading = document.createElement("h4");
  heading.textContent = "Module connections";
  const list = document.createElement("ul");
  const slots = { pass_evaluator: "Receiver evaluation", pass_release: "Release selection" };
  for (const { caller, slot, module, revision } of definition.connections) {
    const item = document.createElement("li");
    item.textContent = `${caller === "pass-handoff" ? "Pass handoff" : caller} · ${slots[slot] ?? slot} → ${module} · Revision ${revision}`;
    list.append(item);
  }
  box.append(heading, list);
}

function controllerParentLink(parent) {
  if (!parent) return null;
  const link = document.createElement("a");
  const url = new URL(location.href);
  for (const parameter of ["coach", "team", "base", "workspace"]) url.searchParams.delete(parameter);
  url.searchParams.set("controller", parent.id);
  url.searchParams.set("frame", frameIndex);
  link.href = url;
  link.textContent = `Parent · ${controllerName(parent)}`;
  return link;
}

function appendCoachingNotes(box, notes) {
  if (!notes?.length) return;
  const heading = document.createElement("h4");
  heading.textContent = "Coaching history";
  box.append(heading);
  for (const note of notes) {
    const entry = document.createElement("details");
    entry.className = "coaching-note";
    const headline = document.createElement("summary");
    headline.textContent = note.title;
    const moment = document.createElement("a");
    moment.href = note.source_url;
    moment.textContent = Number.isFinite(note.time_s) ? replayTime(note.time_s, 2) : `Frame ${note.tick}`;
    const date = document.createElement("p");
    date.className = "label";
    date.textContent = controllerDate(note.created_at);
    date.append(" · ", moment);
    entry.append(headline, date);
    for (const [label, value] of [["Observed", note.observation], ["Requested", note.intent],
      ["Test", note.acceptance], note.changes?.length ? ["Implemented", note.changes.join(" · ")]
        : ["Status", "Implementation notes pending"]]) {
      if (!value) continue;
      const text = document.createElement("p");
      text.textContent = `${label} · ${value}`;
      entry.append(text);
    }
    box.append(entry);
  }
}

function showControllerHistory(box, release) {
  box.replaceChildren();
  if (release) appendControllerReport(box, release);
}

function showControllerReport() {
  const release = branchControllers.find(item => item.id === trialController.value);
  showControllerHistory(byId("controller-report"), release);
}

function showMainHistory() {
  const releases = Object.keys(teams).map(mainController);
  const [blue, yellow] = releases.map(controllerName);
  const history = byId("main-controller-history");
  const headings = blue === yellow && releases[0]?.id === releases[1]?.id
    ? [["Both teams", releases[0]]] : [["Blue", releases[0]], ["Yellow", releases[1]]];
  for (const [team, release] of headings) {
    const heading = document.createElement("strong");
    const body = document.createElement("div");
    heading.textContent = team;
    history.append(heading, body);
    if (release) showControllerHistory(body, release);
    else body.textContent = "Controller history unavailable for this recording.";
  }
}

function showBranchComparison() {
  const comparison = match.branch_comparison;
  if (!comparison) return;
  const { main, branch } = comparison;
  const score = (result) => result ? result.score.join("–") : "pending";
  byId("comparison-summary").textContent = `Compare match stats · Main ${score(main)} / Branch ${score(branch)}`;
  const table = byId("comparison-stats");
  const pass = (stats) => stats ? `${stats.completed}/${stats.passes}` : "—";
  const rows = [["Team", "Goals · Main / Branch", "Passes · Main / Branch", "Shots · Main / Branch"]];
  for (const [color, { label }] of Object.entries(teams)) {
    const original = main?.teams[color], alternative = branch.teams[color];
    rows.push([label, `${original?.goals ?? "—"} / ${alternative.goals}`,
      `${pass(original)} / ${pass(alternative)}`, `${original?.shots ?? "—"} / ${alternative.shots}`]);
  }
  rows.forEach((cells, index) => {
    const row = table.insertRow();
    cells.forEach((value, column) => {
      const cell = document.createElement(index === 0 || column === 0 ? "th" : "td");
      if (cell.tagName === "TH") cell.scope = index === 0 ? "col" : "row";
      cell.textContent = value;
      row.append(cell);
    });
  });
  byId("comparison-context").textContent = `After ${replayTime(match.decision_timeline.fork_time, 2)}. Passes are completed/attempted. The branch uses reconstructed state and local restarts.`;
  byId("branch-comparison").hidden = false;
}

function showPassComparison() {
  const timeline = match.decision_timeline;
  const study = timeline?.pass_comparison;
  if (!study) return;
  const panel = byId("pass-comparison");
  const table = panel.querySelector("table");
  if (study.cases) {
    panel.querySelector("summary").textContent = "Compare pre-kick losses";
    const nav = byId("pass-cases");
    for (const [index, entry] of study.cases.entries()) {
      const anchor = document.createElement("a");
      const url = new URL(entry.path, location.origin);
      url.search = new URLSearchParams({ timeline: "branch", trial: entry.trial, frame: 0 });
      anchor.href = url;
      anchor.textContent = `Case ${index + 1} · ${entry.seed}`;
      if (entry.seed === study.seed) anchor.setAttribute("aria-current", "page");
      nav.append(anchor);
    }
    nav.hidden = false;
  }
  const header = table.insertRow();
  const headings = ["Version", "First choice", "Pass released", "Observed outcome"];
  if (study.cases) headings.push("At baseline loss");
  for (const heading of headings) {
    const cell = document.createElement("th");
    cell.scope = "col";
    cell.textContent = heading;
    header.append(cell);
  }
  for (const trial of study.runs) {
    const row = table.insertRow();
    const link = (tick, text) => {
      const anchor = document.createElement("a");
      const url = new URL(location.pathname, location.href);
      url.search = new URLSearchParams({ timeline: "branch", trial: trial.variant,
        frame: timeline.fork_tick + tick, robot: trial.actor });
      anchor.href = url;
      anchor.textContent = text;
      return anchor;
    };
    row.insertCell().append(link(trial.decision_tick, trial.label));
    row.insertCell().textContent = trial.evaluation?.receiver ?? "—";
    const release = row.insertCell();
    if (trial.kick_tick !== null) release.append(link(trial.kick_tick, `${trial.actor} → ${trial.receiver}`));
    else release.textContent = "—";
    const outcome = row.insertCell();
    const outcomeLabel = Number.isFinite(trial.outcome_s)
      ? `${trial.outcome} · ${replayTime(trial.outcome_s, 2)}` : trial.outcome;
    if (trial.outcome_tick !== null) outcome.append(link(trial.outcome_tick, outcomeLabel));
    else outcome.textContent = trial.outcome;
    if (study.cases) {
      row.insertCell().append(link(
        study.original_loss_tick, trial.control_at_original_loss ?? "Loose ball",
      ));
    }
  }
  panel.querySelector("p").textContent = study.cases
    ? `v1.1.0 lost possession at ${replayTime(study.original_loss_s, 2)}. Every trial starts from the same recorded state against the same Yellow controller.`
    : `${study.seconds} s from ${replayTime(timeline.fork_time, 2)} · Same starting state and ${teams[study.opponent].label} controller in every trial.`;
  panel.hidden = false;
  const onTrial = match.active_timeline === "branch";
  panel.open = onTrial && !study.cases;
  if (study.fresh) showFreshPassStarts(study.fresh);
  const watched = onTrial && study.runs.find(trial => trial.variant === match.trial_variant);
  if (!watched) return;
  const steps = openingPassSteps(watched, timeline.fork_tick, frames, keys, events, robotName);
  if (!steps.length) return;
  const sequence = byId("pass-sequence");
  sequence.querySelector("summary").textContent = `Opening pass · ${watched.label}`;
  const list = sequence.querySelector("ol");
  for (const step of steps) {
    const item = document.createElement("li");
    const button = document.createElement("button");
    button.type = "button";
    const time = document.createElement("time");
    time.textContent = replayTime(frames[step.tick].t, 2);
    const caption = document.createElement("span");
    caption.textContent = `${step.kind} · ${step.label}`;
    button.append(time, caption);
    button.addEventListener("click", () => review.focusPassStep(step));
    item.append(button);
    list.append(item);
  }
  sequence.hidden = false;
}

function showFreshPassStarts(study) {
  const detail = byId("fresh-pass-starts");
  const table = detail.querySelector("table");
  const header = table.createTHead().insertRow();
  for (const label of ["Blue controller", "Completed", "Intercepted", "Lost before kick", "Median release"]) {
    const cell = document.createElement("th");
    cell.scope = "col";
    cell.textContent = label;
    header.append(cell);
  }
  const body = table.createTBody();
  for (const result of study.totals) {
    const row = body.insertRow();
    const release = result.median_release_s === null ? "—" : `${result.median_release_s.toFixed(2)} s`;
    for (const value of [result.label, `${result.completed}/${result.attempts}`, result.interceptions,
      result.pre_release_losses, release]) {
      row.insertCell().textContent = value;
    }
  }
  detail.querySelector("p").textContent = `${study.starts} Webots starts per controller. Release time is measured from the opening possession.`;
  detail.hidden = false;
}

async function startControllerTrial() {
  pause();
  tryController.disabled = true;
  const status = byId("controller-status");
  status.textContent = "Preparing the rest of the match in Webots…";
  try {
    const response = await fetch("timeline", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ action: "try-controller", controller: trialController.value, remainder: true,
        team: byId("trial-team").value, tick: Math.min(frameIndex, match.decision_timeline?.parent_last ?? frameIndex) }),
    });
    const result = await response.json();
    if (!response.ok) throw new Error(result.error);
    timelineControls.open(result.fork_tick, new URL(result.source, location.origin).searchParams.get("trial"));
  } catch (error) {
    status.textContent = error.message || "Could not start the controller trial.";
    tryController.disabled = false;
  }
}

function updateChangeController() {
  const appending = Boolean(changeDraft.value);
  byId("change-controller-fields").hidden = changeCreate.hidden || appending;
  changeCreate.textContent = appending ? "Add to draft" : "Create draft";
  const current = mainController(byId("change-team").value);
  const chosen = branchControllers.find(release => release.id === changeController.value)
    ?? current;
  const dates = byId("change-controller-dates");
  dates.hidden = !chosen;
  if (chosen) dates.textContent = controllerDates(chosen);
  const example = match.coach_example;
  coachExample.hidden = appending || !(example && clipReview?.tick === example.tick &&
    byId("change-team").value === example.team && chosen?.id === example.parent);
  if (coachExample.hidden) useCoachExample = false;
}

function downloadClip() {
  if (clipDownload.disabled) return;
  const clip = telemetryClip();
  const value = requestingChange ? decisionRequest(clip) : clip;
  const url = URL.createObjectURL(new Blob([JSON.stringify(value, null, 2)], { type: "application/json" }));
  const link = document.createElement("a");
  link.href = url;
  const source = clip.source.match_id ?? clip.source.seed ?? "match";
  link.download = requestingChange ? `hoca-change-${source}-${clip.review.tick}.json`
    : `hoca-${source}-${clipStart}-${clipEnd}.json`;
  document.body.append(link);
  link.click();
  link.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
  clipStatus.textContent = requestingChange ? "Downloaded the change request with its replay evidence."
    : `Exported ${clip.samples.length} samples as JSON.`;
}

async function createDecisionBranch() {
  if (changeCreate.disabled) return;
  const request = decisionRequest(telemetryClip());
  branchPending = true;
  changeCreate.disabled = true;
  clipStatus.textContent = "Preparing the candidate workspace…";
  let message;
  try {
    const response = await fetch("/decision-changes?draft=1", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(request),
    });
    const payload = await response.json();
    if (response.ok) {
      const trial = new URL(payload.source, location.origin).searchParams.get("trial");
      timelineControls.keepWatchingMain(frameIndex, trial);
      return;
    }
    message = payload.error;
  } catch {
    message = "Could not reach the local candidate workspace service. You can still download the request.";
  } finally {
    branchPending = false;
    updateClipRange();
    if (message) clipStatus.textContent = message;
  }
}

function showCoachingDraft() {
  const timeline = match.decision_timeline;
  if (!match.active_timeline || !timeline?.draft_state) return;
  const draft = byId("coach-draft");
  const details = match.draft_details ?? {};
  const editable = timeline.draft_state === "editing";
  const color = teams[timeline.team].label;
  const parent = branchControllers.find(release => release.id === timeline.controller.parent_id);
  byId("draft-title").textContent = editable ? `${color} coaching draft`
    : timeline.draft_state === "saved" ? `Saved ${controllerName(timeline.saved_release)}` : "Draft discarded";
  byId("draft-moment").textContent = replayTime(timeline.fork_time, 2);
  const parentInfo = byId("draft-parent");
  parentInfo.replaceChildren();
  const parentLink = controllerParentLink(parent);
  if (parentLink) parentInfo.append(parentLink);
  if (editable && details.version) parentInfo.append(parent ? ` → v${details.version}`
    : `Next release · ${controllerName(details)}`);
  const report = timeline.saved_release?.report ?? details;
  appendControllerWiring(byId("draft-wiring"), timeline.saved_release?.definition ?? details.definition);
  const summary = report.changes?.length ? report.changes
    : report.files?.length ? [`Modified ${report.files.length} runtime ${report.files.length === 1 ? "file" : "files"}.`] : [];
  byId("draft-summary-heading").hidden = !summary.length;
  for (const [listId, entries] of [["draft-summary", summary], ["draft-file-list", report.files]]) {
    const list = byId(listId);
    list.hidden = !entries?.length;
    for (const text of entries ?? []) {
      const bullet = document.createElement("li");
      bullet.textContent = text;
      list.append(bullet);
    }
  }
  byId("draft-files").hidden = !report.files?.length;
  appendCoachingNotes(byId("draft-notes"), report.coaching_notes);
  for (const id of ["draft-replay", "draft-discard", "draft-copy"]) byId(id).hidden = !editable;
  byId("draft-replay").disabled = timeline.status === "running";
  byId("draft-discard").disabled = timeline.status === "running";
  byId("draft-publish").hidden = !editable || !details.can_save;
  byId("draft-change-title").value = details.title ?? "";
  if (editable) {
    let feedback = "";
    if (timeline.verified_draft && !details.wiring_tested) feedback = "Wiring changed. Replay the draft before saving.";
    else if (!details.files?.length && !details.definition_changed) {
      feedback = "Apply the coaching change in the draft workspace, then replay it.";
    }
    byId("draft-feedback").textContent = details.error ?? feedback;
  }
  draft.hidden = false;
}

function choose(robot) {
  selected = robot;
  render();
  if (!playing) rememberPosition();
}

function rosterMotion(robot) {
  const display = document.createElement("div");
  display.className = "robot-motion";
  display.setAttribute("role", "img");
  const readings = document.createElement("span");
  readings.className = "motion-readings";
  readings.setAttribute("aria-hidden", "true");
  const travel = document.createElement("span");
  const turn = document.createElement("span");
  travel.className = "motion-travel";
  turn.className = "motion-turn";
  readings.append(travel, turn);
  const dial = document.createElement("canvas");
  const size = 48;
  const pixels = window.devicePixelRatio || 1;
  dial.width = dial.height = Math.round(128 * pixels);
  dial.setAttribute("aria-hidden", "true");
  const plot = dial.getContext("2d");
  plot.setTransform(dial.width / size, 0, 0, dial.height / size, 0, 0);
  plot.lineCap = "round";
  plot.lineJoin = "round";
  display.append(dial, readings);

  let lastFrame;
  return {
    display,
    show(frame) {
      if (lastFrame === frame) return;
      lastFrame = frame;
      const pose = positions[frameIndex];
      const yaw = pose[4 + 3 * robot];
      const measured = frame.allocation?.[robot]?.measured_velocity;
      const hasMeasurement = measured?.length === 3 && measured.every(Number.isFinite);
      const velocity = hasMeasurement ? measured : estimateRobotVelocity(frame, pose, robot);
      const [vx, vy, omega] = velocity ?? [0, 0, 0];
      const speed = Math.hypot(vx, vy);
      const direction = Math.abs(omega) < .05 ? "" : omega > 0 ? "counterclockwise" : "clockwise";
      travel.textContent = `${velocity ? speed.toFixed(2) : "—"} m/s`;
      turn.textContent = `${velocity ? Math.abs(omega).toFixed(1) : "—"} rad/s`;
      const summary = velocity
        ? `${hasMeasurement ? "Measured" : "Estimated"} travel ${travel.textContent}, turn ${turn.textContent}${direction ? ` ${direction}` : ""}.`
        : "Velocity unavailable at this frame.";
      const heading = Number.isFinite(yaw) ? ` Heading ${Math.round(yaw * 180 / Math.PI)}° from field right.` : "";
      display.setAttribute("aria-label", `${robotName(robot)}. ${summary}${heading}`);
      display.title = velocity ? `${summary}\nField velocity (${vx.toFixed(2)}, ${vy.toFixed(2)}) m/s.` : summary;

      const teamLimits = limits?.[keys[robot][0]];
      const maxSpeed = teamLimits?.max_speed || 3;
      const maxTurn = teamLimits?.max_omega || 8;
      plot.clearRect(0, 0, size, size);
      drawRosterDial(plot, yaw, vx, vy, omega, maxSpeed, maxTurn);
    },
  };
}

function estimateRobotVelocity(frame, pose, robot) {
  const previous = frames[frameIndex - 1];
  const before = positions[frameIndex - 1];
  // A restart or fork can reposition robots without motion between those poses.
  if (!previous || !before || frame.restart !== previous.restart || frame.sign !== previous.sign
    || frame.stage !== previous.stage || frame.score.some((score, team) => score !== previous.score[team])) return null;
  const dt = frame.t - previous.t;
  if (!(dt > 0) || dt > 1.5 * sourceHeader.dt) return null;
  const offset = 2 + 3 * robot;
  const dx = pose[offset] - before[offset];
  const dy = pose[offset + 1] - before[offset + 1];
  const da = pose[offset + 2] - before[offset + 2];
  if (![dx, dy, da].every(Number.isFinite)) return null;
  return [dx / dt, dy / dt, Math.atan2(Math.sin(da), Math.cos(da)) / dt];
}

function motionArrow(plot, x, y, angle, length, tip) {
  const dx = Math.cos(angle), dy = Math.sin(angle);
  const endX = x + dx * length, endY = y + dy * length;
  const baseX = endX - dx * tip, baseY = endY - dy * tip;
  plot.moveTo(x, y);
  plot.lineTo(endX, endY);
  plot.moveTo(baseX - dy * tip * .65, baseY + dx * tip * .65);
  plot.lineTo(endX, endY);
  plot.lineTo(baseX + dy * tip * .65, baseY - dx * tip * .65);
}

function drawRosterDial(plot, yaw, vx, vy, omega, maxSpeed, maxTurn) {
  const center = 24;
  const rim = 20;
  const heading = -yaw;
  const headingX = center + rim * Math.cos(heading);
  const headingY = center + rim * Math.sin(heading);
  plot.lineWidth = 1;
  plot.strokeStyle = "#526575";
  plot.beginPath();
  plot.arc(center, center, rim, 0, 2 * Math.PI);
  plot.moveTo(13, center);
  plot.lineTo(35, center);
  plot.moveTo(center, 13);
  plot.lineTo(center, 35);
  plot.stroke();

  if (Number.isFinite(yaw)) {
    plot.lineWidth = 1.25;
    plot.strokeStyle = "#f0f5fa";
    plot.setLineDash([.1, 2.6]);
    plot.beginPath();
    plot.moveTo(center, center);
    plot.lineTo(headingX, headingY);
    plot.stroke();
    plot.setLineDash([]);
    plot.beginPath();
    motionArrow(plot, headingX, headingY, heading, 0, 3.8);
    plot.stroke();
  }

  const speed = Math.hypot(vx, vy);
  if (speed >= .005) {
    // Give low-speed motion room on the dial. The readout shows the exact speed.
    const travelLength = 14 * Math.sqrt(Math.min(1, speed / maxSpeed));
    plot.lineWidth = 2.1;
    plot.strokeStyle = "#a6e0bf";
    plot.beginPath();
    motionArrow(plot, center, center, Math.atan2(-vy, vx), travelLength, Math.min(travelLength * .6, 4));
    plot.stroke();
  }

  if (Number.isFinite(yaw) && Math.abs(omega) >= .05) {
    const sign = -Math.sign(omega); // Field +Y points up on the screen.
    const sweep = Math.max(.22, 1.65 * Math.PI * Math.min(1, Math.abs(omega) / maxTurn));
    const end = heading + sign * sweep;
    plot.lineWidth = 1.65;
    plot.strokeStyle = "#e7b5fb";
    plot.beginPath();
    plot.arc(center, center, rim, heading, end, sign < 0);
    motionArrow(plot, center + rim * Math.cos(end), center + rim * Math.sin(end),
      end + sign * Math.PI / 2, 0, 2.2);
    plot.stroke();
  }
}

function makeRosterColumn(team, robot) {
  const column = document.createElement("article");
  column.className = "roster-player";
  const element = document.createElement("button");
  element.type = "button";
  element.className = "roster-select";
  const id = document.createElement("span");
  id.className = "roster-id";
  id.textContent = robotName(robot);
  const motion = rosterMotion(robot);
  const role = document.createElement("strong");
  role.className = "roster-role";
  const task = document.createElement("p");
  task.className = "roster-task";
  const detail = document.createElement("p");
  detail.className = "roster-detail";
  element.append(id, role);
  column.append(element, task, detail, motion.display);
  element.addEventListener("click", () => {
    if (overlayEnabled.has(robot)) overlayEnabled.delete(robot);
    else overlayEnabled.add(robot);
    choose(robot);
  });
  teamPlans[team].roster.append(column);
  return { column, element, role, task, detail, motion };
}

function filterButton(parent, label, name, callback) {
  const button = document.createElement("button");
  button.type = "button";
  button.textContent = label;
  button.title = name;
  button.setAttribute("aria-label", name);
  button.addEventListener("click", callback);
  parent.append(button);
  return button;
}

function initializeTeams() {
  const groups = {};
  for (const [team, { label }] of Object.entries(teams)) {
    const group = document.createElement("div");
    group.className = `filter-group ${team}`;
    groups[team] = group;
    const plan = byId(`${team}-plan`);
    plan.append(byId("team-plan-template").content.cloneNode(true));
    plan.querySelector(".lineup-team").textContent = label;
    plan.querySelector(".gauge-info summary").setAttribute("aria-label", `${label} motion gauge legend`);
    const scroll = plan.querySelector(".roster-scroll");
    const roster = plan.querySelector(".roster");
    const overlay = plan.querySelector(".team-overlay");
    scroll.id = `${team}-lineup`;
    scroll.setAttribute("aria-label", `${label} robot lineup`);
    overlay.setAttribute("aria-label", `Toggle ${label} overlays`);
    overlay.title = `Toggle ${label} overlays`;
    teamPlans[team] = {
      mode: plan.querySelector('[data-plan="mode"]'),
      play: plan.querySelector('[data-plan="play"]'),
      step: plan.querySelector('[data-plan="step"]'),
      reason: plan.querySelector(".plan-reason"),
      side: plan.querySelector(".goal-side"),
      plan, roster, overlay,
    };
    for (const toggle of plan.querySelectorAll("[data-lineup-option]")) {
      const option = toggle.dataset.lineupOption;
      const attribute = `data-${option}`;
      const preference = `hoca.lineup.${team}.${option}`;
      const setVisibility = (enabled) => {
        plan.toggleAttribute(attribute, enabled);
        toggle.setAttribute("aria-pressed", String(enabled));
      };
      toggle.setAttribute("aria-label", `${label} ${option}`);
      toggle.setAttribute("aria-controls", scroll.id);
      try {
        setVisibility(sessionStorage.getItem(preference) === "true");
      } catch {
        // The controls also work when browser storage is disabled.
      }
      toggle.addEventListener("click", () => {
        const enabled = !plan.hasAttribute(attribute);
        setVisibility(enabled);
        try {
          sessionStorage.setItem(preference, String(enabled));
        } catch {
          // Keep the current view if the preference cannot be stored.
        }
        render();
      });
    }
    overlay.addEventListener("click", () => {
      const roster = keys.flatMap(([color], robot) => color === team ? [robot] : []);
      const all = roster.every((robot) => overlayEnabled.has(robot));
      roster.forEach((robot) => {
        if (all) overlayEnabled.delete(robot);
        else overlayEnabled.add(robot);
      });
      render();
    });
    byId("field-filters").append(group);
    teamButtons[team] = filterButton(group, label, `Show ${label} team`, () => {
      exitSoloForFilter();
      teamEnabled[team] = !teamVisible(team);
      if (teamEnabled[team] && !keys.some(([color], robot) => color === team && robotEnabled[robot])) {
        keys.forEach(([color], robot) => { if (color === team) robotEnabled[robot] = true; });
      }
      render();
    });
  }
  keys.forEach(([team], robot) => {
    robotEnabled.push(true);
    lineup.push(makeRosterColumn(team, robot));
    filterButtons.push(filterButton(groups[team], robotName(robot), `Show ${robotName(robot)}`, () => {
      exitSoloForFilter();
      if (!teamEnabled[team]) {
        keys.forEach(([color], index) => { if (color === team) robotEnabled[index] = false; });
        teamEnabled[team] = true;
      }
      robotEnabled[robot] = !robotEnabled[robot];
      render();
    }));
  });
  for (const { roster } of Object.values(teamPlans)) {
    roster.style.setProperty("--players", roster.childElementCount);
  }
}

function isVisible(robot) {
  if (solo) return robot === selected;
  return teamEnabled[keys[robot][0]] && robotEnabled[robot];
}

function teamVisible(team) {
  return keys.some(([color], robot) => color === team && isVisible(robot));
}

function exitSoloForFilter() {
  if (!solo) return;
  robotEnabled.forEach((_, robot) => { robotEnabled[robot] = robot === selected; });
  teamEnabled.blue = teamEnabled.yellow = true;
  solo = false;
}

function updateFilters() {
  for (const [team, button] of Object.entries(teamButtons)) {
    button.setAttribute("aria-pressed", String(teamVisible(team)));
  }
  filterButtons.forEach((button, robot) => button.setAttribute("aria-pressed", String(isVisible(robot))));
  byId("solo").setAttribute("aria-pressed", String(solo));
  byId("solo").disabled = !frames.length;
  byId("show-all").disabled = !frames.length || keys.every((_, robot) => isVisible(robot));
}

function robotTask(frame, robot) {
  const audit = frame.allocation?.[robot];
  const role = frame.roles[robot];
  if (audit && !audit.command && frame.mode && frame.mode !== "running") return "Hold for the referee";
  if (audit?.spin_turn && audit.command?.[4] > 0) {
    const action = audit.pass_to != null ? `pass to ${robotName(audit.pass_to)}` : "shot at goal";
    return `${audit.spin_turn.reverse ? "Reverse spin" : "Spin"} ${action}.`;
  }
  if (audit?.pass_to != null) {
    return `${audit.kick_elevation > 0 ? "Chip" : "Pass"} to ${robotName(audit.pass_to)}.`;
  }
  if (audit?.kick_elevation > 0) return "Chip to the receiver.";
  if (audit?.command?.[4] > 0 && audit.task === "Line up a shot") return "Shoot at goal.";
  return audit?.task || roleActions[role] || "—";
}

function updateLineup(frame) {
  const highlighted = mind.isOpen() ? [] : review.highlightedRobots();
  for (const [index, team] of Object.keys(teams).entries()) {
    const { mode, play, step, reason, side, overlay } = teamPlans[team];
    const roster = keys.flatMap(([color], robot) => color === team ? [robot] : []);
    const enabled = roster.filter((robot) => overlayEnabled.has(robot)).length;
    overlay.disabled = !roster.length;
    overlay.setAttribute("aria-pressed", enabled === 0 ? "false" : enabled === roster.length ? "true" : "mixed");
    const entry = frame.plays?.[index];
    const phase = frame.phases?.[index];
    const values = { mode: teamMode(phase), play: entry?.play, step: entry?.step };
    for (const label of [mode, play, step]) {
      const value = values[label.dataset.plan] || "—";
      if (label.textContent !== value) label.textContent = value;
    }
    const description = entry?.reason || "";
    if (reason.textContent !== description) reason.textContent = description;
    reason.title = description;
    step.title = step.textContent;
    const goal = ((frame.sign ?? 1) > 0) === (team === "blue") ? "left" : "right";
    side.textContent = `Defends ${goal} goal`;
    play.title = [entry?.strategy, entry?.passing === "Preset default" ? null : entry?.passing].filter(Boolean).join(" · ");
  }
  lineup.forEach(({ column, element, role, task, detail, motion }, robot) => {
    const raw = frame.roles[robot];
    const current = roleName(raw) || "—";
    const behavior = robotTask(frame, robot);
    const audit = frame.allocation?.[robot];
    const explanation = explain(frame, raw, audit, keys[robot][0]);
    const description = audit?.decision || roleTasks[raw] || explanation;
    if (teamPlans[keys[robot][0]].plan.hasAttribute("data-gauges")) motion.show(frame);
    if (role.textContent !== current) role.textContent = current;
    if (task.textContent !== behavior) task.textContent = behavior;
    if (detail.textContent !== description) detail.textContent = description;
    element.title = `${robotName(robot)} | ${current}`;
    task.title = behavior;
    detail.title = description === explanation ? explanation : `${description}
${explanation}`;
    column.style.setProperty("--role-color", roleColors[raw] ?? "var(--text)");
    column.toggleAttribute("data-linked", highlighted.includes(robot));
    element.setAttribute("aria-label", `${robotName(robot)}, ${current}. ${behavior}. Toggle overlay`);
    element.setAttribute("aria-pressed", String(overlayEnabled.has(robot)));
    if (selected === robot) element.setAttribute("aria-current", "true");
    else element.removeAttribute("aria-current");
  });
}

function explain(frame, role, audit, team) {
  const phase = frame.phases?.[team === "blue" ? 0 : 1];
  if (audit?.basis === "keeper" || role === "Keeper") return "Robot 0 is the designated goalkeeper.";
  if (audit?.basis === "receiver" || role === "Receiver") return "The pass targets this robot, so the controller reserves it.";
  if (role === "Interceptor") return "The defending team has reassigned this robot to the pass.";
  if (role === "Spin outlet") return "The carrier has selected this robot for the spin pass.";
  if (role === "Pass outlet") return "The carrier is preparing a pass and waiting for this receiver.";
  if (audit?.basis === "carrier" || role === "Carrier") return "This robot has confirmed possession.";
  if (audit?.basis === "contain" || role === "Contain") return "Both robots gripped the ball, so this player drops goal-side.";
  if (audit?.basis === "roster_cost" || audit?.basis === "role_priority") {
    const switchNote = audit.switch_cost > 0 && audit.allocator_previous
      ? ` Switching from ${roleName(audit.allocator_previous)} added ${audit.switch_cost.toFixed(2)} to the cost.` : "";
    const assignment = audit.basis === "role_priority"
      ? "Roles fill in order by travel and switch cost."
      : "The lineup minimizes travel and role changes.";
    return `${assignment} ${phaseReasons[phase] || ""}${switchNote}`;
  }
  if (role === "kickoff" || role === "Kickoff") return "The referee awarded a kickoff. This robot has a restart assignment.";
  if (role === "Kickoff receiver") return "The team controller chose this robot for the kickoff pass.";
  if (role === "Kickoff support") return "The team keeps its support players in formation until the ball is in play.";
  if (role === "hold" || role === "Stand clear" || frame.mode && frame.mode !== "running") return "The referee limits movement during this stoppage or restart.";
  if (role === "Pass" || role === "Receive") return "The free-kick controller chose the passer and a receiving outlet.";
  return "Recorded lineup assignment.";
}

function initialLimitValues(values) {
  if (Array.isArray(values)) {
    // Older live recordings carried only translation and rotation.
    const [max_speed, max_omega] = values;
    return { blue: { max_speed, max_omega }, yellow: { max_speed, max_omega } };
  }
  return values;
}

function changeLimit(name, value) {
  const feedback = byId("limit-feedback");
  feedback.hidden = true;
  pendingLimits.set(name, value);
  limitWrites = limitWrites.then(async () => {
    try {
      const response = await fetch("limits", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ [name]: value }),
      });
      if (!response.ok) throw new Error((await response.json()).error);
    } catch (error) {
      if (pendingLimits.get(name) === value) pendingLimits.delete(name);
      feedback.textContent = error.message || "Could not save the limit.";
      feedback.hidden = false;
      lastSliderValues = null;
      updateLimitControls();
    }
  });
}

function updateLimitControls() {
  limits = limitsByFrame[frameIndex] || initialLimits;
  const editable = Boolean(limits && frames.length && match.edit_limits && following
    && !finished && !matchFailed && !feedError);
  if (limits === lastSliderValues && editable === slidersEditable) return;
  lastSliderValues = limits;
  slidersEditable = editable;
  byId("motion-limit-section").hidden = !limits;
  for (const [name, value] of pendingLimits) {
    if (limits?.blue[name] === value) pendingLimits.delete(name);
  }
  motionControls.show(limits, editable, editable ? pendingLimits : undefined);
}

function updateControllerLabels(frame) {
  const candidate = match.active_timeline && frameIndex >= match.decision_timeline.fork_tick
    && frame?.stage !== "Branch point" ? match.decision_timeline.controller_versions : null;
  const versions = candidate ?? match.controller_versions;
  for (const team of Object.keys(teams)) {
    const label = byId(`${team}-controller`);
    const release = versions?.teams?.[team] ?? match.legacy_controllers?.[team];
    const commit = versions?.build?.commit.slice(0, 8);
    const editing = candidate && match.decision_timeline.draft_state === "editing" && match.decision_timeline.team === team;
    const version = editing ? "Draft" : release?.version && versions ? `v${release.version}`
      : commit ?? "Unversioned";
    const identity = editing ? branchControllers.find(item => item.id === match.decision_timeline.controller.parent_id)
      : branchControllers.find(item => item.id === release?.id);
    const detail = release ? `${(identity ?? release).name} · ${version}` : "Controller unrecorded";
    label.textContent = detail;
    label.title = commit && commit !== version ? `${detail} · Build ${commit}` : detail;
  }
}

function render() {
  updateFeed();
  updateFilters();
  updateLimitControls();
  const frame = frames[frameIndex];
  updateControllerLabels(frame);
  byId("field-view").toggleAttribute("data-active", forecastEnabled || solo || !byId("show-all").disabled);
  playButton.disabled = !frame || (livePage && following && !finished);
  rateMenu.setDisabled(playButton.disabled);
  scrub.disabled = !frame;
  clipToggle.disabled = !frame;
  forecastToggle.hidden = !match.forecast;
  forecastToggle.setAttribute("aria-pressed", String(forecastEnabled));
  forecastSummary.hidden = !forecastEnabled;
  previousButton.disabled = nextButton.disabled = !frame;
  if (!frame) {
    review.update(frameIndex, false, sourceHeader);
    mind.update(frameIndex, selected);
    drawField();
    return;
  }
  byId("blue-score").textContent = frame.score[0];
  byId("yellow-score").textContent = frame.score[1];
  byId("clock").textContent = frame.left === null ? "—" : clockText(frame.left);
  byId("period").textContent = frame.stage || "Practice";
  byId("referee").textContent = refereeState(frame);
  byId("referee").title = commandName(frame.command);
  byId("replay-time").textContent = `${replayTime(frame.t)} / ${replayTime(frames.at(-1).t)}`;
  scrub.max = frames.length - 1;
  scrub.value = frameIndex;
  scrub.setAttribute("aria-valuetext", `${replayTime(frame.t)} elapsed`);
  review.update(frameIndex, !livePage || (!following || finished) && !matchFailed, sourceHeader);
  const pass = review.passAt(frameIndex);
  const ball = ballReadout(frame, keys, pass, robotName);
  byId("owner").textContent = ball.label;
  mind.update(frameIndex, selected, pass, ball);
  requestChangeButton.disabled = false;
  byId("branch-current").disabled = false;
  if (openCoaching && (!livePage || requestedFrame === null)) {
    openCoaching = false;
    review.requestChange(replayQuery.get("team"), replayQuery.get("base"));
  }
  updateLineup(frame);
  drawField();
}

function scale() {
  return Math.min(canvasWidth / layout.length, canvasHeight / layout.width);
}

function project(x, y) {
  const k = scale();
  return [canvasWidth / 2 + x * k, canvasHeight / 2 - y * k];
}

function traceCircle(x, y, radius, fill, stroke, width = 1) {
  ctx.beginPath();
  ctx.arc(x, y, radius, 0, Math.PI * 2);
  if (fill) { ctx.fillStyle = fill; ctx.fill(); }
  if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = width; ctx.stroke(); }
}

function strokePath(points, color, width, dash = []) {
  if (points.length < 2) return;
  ctx.beginPath();
  ctx.moveTo(...points[0]);
  for (const point of points.slice(1)) ctx.lineTo(...point);
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.setLineDash(dash);
  ctx.stroke();
  ctx.setLineDash([]);
}

function latestKick() {
  let action;
  let result;
  for (const event of events) {
    const [tick, , kind, , details] = event;
    if (!details || tick > frameIndex) continue;
    if (kind === "kick_trace") {
      if (action && action[0] === details.kick_tick && action[4].actor === details.actor) result = details;
    } else if (details.origin) {
      action = event;
      result = undefined;
    }
  }
  if (!action) return null;
  const [tick, , kind, team, details] = action;
  return { launch: { ...details, tick, kind, team }, result };
}

function updateKickReadout(kick) {
  let text = "";
  if (kick) {
    const { launch, result } = kick;
    const turn = launch.spin_turn;
    const action = launch.elevation > 0 ? "chip" : launch.kind;
    const spin = turn ? `${turn.reverse ? "reverse " : ""}spin ` : "";
    const receiver = launch.receiver == null ? "" : ` to ${robotName(launch.receiver)}`;
    const label = passLabel(launch.kind, launch, robotName) ?? `${robotName(launch.actor)} ${spin}${action}${receiver}`;
    text = `${label} · ${launch.speed.toFixed(1)} m/s launch`;
    if (turn) text += ` · ${turn.degrees.toFixed(0)}° ${turn.direction} rotation`;
    if (launch.elevation > 0) text += ` · ${Math.round(launch.elevation * 180 / Math.PI)}° loft`;
    if (result?.outcome === "goal mouth" || result?.outcome === "wide") {
      text += ` · ${result.speed.toFixed(2)} m/s at goal line · ${Math.abs(result.point[1]).toFixed(2)} m from center · ${result.point[2].toFixed(2)} m high`;
      if (result.outcome === "wide") text += " · wide";
    } else if (result && launch.elevation > 0) {
      text += ` · ${result.peak_z.toFixed(2)} m peak`;
    }
    if (result?.outcome === "deflected") text += " · deflection detected";
  }
  const readout = byId("kick-readout");
  if (readout.textContent !== text) {
    readout.textContent = text;
    readout.title = text;
  }
}

function drawKickTrail(launch, result, color) {
  const track = [launch.origin];
  for (let i = launch.tick + 1; i <= frameIndex; i += 1) {
    track.push([positions[i][0], positions[i][1], frames[i].ball_z ?? 0]);
  }
  if (result) track.push(result.point);
  const path = track.map(([x, y]) => project(x, y));
  if (launch.elevation > 0) {
    strokePath(path, "#101b1aaa", 2, [2, 4]);
    strokePath(track.map(([x, y, z]) => {
      const [px, py] = project(x, y);
      return [px, py - Math.max(0, z - 0.022) * scale() * 0.65];
    }), color, 2.1, [2, 4]);
  } else {
    strokePath(path, "#14201b", 4);
    strokePath(path, color, 2);
  }
  traceCircle(...path[0], 3, null, color, 1.4);
}

function drawOverlays(frame, points, kick) {
  for (const robot of overlayEnabled) {
    const audit = frame.allocation?.[robot];
    if (!isVisible(robot) || !audit?.target || !audit.command
      || ["hold", "Stand clear"].includes(frame.roles[robot])) continue;
    const offset = 2 + 3 * robot;
    const origin = project(points[offset], points[offset + 1]);
    const target = project(...audit.target);
    if (Math.hypot(target[0] - origin[0], target[1] - origin[1]) <= 12) continue;
    const color = teams[keys[robot][0]].pale;
    strokePath([origin, target], `${color}a0`, 1.3, [5, 5]);
    traceCircle(...target, 4, null, color, 1.4);
  }
  if (!kick || !overlayEnabled.has(kick.launch.actor) || !isVisible(kick.launch.actor)) return;
  const { launch, result } = kick;
  const color = teams[launch.team].pale;
  const showTrail = result ? frameIndex === result.tick : frame.t - frames[launch.tick].t <= kickFlightLimit;
  if (showTrail) drawKickTrail(launch, result, color);
  if (result?.outcome === "goal mouth" && frame.t - frames[result.tick].t <= kickResultWindow) {
    const [x, y] = project(...result.point);
    traceCircle(x, y, 6, "#13241d", color, 1.8);
    traceCircle(x, y, 2.2, color);
    ctx.font = "700 11px system-ui";
    ctx.textAlign = result.point[0] > 0 ? "right" : "left";
    ctx.textBaseline = "bottom";
    const dx = result.point[0] > 0 ? -10 : 10;
    ctx.lineWidth = 3;
    ctx.strokeStyle = "#13241d";
    ctx.strokeText(`${result.speed.toFixed(2)} m/s`, x + dx, y - 7);
    ctx.fillStyle = color;
    ctx.fillText(`${result.speed.toFixed(2)} m/s`, x + dx, y - 7);
  }
}

function drawForecast() {
  if (!forecastEnabled) return;
  const row = match.forecast.states[frameIndex];
  const name = robotName(selected);
  if (!isVisible(selected) || !row) {
    forecastError.textContent = !isVisible(selected) ? `Show ${name} to see its path.`
      : "Choose a frame with a full second of open play ahead.";
    return;
  }
  const offset = 2 + selected * 3;
  const [vx, vy, kx, ky, kvx, kvy] = row.slice(selected * 6, (selected + 1) * 6);
  const horizon = match.forecast.horizon;
  const sample = horizon / match.dt;
  const whole = Math.floor(sample + 1e-9);
  const actual = positions.slice(frameIndex, frameIndex + whole + 1)
    .map((points) => points.slice(offset, offset + 2));
  if (sample - whole > 1e-9) {
    const next = positions[frameIndex + whole + 1];
    actual.push(actual.at(-1).map((value, axis) =>
      value + (sample - whole) * (next[offset + axis] - value)));
  }
  const [x, y] = actual[0];
  const current = [[x, y], [x + horizon * vx, y + horizon * vy]];
  let modelPath = [[kx, ky], [kx + horizon * kvx, ky + horizon * kvy]];
  const teamRow = teamPaths?.[forecastViewpoint.value]?.[frameIndex];
  if (teamRow) {
    modelPath = [[x, y]];
    const width = teamRow.length / keys.length;
    const start = selected * width;
    for (let i = start; i < start + width; i += 2) modelPath.push([teamRow[i], teamRow[i + 1]]);
  }
  const style = getComputedStyle(forecastSummary);
  for (const [kind, path, dash] of [
    ["actual", actual, []], ["current", current, [8, 4]], ["model", modelPath, [2, 4]],
  ]) {
    const color = style.getPropertyValue(`--forecast-${kind}`).trim();
    const points = path.map(([px, py]) => project(px, py));
    strokePath(points, color, 2.1, dash);
    traceCircle(...points.at(-1), 4, "#16382e", color, 1.6);
  }
  const error = (path) => Math.hypot(...path.at(-1).map((v, axis) => v - actual.at(-1)[axis]));
  const viewpoint = forecastViewpoint.value;
  const relationship = teamRow ? (keys[selected][0] === viewpoint ? " teammate" : " opponent") : "";
  forecastError.textContent = `${name}${relationship} at +${horizon} s · Current ${error(current).toFixed(2)} m · ${forecastLabel} ${error(modelPath).toFixed(2)} m`;
}

function drawField() {
  const frame = frames[frameIndex];
  const kick = frame ? latestKick() : null;
  updateKickReadout(kick);
  if (!canvasWidth || !canvasHeight) return;
  const k = scale();
  const points = positions[frameIndex];
  const highlighted = mind.isOpen() ? [] : review.highlightedRobots();
  const label = highlighted.length ? `${pitchLabel} Linked event highlights ${highlighted.map(robotName).join(" and ")}.` : pitchLabel;
  if (canvas.getAttribute("aria-label") !== label) canvas.setAttribute("aria-label", label);
  ctx.fillStyle = "#16382e";
  ctx.fillRect(0, 0, canvasWidth, canvasHeight);
  const [left, top] = project(-4.5, 3);
  const [right, bottom] = project(4.5, -3);
  const gradient = ctx.createLinearGradient(0, top, 0, bottom);
  gradient.addColorStop(0, "#245041");
  gradient.addColorStop(1, "#214b3e");
  ctx.fillStyle = gradient;
  ctx.fillRect(left, top, right - left, bottom - top);
  for (let band = 1; band < 9; band += 2) {
    ctx.fillStyle = "#ffffff08";
    ctx.fillRect(left + band * k, top, k, bottom - top);
  }
  ctx.strokeStyle = "#bad6cbaa";
  ctx.lineWidth = 1.25;
  ctx.strokeRect(left, top, right - left, bottom - top);
  const [cx, cy] = project(0, 0);
  ctx.beginPath();
  ctx.moveTo(cx, top);
  ctx.lineTo(cx, bottom);
  ctx.stroke();
  traceCircle(cx, cy, .5 * k, null, "#bad6cbaa");
  traceCircle(cx, cy, 2, "#bad6cb");
  for (const sign of [-1, 1]) {
    const [x, y] = project(sign < 0 ? -4.5 : 3.5, 1);
    ctx.strokeStyle = "#bad6cbaa";
    ctx.strokeRect(x, y, k, 2 * k);
    const goalTeam = sign === -(frame?.sign ?? 1) ? "blue" : "yellow";
    const [gx, gy] = project(sign * 4.5, .5);
    ctx.strokeStyle = teams[goalTeam].solid;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(gx, gy);
    ctx.lineTo(gx + sign * .21 * k, gy);
    ctx.lineTo(gx + sign * .21 * k, gy + k);
    ctx.lineTo(gx, gy + k);
    ctx.stroke();
  }
  if (!frame) return;
  drawOverlays(frame, points, kick);
  drawForecast();
  const pass = mind.isOpen() && review.passAt(frameIndex);
  const split = teammateTakeover(frame, pass, keys) && keys[pass.actor][0] === keys[selected]?.[0];
  keys.forEach(([team], robot) => {
    const linked = highlighted.includes(robot);
    if (!linked && !isVisible(robot) && !(mind.isOpen() && robot === selected)) return;
    const offset = 2 + 3 * robot;
    const [x, y] = project(points[offset], points[offset + 1]);
    const yaw = points[offset + 2];
    const style = teams[team];
    const radius = Math.max(7, Math.min(13, .15 * k));
    if (split && (robot === frame.owner || robot === pass.receiver)) {
      ctx.save();
      if (robot === pass.receiver) ctx.setLineDash([3, 3]);
      traceCircle(x, y, radius + 9, null, "#ffcb95", 1.8);
      ctx.restore();
    }
    if (linked) {
      traceCircle(x, y, radius + 8, null, `${style.pale}69`, 1.5);
      traceCircle(x, y, radius + 4.5, null, style.pale, 2.5);
    } else if (!highlighted.length && robot === selected) {
      traceCircle(x, y, radius + 4, null, style.pale, 2);
    }
    traceCircle(x, y, radius, style.solid, style.ink, 1);
    const dx = Math.cos(yaw), dy = -Math.sin(yaw);
    ctx.strokeStyle = "#f6faff";
    ctx.lineWidth = 2.3;
    ctx.beginPath();
    ctx.moveTo(x + dx * (radius - 4), y + dy * (radius - 4));
    ctx.lineTo(x + dx * (radius + 2), y + dy * (radius + 2));
    ctx.stroke();
    ctx.fillStyle = style.ink;
    ctx.font = `700 ${Math.max(8, Math.round(.81 * radius))}px system-ui`;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(robotName(robot), x - dx * 1.5, y - dy * 1.5);
  });
  const [bx, by] = project(points[0], points[1]);
  const lift = Math.max(0, (frame.ball_z ?? 0) - .022);
  if (lift > .02) traceCircle(bx, by, 3, "#0e1f22aa");
  traceCircle(bx, by - lift * k * .65, Math.max(3.4, .058 * k), "#ffa95f", "#492a15", 1);
}

function resizeCanvas() {
  const rect = canvas.getBoundingClientRect();
  canvasWidth = rect.width;
  canvasHeight = rect.height;
  const pixelRatio = window.devicePixelRatio || 1;
  canvas.width = Math.round(canvasWidth * pixelRatio);
  canvas.height = Math.round(canvasHeight * pixelRatio);
  ctx.setTransform(pixelRatio, 0, 0, pixelRatio, 0, 0);
  drawField();
}

canvas.addEventListener("click", (event) => {
  if (!frames.length) return;
  const rect = canvas.getBoundingClientRect();
  let closest = null;
  let closestDistance = 20;
  keys.forEach((_, index) => {
    if (!isVisible(index)) return;
    const offset = 2 + 3 * index;
    const [x, y] = project(positions[frameIndex][offset], positions[frameIndex][offset + 1]);
    const distance = Math.hypot(event.clientX - rect.left - x, event.clientY - rect.top - y);
    if (distance < closestDistance) { closestDistance = distance; closest = index; }
  });
  if (closest !== null) choose(closest);
});

function pause() {
  playing = false;
  window.cancelAnimationFrame(animationFrame);
  playButton.textContent = "Play";
}

function playbackTime(now) {
  return playbackStart + (now - animationStart) * playbackRate / 1000;
}

function animate(now) {
  if (!playing) return;
  const replayPosition = playbackTime(now);
  let next = frameIndex;
  while (next + 1 < frames.length && frames[next + 1].t <= replayPosition) next += 1;
  if (next !== frameIndex) goTo(next);
  if (next >= frames.length - 1) pause();
  else animationFrame = window.requestAnimationFrame(animate);
}

playButton.addEventListener("click", () => {
  if (!frames.length) return;
  if (playing) { pause(); rememberPosition(); return; }
  if (frameIndex >= frames.length - 1) {
    const start = match.active_timeline ? match.decision_timeline.fork_tick : 0;
    goTo(start < frames.length - 1 ? start : 0);
  }
  review.collapse();
  playing = true;
  playbackStart = frames[frameIndex].t;
  animationStart = performance.now();
  playButton.textContent = "Pause";
  render();
  animationFrame = window.requestAnimationFrame(animate);
});

const playbackRates = Array.from({ length: 8 }, (_, index) => {
  const id = (index + 1) / 4;
  return { id, label: `${id}×` };
});
const requestedRate = Number(replayQuery.get("rate") ?? match.intro?.rate);
if (playbackRates.some(({ id }) => id === requestedRate)) playbackRate = requestedRate;
const rateMenu = createChoiceMenu(byId("playback-rate"), (rate) => {
  if (playing) {
    const now = performance.now();
    playbackStart = playbackTime(now);
    animationStart = now;
  }
  playbackRate = rate;
});
rateMenu.setOptions(playbackRates, playbackRate);

const openMenus = ".toolbar-menu[open], #field-info[open], .gauge-info[open], #motion-settings[open]";
document.addEventListener("click", (event) => {
  for (const menu of document.querySelectorAll(openMenus)) {
    if (!menu.contains(event.target)) menu.open = false;
  }
});
document.addEventListener("keydown", (event) => {
  if (event.key !== "Escape") return;
  const menu = event.target.closest(openMenus);
  if (!menu) return;
  menu.open = false;
  menu.querySelector("summary").focus();
});

scrub.addEventListener("input", () => seek(Number(scrub.value)));
forecastToggle.addEventListener("click", () => {
  forecastEnabled = !forecastEnabled;
  render();
});
forecastViewpoint.addEventListener("change", drawField);
clipToggle.addEventListener("click", () => {
  if (!requestingChange && !clipPanel.hidden) {
    clipPanel.hidden = true;
    clipToggle.setAttribute("aria-expanded", "false");
    return;
  }
  if (requestingChange) {
    clipStart = clipEnd = clipReview = null;
    clipNote.value = "";
  }
  showClipForm(false);
  updateClipRange();
  byId("clip-mark-start").focus();
});
byId("clip-mark-start").addEventListener("click", () => {
  clipStart = frameIndex;
  updateClipRange();
});
byId("clip-mark-end").addEventListener("click", () => {
  clipEnd = frameIndex;
  updateClipRange();
});
clipDownload.addEventListener("click", downloadClip);
changeCreate.addEventListener("click", createDecisionBranch);
coachExample.addEventListener("click", () => {
  byId("change-title").value = "Recycle B1's pass through B3";
  byId("change-observed").value = "B1 passed toward B4. Y1 won possession while B3 was available behind the ball.";
  byId("change-acceptance").value = "Check the backpass to B3 and compare post-fork passes, shots, and goals.";
  clipNote.value = relayIntent;
  useCoachExample = true;
  updateClipRange();
});
clipNote.addEventListener("input", () => { if (clipNote.value.trim() !== relayIntent) useCoachExample = false; });
byId("change-team").addEventListener("change", event => {
  selectControllerForTeam(changeController, event.target.value);
  selectCoachingDraft();
  updateChangeController();
});
changeDraft.addEventListener("change", updateChangeController);
byId("controller-toggle").hidden = !branchControllers.length;
byId("branch-toggle").hidden = !match.decision_timeline;
if (match.setup_url || match.controller_versions || match.legacy_controllers) {
  byId("watch-controls").hidden = false;
  showMainHistory();
}
showBranchComparison();
showPassComparison();
showCoachingDraft();
if (match.decision_timeline && replayQuery.get("workspace") === "branches") showCoachingSection("branch-tools");

function showControllerPanel(requested) {
  if (requested || trialController.value === undefined) {
    const timeline = match.decision_timeline;
    const team = timeline?.team;
    if (team) byId("trial-team").value = team;
    selectControllerForTeam(trialController, byId("trial-team").value, requested);
    showControllerReport();
  }
  tryController.disabled = !frames.length;
  showCoachingSection("controller-panel");
}
const requestedController = replayQuery.get("controller");
if (branchControllers.some(release => release.id === requestedController)) {
  showControllerPanel(requestedController);
  byId("release-history").open = true;
}
coachToggle.addEventListener("click", () => {
  if (!coachingWorkspace.hidden) {
    coachingTrigger = coachToggle;
    closeCoaching();
    return;
  }
  const active = coachingSections.find(button => button.getAttribute("aria-pressed") === "true");
  showCoachingSection(active.getAttribute("aria-controls"), coachToggle);
  active.focus();
});
byId("close-coaching").addEventListener("click", closeCoaching);
for (const button of coachingSections) {
  button.addEventListener("click", () => {
    const section = button.getAttribute("aria-controls");
    if (section === "controller-panel") showControllerPanel();
    else showCoachingSection(section);
  });
}
byId("trial-team").addEventListener("change", event => {
  selectControllerForTeam(trialController, event.target.value);
  showControllerReport();
});
tryController.addEventListener("click", startControllerTrial);
function requestChange(team, base) {
  if (match.active_timeline) timelineControls.requestFromMain(team, base);
  else review.requestChange(team, base);
}
requestChangeButton.addEventListener("click", () => requestChange());
byId("branch-current").addEventListener("click", () => requestChange(byId("trial-team").value, trialController.value));
for (const field of [byId("change-title"), clipNote]) field.addEventListener("input", updateClipRange);
previousButton.addEventListener("click", () => review.jump(-1));
nextButton.addEventListener("click", () => review.jump(1));
liveButton.addEventListener("click", () => {
  pause();
  review.collapse();
  following = true;
  requestedFrame = null;
  goTo(frames.length - 1);
});
byId("solo").addEventListener("click", () => { solo = !solo; render(); });
byId("show-all").addEventListener("click", () => {
  solo = false;
  teamEnabled.blue = teamEnabled.yellow = true;
  robotEnabled.fill(true);
  render();
});
function updateFeed() {
  if (!livePage) return;
  let [state, label] = ["waiting", "Waiting for Webots"];
  if (matchFailed) [state, label] = ["offline", "Match failed to run"];
  else if (finished) [state, label] = ["replay", "Match finished"];
  else if (feedError) [state, label] = ["offline", "Reconnecting"];
  else if (frames.length) [state, label] = following ? ["live", "Live · Webots"] : ["review", "Reviewing live match"];
  byId("feed-state").dataset.state = state;
  byId("feed-label").textContent = label;
  forecastReplay.hidden = !finished || matchFailed;
  liveButton.hidden = !frames.length || (finished && frameIndex === frames.length - 1);
  liveButton.disabled = following && !finished;
  liveButton.textContent = finished ? "Jump to end" : following ? "Following live" : "Go live";
}

async function poll(offset = 0) {
  try {
    const stream = new URL(match.telemetry_url ?? "telemetry", location.href);
    stream.searchParams.set("offset", offset);
    const response = await fetch(stream);
    if (!response.ok) throw new Error("Telemetry request failed");
    const continuation = response.headers.get("X-Hoca-Continuation");
    const handoff = response.headers.has("X-Hoca-Handoff");
    if (continuation) {
      if (following) { location.assign(continuation); return; }
      finished = true;
    }
    matchFailed = response.headers.has("X-Match-Failed");
    const batch = await response.text();
    for (const line of batch.trimEnd().split("\n")) {
      if (!line) continue;
      const item = JSON.parse(line);
      if (item.header) {
        if (match.telemetry_url) continue;
        sourceHeader = item.header;
        keys.push(...item.header.keys);
        initialLimits = initialLimitValues(item.header.limits);
        if (ownTeam) {
          const ownRobot = keys.findIndex(([team, number]) => team === ownTeam && number === 1);
          if (ownRobot >= 0) selected = ownRobot;
        }
        const requestedRobot = keys.findIndex((_, robot) => robotName(robot) === replayQuery.get("robot"));
        if (requestedRobot >= 0) selected = requestedRobot;
        initializeTeams();
      } else if (item.done) {
        if (!handoff) finished = true;
      } else {
        const branch = match.telemetry_url && match.decision_timeline;
        if (branch) {
          item.frame.stage = item.frame.t >= branch.preview_seconds ? "Continued match" : "Branch trial";
          item.frame.t = Math.round((branch.fork_time + item.frame.t) * 1e6) / 1e6;
          for (const event of item.events) {
            event[0] += branch.fork_tick;
            for (const field of ["tick", "kick_tick"]) {
              if (Number.isInteger(event[4]?.[field])) event[4][field] += branch.fork_tick;
            }
          }
        }
        addLimitSample(item.frame);
        frames.push(item.frame);
        positions.push(item.position);
        events.push(...item.events);
      }
    }
    offset = Number(response.headers.get("X-Telemetry-Offset"));
    feedError = false;
    if (following && frames.length) frameIndex = frames.length - 1;
    if (requestedFrame !== null && frames.length) {
      frameIndex = Math.min(requestedFrame, frames.length - 1);
      if (frameIndex === requestedFrame || finished) requestedFrame = null;
    }
    if (batch || !frames.length) render();
    else {
      updateFeed();
      updateLimitControls();
    }
  } catch {
    feedError = true;
    updateFeed();
    updateLimitControls();
  }
  if (!finished && !matchFailed) setTimeout(() => poll(offset), 125);
}

if (match.session) {
  const badge = byId("session-badge");
  badge.hidden = false;
  if (ownTeam) {
    badge.classList.add(ownTeam);
    badge.textContent = `Game · Your team is ${teams[ownTeam].label}`;
  } else if (match.session.mode === "game") {
    badge.textContent = "Game";
  } else {
    badge.textContent = "Practice";
  }
}
if (match.setup_url) {
  const library = byId("library-link");
  library.hidden = false;
  library.addEventListener("click", async event => {
    if (event.metaKey || event.ctrlKey || event.shiftKey || event.altKey) return;
    event.preventDefault();
    await flushReview();
    location.assign(library.href);
  });
  const link = byId("setup-link");
  link.href = match.setup_url;
  link.hidden = false;
}
if (match.controller_versions || match.decision_timeline) {
  const { build, teams: releases = {} } = match.controller_versions ?? {};
  const rows = Object.entries(teams).map(([color, { label }]) => {
    const { name, version } = releases[color] ?? {};
    return name && [label, `${name} · v${version}`];
  }).filter(Boolean);
  if (match.recording) {
    const stamp = new Date(match.recording.created_at).toLocaleString();
    rows.unshift(["Played", match.recording.estimated ? `${stamp} (estimated)` : stamp]);
  }
  if (build) {
    const checkout = build.working_copy_sha256 ? ` · local ${build.working_copy_sha256.slice(0, 8)}` : "";
    rows.push(["Build", `${build.number} · ${build.commit.slice(0, 8)}${checkout}`]);
  }
  if (match.decision_timeline) {
    const { build: trial, worktree, controller } = match.decision_timeline;
    byId("version-heading").textContent = "Parent and candidate builds";
    if (trial) rows.push(["Trial", trial.commit.slice(0, 8)]);
    if (controller) {
      rows.push(["Controller created", controllerDate(controller.created_at)]);
      rows.push(["Last updated", controllerDate(controller.updated_at)]);
    }
    const copy = byId("copy-candidate");
    copy.hidden = false;
    copy.title = worktree;
    copy.addEventListener("click", async () => {
      try {
        await navigator.clipboard.writeText(worktree);
        copy.textContent = "Workspace copied";
      } catch {
        copy.textContent = "Workspace path in tooltip";
      }
    });
  }
  for (const [label, value] of rows) {
    const row = document.createElement("div");
    const term = document.createElement("dt");
    term.textContent = label;
    const detail = document.createElement("dd");
    detail.textContent = value;
    row.append(term, detail);
    byId("recorded-version-list").append(row);
  }
  byId("recorded-versions").hidden = false;
}
if (!livePage || match.telemetry_url) {
  initialLimits = initialLimitValues(match.limits);
  initializeTeams();
  frames.forEach(addLimitSample);
}
if (livePage) poll();
new ResizeObserver(resizeCanvas).observe(canvas);
render();
