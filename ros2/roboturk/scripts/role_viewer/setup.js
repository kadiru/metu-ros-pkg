"use strict";

const byId = (id) => document.getElementById(id);
const catalog = JSON.parse(byId("match-data").textContent);
const form = byId("setup-form");
const start = byId("start-match");
const teams = ["blue", "yellow"];
const { releases, installed, moments } = catalog.controller_catalog;
const practiceLimits = { ...catalog.limit_defaults };
const motionControls = createLimitControls(byId("motion-limits"), catalog.limit_ranges, (key, value) => {
  practiceLimits[key] = value;
});

for (const team of teams) {
  const controller = byId(`${team}-controller`);
  for (const id of catalog.controller_order ?? installed) {
    const { name, version } = releases[id];
    controller.add(new Option(`${name} · v${version}`, id));
  }
  controller.value = installed[0];
  const strategy = byId(`${team}-strategy`);
  for (const [key, [name]] of Object.entries(catalog.strategies)) {
    strategy.add(new Option(name, key));
  }
  const passing = byId(`${team}-passing`);
  for (const preference of [-1, 0, 1]) {
    passing.add(new Option(catalog.passing[preference], preference));
  }
  passing.value = "0";
  const describe = () => {
    byId(`${team}-controller-preview`).textContent = releases[controller.value].description;
    byId(`${team}-preview`).textContent = catalog.strategies[strategy.value][1];
  };
  controller.addEventListener("change", describe);
  strategy.addEventListener("change", describe);
  describe();
}

function replayLink(id) {
  const link = document.createElement("a");
  link.href = `/controller-replays/${encodeURIComponent(id)}/`;
  link.textContent = `Replay ${moments[id].name}`;
  return link;
}

for (const id of catalog.controller_order ?? installed) {
  const release = releases[id];
  const article = document.createElement("article");
  const name = document.createElement("h3");
  name.textContent = `${release.name} · v${release.version}`;
  const trigger = document.createElement("p");
  trigger.textContent = [release.title, release.trigger].filter(Boolean).join(" · ");
  const changes = document.createElement("ul");
  for (const { description } of release.changes) {
    const item = document.createElement("li");
    item.textContent = description;
    changes.append(item);
  }
  const source = document.createElement("a");
  source.href = `https://github.com/kadiru/metu-ros-pkg/commit/${release.introduced_by}`;
  source.textContent = "Introducing commit";
  article.append(name, trigger, changes, source, ...release.moments.map(replayLink));
  byId("controller-history").append(article);
}
for (const [id, moment] of Object.entries(moments)) {
  const article = document.createElement("article");
  const description = document.createElement("p");
  description.textContent = moment.description;
  article.append(replayLink(id), description);
  byId("controller-moments").append(article);
}

function updateMode() {
  const practice = form.elements.mode.value === "practice";
  byId("practice-options").hidden = !practice;
  byId("game-options").hidden = practice;
  const limits = practice ? practiceLimits : catalog.limit_defaults;
  motionControls.show({ blue: limits, yellow: limits }, practice);
  start.textContent = practice ? "Start practice" : "Start game";
}

form.elements.mode.forEach((radio) => radio.addEventListener("change", updateMode));
const periods = form.elements.periods;
const halfSeconds = form.elements.half_seconds;
periods.value = catalog.timing.periods;
const preset = [...halfSeconds.options].find(option => Number(option.value) === catalog.timing.half_seconds);
if (preset) halfSeconds.value = preset.value;
const updateDuration = () => {
  byId("match-duration").textContent = `5v5 · ${periods.value} × ${halfSeconds.selectedOptions[0].text}`;
};
periods.addEventListener("change", updateDuration);
halfSeconds.addEventListener("change", updateDuration);
updateDuration();

form.addEventListener("submit", async (event) => {
  event.preventDefault();
  start.disabled = true;
  byId("setup-error").textContent = "";
  byId("active-match").hidden = true;
  const mode = form.elements.mode.value;
  const request = mode === "game"
    ? { mode, team: form.elements.team.value }
    : {
      mode,
      controller_versions: Object.fromEntries(teams.map(team => [team, byId(`${team}-controller`).value])),
      strategies: Object.fromEntries(teams.map((team) => [team, {
        strategy: byId(`${team}-strategy`).value,
        pass_preference: Number(byId(`${team}-passing`).value),
      }])),
      limits: practiceLimits,
    };
  request.periods = Number(periods.value);
  request.half_seconds = Number(halfSeconds.value);
  try {
    const response = await fetch("/matches", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(request),
    });
    const result = await response.json();
    if (response.ok) {
      window.location.assign(result.url);
      return;
    }
    if (response.status === 409) {
      const active = byId("active-match");
      active.href = result.url;
      active.hidden = false;
    }
    byId("setup-error").textContent = result.error;
  } catch {
    byId("setup-error").textContent = "The local viewer could not start the match.";
  }
  start.disabled = false;
});

let recordings = [];
const search = byId("match-search");
const listing = byId("match-list");
const statusLine = byId("library-status");
const playedAt = new Intl.DateTimeFormat("en-US", {
  year: "numeric", month: "short", day: "numeric", hour: "numeric", minute: "2-digit",
  second: "2-digit", timeZoneName: "short",
});

function part(tag, text, className = "") {
  const node = document.createElement(tag);
  node.textContent = text;
  node.className = className;
  return node;
}

function elapsed(seconds) {
  const ticks = Math.round(seconds * 100);
  return `${Math.floor(ticks / 6000)}:${((ticks % 6000) / 100).toFixed(2).padStart(5, "0")}`;
}

function showRecordings() {
  const query = search.value.trim().toLowerCase().split(/\s+/);
  listing.replaceChildren();
  for (const game of recordings) {
    const row = document.createElement("article");
    const played = new Date(game.created_at);
    const stamp = part("time", playedAt.format(played));
    stamp.dateTime = game.created_at;
    const mode = game.mode === "practice" ? "Practice" : "Game";
    const date = part("div", "", "recording-date");
    date.append(stamp, part("span", `${mode} · ${game.periods} × ${game.half_seconds} s · ${game.id}`));
    if (game.estimated) date.append(part("small", "Estimated from original setup"));
    const matchup = part("div", "", "recording-teams");
    for (const [index, color] of teams.entries()) {
      const { name, version } = game.teams[color];
      const team = part("div", "", color);
      team.append(part("b", color === "blue" ? "Blue" : "Yellow"),
        part("span", `${name} v${version}`), part("strong", game.score[index]));
      matchup.append(team);
    }
    const actions = part("div", "", "replay-links");
    const url = `/matches/${game.id}/`;
    if (game.review) {
      const { frame, robot, seconds } = game.review;
      const resume = part("a", `Resume ${elapsed(seconds)} · ${robot}`, "setup-link");
      resume.href = `${url}?frame=${frame}&robot=${encodeURIComponent(robot)}`;
      actions.append(resume);
    }
    const replay = part("a", game.review ? "From start" : "Replay from start", "setup-link");
    replay.href = url + "?frame=0";
    actions.append(replay);
    row.append(date, matchup, actions);
    const dateKey = [played.getFullYear(), played.getMonth() + 1, played.getDate()]
      .map(value => String(value).padStart(2, "0")).join("-");
    const haystack = [row.textContent, dateKey, ...teams.map(t => game.teams[t].id)]
      .join(" ").toLowerCase();
    if (query.every(word => haystack.includes(word))) listing.append(row);
  }
  statusLine.textContent = !recordings.length ? "Finished matches will appear here after the final whistle."
    : !listing.children.length ? "No matches found." : "Newest first · Pause or select an event to save your place.";
}

async function changeView() {
  const saved = location.hash === "#recordings";
  const title = saved ? "Saved matches" : "Match setup";
  document.title = "Hoca · " + title;
  byId("setup-title").textContent = title;
  byId("switch-view").href = saved ? "#setup" : "#recordings";
  byId("switch-view").textContent = saved ? "New match" : "Saved matches";
  form.hidden = byId("motion-limits").hidden = document.querySelector(".version-history").hidden = saved;
  byId("recordings").hidden = !saved;
  if (!saved) return;
  search.disabled = true;
  listing.replaceChildren();
  statusLine.textContent = "Loading saved matches…";
  try {
    const response = await fetch("/matches");
    if (!response.ok) throw new Error();
    recordings = (await response.json()).matches;
    showRecordings();
    search.disabled = !recordings.length;
  } catch {
    statusLine.textContent = "Could not load saved matches. Refresh to try again.";
  }
}

search.addEventListener("input", showRecordings);
window.addEventListener("hashchange", changeView);
window.addEventListener("pageshow", event => { if (event.persisted) changeView(); });
updateMode();
changeView();
byId("setup-offline").hidden = true;
byId("setup-app").hidden = false;
