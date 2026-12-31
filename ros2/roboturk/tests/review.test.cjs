const assert = require("node:assert/strict");
const { readFileSync } = require("node:fs");
const { join } = require("node:path");
const { test } = require("node:test");
const { runInNewContext } = require("node:vm");

const review = {};
runInNewContext(readFileSync(join(__dirname, "../scripts/role_viewer/review.js"), "utf8"), review);
runInNewContext(readFileSync(join(__dirname, "../scripts/role_viewer/mind.js"), "utf8"), review);
const keys = [["blue", 2], ["blue", 3], ["blue", 4], ["yellow", 1]];
const robot = n => keys[n][0].charAt(0).toUpperCase() + keys[n][1];
const role = name => name;
const launch = [0, "B4 passes to B3", "pass", "blue",
  { origin: [1, 0], actor: 2, receiver: 1, elevation: 0 }];
const frame = (owner, receiving) => ({
  owner, roles: ["Right wing", receiving ? "Receiver" : "Left wing", "Anchor", "Cover"],
});

test("a different teammate takes over before the old Receiver assignment ends", () => {
  const frames = [frame(2, false), frame(2, true)];
  const events = [launch];
  const index = review.createReviewIndex(frames, keys, events, robot, role);
  index.update();
  assert.equal(index.markers.some(m => m.action === "Takeover"), false);
  frames.push(frame(0, true), frame(0, true), frame(0, false));
  events.push([2, "B2 evaluator picks B3", "pass_choice", "blue", { actor: 0, receiver: 1 }]);
  index.update();
  const changes = index.markers.filter(m => m.kind === "possession" && m.tick > 0);
  assert.equal(changes.length, 1);
  assert.equal(changes[0].tick, 2);
  assert.match(changes[0].label, /B2 takes control.*B3/);
  const ball = tick => review.ballReadout(frames[tick], keys, index.passAt(tick), robot);
  assert.equal(ball(1).label, "Pass to B3");
  assert.equal(ball(2).label, "B2 in control");
  assert.equal(ball(3).takeover, true);
  assert.equal(ball(4).takeover, false);
  assert.equal(index.passAt(0), undefined);
  assert.equal(index.passAt(4), undefined);
  const pass = index.markers.find(m => m.pass);
  const steps = review.linkedPassSteps(pass, frames, keys, events, robot, role);
  assert.equal(steps.at(-1).tick, 2);
  assert.deepEqual([...steps.at(-1).robots], [0, 1]);
});

test("loose balls, receivers, passers and opponents are not teammate takeovers", () => {
  for (const owner of [null, 1, 2, 3]) {
    const frames = [frame(2, false), frame(owner, true), frame(owner, false)];
    const index = review.createReviewIndex(frames, keys, [launch], robot, role);
    index.update();
    assert.equal(index.markers.some(m => m.action === "Takeover"), false);
  }
});

test("a referee stoppage, restart or intervening shot clears a previously active pass", () => {
  for (const change of ["stop", "restart", "shot"]) {
    const frames = [frame(2, false), frame(2, true), frame(0, true), frame(0, true)];
    const events = [launch];
    if (change === "stop") frames[2].mode = "stop";
    if (change === "restart") frames[2].restart = frames[3].restart = 1;
    if (change === "shot") events.push([1, "B4 shoots", "shot", "blue", { actor: 2, origin: [1, 0] }]);
    const index = review.createReviewIndex(frames, keys, events, robot, role);
    index.update();
    assert.equal(index.passAt(1), launch[4]);
    assert.equal(index.passAt(2), undefined);
    assert.equal(index.passAt(3), undefined);
  }
});

test("role and behavior navigation preserves one-frame kicks, live appends and reverse seeks", () => {
  const sample = (role, task, kick = 0) => ({
    roles: [role, "Keeper"], allocation: [{ task, command: [1, 2, 3, 0, kick] }],
  });
  const frames = [sample("Right wing", "Carry"), sample("Right wing", "Carry")];
  const history = review.createTaskHistory(frames, (f, i) => f.allocation?.[i]?.task ?? "—");
  assert.equal(history(0, 1).current.tick, 0);
  assert.equal(history(0, 1).after, undefined);
  frames.push(sample("Right wing", "Shoot"), sample("Right wing", "Shoot", 6.5), sample("Carrier", "Shoot"));
  assert.equal(history(0, 1).after.tick, 2);
  assert.equal(history(0, 4).before.tick, 3);
  assert.equal(history(0, 3).current.firing, true);
  assert.equal(history(0, 3).after.role, "Carrier");
  assert.equal(history(0, 2).before.tick, 0);
  assert.equal(history(1, 4).current.tick, 0);
  assert.equal(history(1, 0).after, undefined);
});

test("robot-frame commands show speeds, sign, duty and loft separately from missing telemetry", () => {
  const shot = review.commandReadout({ command: [3, -4, -2, 0.4, 6.5], kick_elevation: Math.PI / 6 });
  assert.deepEqual({ ...shot }, {
    travel: "5.00 m/s", turn: "↷ 2.00 rad/s", dribbler: "40%", kicker: "Chip 30°", kick: "6.50 m/s",
  });
  const idle = review.commandReadout({ command: [0, 0, 1, 0, 0] });
  assert.equal(idle.turn, "↶ 1.00 rad/s");
  assert.equal(idle.kick, "Off");
  assert.equal(review.commandReadout({ measured_speed: 4.1 }).travel, "—");
  assert.equal(review.commandReadout(null).kick, "—");
});
