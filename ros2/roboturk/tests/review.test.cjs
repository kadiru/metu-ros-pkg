const assert = require("node:assert/strict");
const { readFileSync } = require("node:fs");
const { join } = require("node:path");
const { test } = require("node:test");
const { runInNewContext } = require("node:vm");

const review = {};
runInNewContext(readFileSync(join(__dirname, "../scripts/role_viewer/review.js"), "utf8"), review);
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
