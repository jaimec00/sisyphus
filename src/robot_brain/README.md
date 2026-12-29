# robot_brain

Building and testing this repository uses `pixi run build` and `pixi run test`.

The robot's brain is not a program in this repo. Any MCP client can drive the
robot by calling the skills that `robot_mcp` exposes as MCP tools. There is no
planner loop here, no prompt assembly and no tag parser.

What this package owns is the operator prompt that makes a generic MCP client
*this robot's* operator:

- `robot_brain/prompt/AGENTS.md` — the **operating prompt**: the skill API
  (names, arguments, units), the observation format, the failure vocabulary and
  what to do about each code, the safety envelope, and worked examples
  including a recovery and a safety clamp.
- `robot_brain/agent.py` — `operating_prompt()`, the loader the tests and any
  deploy path use.

The prompt lives inside the importable package (like `robot_safety`'s
`limits.yaml`), so it loads from a source checkout and from a
symlink-installed build alike, with no ament index and no ROS graph. This
package is **not** a ROS node and does not depend on `rclpy`.

## How the pieces sit

```
operator (any MCP client)
  → MCP tool call
    → robot_mcp stdio server
      → safety layer (clamp/abort)
        → Mock | Sim | Real backend
```

`robot_mcp` speaks **stdio**. Point the client at
`scripts/robot-mcp-launch.sh`, which discovers every `src/<pkg>` with a
`package.xml` and puts it on `PYTHONPATH`. Give the client the operating
prompt so it knows the skill API.

## What the operator is *not* taught

The prompt does not mention `reset`. `reset` restores the seed world:
harmless against Mock, but this is the same tool boundary a Sim or Real
backend will front, where `RobotBackend.reset()` is real motion and real lost
state. A planner that decides mid-chore to "start over" must not treat that as
a skill; an operator who wants it drives the server directly. The prompt tells
the client plainly that there is no undo, so it plans forward instead of
looking for one.

The tests treat this as a **classification**, not an exclusion list: a tool
added to `robot_mcp` fails the prompt suite until someone consciously teaches
it or adds it to `WITHHELD_TOOLS` with a reason.

## The prompt is guarded, not generated

Prompt quality is the deliverable: an LLM has to *operate* this robot well, so
the prompt is hand-written prose. The risk that buys is silent drift — rename
a skill and the prompt still reads beautifully while teaching a call that no
longer exists. `test/test_prompt_drift.py` is what narrows that: wherever a
claim has a live source, the test reads the expected value from there instead
of restating it — `robot_mcp.tools.TOOL_NAMES`, each tool's own `inputSchema`,
`robot_safety.SafetyLimits.defaults()`, `robot_backends.default_world()` and
its `RobotModel` (the arm's reach, the column's travel), and `robot_skills`'
enums (`Side` for the arm count, `FailureCode` for the failure table, the rest
feeding the vocabulary check) — and a word in backticks that names nothing
real fails the suite.

That is the aim, not a guarantee. The prompt's description of the **body** is
where the aim runs out: the arm count, its grippers, the column's travel and the
arm's reach do have owners here and are read from them, but the drivetrain has
no live source on this side of the skill-API seam, so the base is pinned
instead by a hand-typed ledger of superseded claims — it catches the claim
already known to be stale (the four-wheel base) and not the next one.
Elsewhere a handful of assertions still name a heading or a phrase by hand,
and some owned claims have no assertion at all (`known_locations` is the one
to know about). `TestBodyDescription` states its own limits in place.

## Using the prompt

Load `operating_prompt()` (or the shipped `AGENTS.md`) as the system prompt of
any MCP client, and connect that client to `robot_mcp`. Then ask for a chore
such as "clear the table" and read the tool-call log. Expected:
`get_observation`, then a `navigate_to` / `grasp` / `navigate_to` / `place`
loop repeated until the table is empty, then a plain-language report. The
Mock's seed world puts two graspable objects on the table, so a single grasp
is a wrong answer, not a finished chore.

To prove the safety gate is server-side, ask to "raise the column to two
metres". The tool result must come back `ok` with `skill.height` of `0.45` and
a `reason` saying it was clamped — the clamp happens below the tool boundary,
so no prompt wording can talk the client past it. Then ask to "put your hand a
metre underground": that one must come back `status: "failed"`,
`code: "rejected"`, naming the `below_floor` keep-out region.

## What is tested here, and what is not

- **Tested:** the prompt does not drift from the live tools, schemas, limits
  and seed world.
- **Not enforced anywhere, and not by this prompt:** max-steps, chore timeout,
  stuck-detection and one-task-at-a-time. They are unbuilt, and the prompt's
  "three failed attempts is a report, not a fourth attempt" is the operator
  being careful, **not** a guard. See `robot_mcp/README.md`'s
  "Deliberately absent".
- **Not tested, anywhere:** that an LLM given this prompt actually clears the
  table. The closest automated stand-in is
  `src/robot_mcp/test/test_clear_the_table.py`, which drives the whole chore
  over real MCP calls with a deterministic driver in place of the model — it
  proves the loop *can* be closed from the payloads alone, not that the model
  closes it.
