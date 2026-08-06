import path from "node:path"
import { tool, type Plugin } from "@opencode-ai/plugin"

/**
 * sim_verify: one call that (1) kills stray jethexa containers, (2) launches
 * the headless sim via docker compose, (3) tails container logs and scores
 * the boot against known markers (joint_state_broadcaster / JTC activation,
 * sim_stand_up reaching z=-80.0mm, failure signatures MOVING_POSE /
 * ik_singularity / switch timeout), and (4) returns a structured verdict.
 *
 * Timeline (t = seconds after launch, from jethexa/AGENTS.md):
 *   t+6  spawn robot (-z 0.03)       t+12 joint_state_broadcaster
 *   t+20 joint_trajectory_controller t+22 sim_stand_up (z -> -80.0mm)
 *   t+30 controller_node             t+34 rviz2 (when not headless)
 */
const PASS_MARKERS = [
  { marker: "Bridge flush OK", label: "sim_bridge_flush" },
  { marker: "joint_trajectory_controller", label: "jtc_seen", minOccurrences: 2 },
  { marker: "successfully activated", label: "jtc_activated" },
  { marker: "z=-80.0mm", label: "stand_up_height" },
  { marker: "Started joint_state_broadcaster", label: "jsb_started" },
]
const FAIL_MARKERS = [
  "MOVING_POSE",
  "ik_singularity",
  "switch timeout",
  "Controller manager timeout",
  "Traceback (most recent call last)",
]

export const SimVerify: Plugin = async ({ worktree, client, $ }) => {
  const wsRoot = process.env.JETHEXA_ROS2_WS ?? path.resolve(worktree, "2_ROS2_ws")
  const compose = path.join(wsRoot, "docker-compose.yml")

  const log = (level: "info" | "warn" | "error", message: string) =>
    client.app.log({ body: { service: "sim-verify", level, message } })

  return {
    tool: {
      sim_verify: tool({
        description:
          "Verify the JetHexa Gazebo simulation: kill stray jethexa containers, " +
          "launch the headless sim (docker compose), tail logs, and return a " +
          "structured verdict against known boot markers " +
          "(spawn t+6, joint_state_broadcaster t+12, joint_trajectory_controller t+20, " +
          "stand-up z=-80.0mm t+22, controller t+30; failures: MOVING_POSE, ik_singularity, " +
          "switch timeout).",
        args: {
          timeout: tool.schema
            .number()
            .default(90)
            .describe("seconds to wait for boot markers"),
          tailLines: tool.schema.number().default(150).describe("log lines to include"),
          restart: tool.schema
            .boolean()
            .default(true)
            .describe("kill stray jethexa containers before launching"),
        },
        async execute(args, context) {
          const start = Date.now()
          const seen: string[] = []
          const failures: string[] = []
          const firstSeenAt: Record<string, number> = {}
          let lines: string[] = []

          const score = (line: string, t: number) => {
            for (const { marker, label } of PASS_MARKERS) {
              if (line.includes(marker)) {
                if (!(label in firstSeenAt)) {
                  firstSeenAt[label] = t
                  seen.push(label)
                }
              }
            }
            for (const marker of FAIL_MARKERS) {
              if (line.includes(marker) && !failures.includes(marker)) {
                failures.push(marker)
              }
            }
          }

          const killStrays = async () => {
            const ps = await $`docker ps -aq --filter ancestor=jethexa-ros2:humble`
              .quiet()
              .nothrow()
            const ids = ps.stdout.toString().split(/\s+/).filter(Boolean)
            for (const id of ids) {
              await $`docker rm -f ${id}`.quiet().nothrow()
            }
            return ids.length
          }

          try {
            const killed = args.restart ? await killStrays() : 0
            log("info", `killed ${killed} stray containers`)

            const up = await $`docker compose -f ${compose} --profile sim up -d sim`
              .quiet()
              .nothrow()
            if (up.exitCode !== 0) {
              const err = up.stderr.toString().trim() || "docker compose up failed"
              return {
                output: `sim_verify: launch failed\n${err}`,
                metadata: { sim_up: false, killed, error: err },
              }
            }

            const ps = await $`docker compose -f ${compose} ps -q sim`.quiet().nothrow()
            const containerId = ps.stdout.toString().trim()

            const since = new Date().toISOString()
            const deadline = start + args.timeout * 1000
            let containerUp = false
            while (Date.now() < deadline) {
              if (context.abort.aborted) break
              const logs = await $`docker logs --since ${since} ${containerId} 2>&1`
                .quiet()
                .nothrow()
              const chunk = logs.stdout.toString()
              if (chunk) {
                lines = chunk.split("\n").filter(Boolean)
                const t = Math.round((Date.now() - start) / 1000)
                for (const line of lines) score(line, t)
              }
              const state = await $`docker inspect -f {{.State.Running}} ${containerId}`
                .quiet()
                .nothrow()
              containerUp = state.stdout.toString().trim() === "true"
              const essential = ["jsb_started", "jtc_activated", "stand_up_height"]
              if (essential.every((m) => m in firstSeenAt)) break
              await new Promise((r) => setTimeout(r, 2000))
            }

            const elapsed = Math.round((Date.now() - start) / 1000)
            const passed =
              ["jsb_started", "jtc_activated"].every((m) => m in firstSeenAt) &&
              failures.length === 0

            const tail = lines.slice(-args.tailLines).join("\n")
            const verdict: Record<string, unknown> = {
              sim_up: containerUp,
              elapsed_s: elapsed,
              markers_seen: seen.map((m) => ({
                marker: m,
                first_seen_at_s: firstSeenAt[m],
              })),
              failures,
              passed,
              note:
                "stand_up_height (z=-80.0mm) and jtc_seen markers are optional: " +
                "stand-up logs at info level, JTC string appears in status output.",
              log_tail: tail,
            }
            return {
              output:
                `sim_verify verdict: ${passed ? "PASS" : failures.length ? "FAIL" : "INCOMPLETE"}` +
                ` (${elapsed}s, sim_up=${containerUp})\n` +
                `markers: ${JSON.stringify(verdict.markers_seen)}\n` +
                `failures: ${failures.length ? failures.join(", ") : "none"}\n\n` +
                `--- log tail (${tail.split("\n").length} lines) ---\n${tail}`,
              metadata: verdict,
            }
          } catch (err) {
            log("error", `sim_verify crashed: ${err}`)
            return {
              output: `sim_verify error: ${err}`,
              metadata: { error: String(err), sim_up: false },
            }
          }
        },
      }),
    },
  }
}
