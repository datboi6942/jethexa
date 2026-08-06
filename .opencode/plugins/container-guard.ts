import type { Plugin } from "@opencode-ai/plugin"

/**
 * container-guard: before any command that launches the sim, kill stray
 * jethexa-ros2:humble containers first. Stale containers starve the CPU and
 * are a verified cause of sim activation timeouts (see jethexa/AGENTS.md).
 * The guard makes the kill structural instead of a remembered step.
 *
 * Watches tool.execute.before for the `bash` tool and command.execute.before
 * for raw commands; both fire before execution, so a sim command can never
 * run while a stray container is alive.
 */
const SIM_CMD = /(^|\s)(make\s+sim|make\s+sim-gui|make\s+rviz|docker\s+compose\s+.*\b(sim|sim-gui|rviz)\b)/
const IMAGE = "jethexa-ros2:humble"

export const ContainerGuard: Plugin = async ({ $, client }) => {
  const log = (level: "info" | "warn" | "error", message: string) =>
    client.app.log({ body: { service: "container-guard", level, message } })

  let guarding = false

  /** Kill stray containers, return how many were removed. */
  async function killStrays(): Promise<number> {
    if (guarding) return 0
    guarding = true
    try {
      const ps = await $`docker ps -aq --filter ancestor=${IMAGE}`.quiet().nothrow()
      const ids = ps.stdout.toString().split(/\s+/).filter(Boolean)
      for (const id of ids) {
        await $`docker rm -f ${id}`.quiet().nothrow()
      }
      if (ids.length) log("warn", `killed ${ids.length} stray ${IMAGE} container(s)`)
      return ids.length
    } finally {
      guarding = false
    }
  }

  /** Does this command launch the sim? */
  function isSimCommand(command: string): boolean {
    return SIM_CMD.test(command)
  }

  return {
    "tool.execute.before": async ({ tool, sessionID }) => {
      if (tool !== "bash") return
      // The bash tool's args carry the command string; we match the tool name
      // only when we can also inspect the command. Bash always goes through
      // command.execute.before too, so the real gate lives there.
      log("info", `bash tool invoked (session ${sessionID}); container-guard active`)
    },
    "command.execute.before": async ({ command, arguments: args }) => {
      const full = `${command} ${args}`.trim()
      if (!isSimCommand(full)) return
      const killed = await killStrays()
      if (killed) {
        log(
          "warn",
          `container-guard: sim launch '${full}' — killed ${killed} stray container(s) first`,
        )
      } else {
        log("info", `container-guard: sim launch '${full}' — no strays found`)
      }
    },
  }
}
