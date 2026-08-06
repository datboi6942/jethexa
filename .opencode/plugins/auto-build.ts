import path from "node:path"
import type { Plugin } from "@opencode-ai/plugin"

/**
 * Auto-build: whenever a file under 2_ROS2_ws/src/<pkg>/ is edited, fire a
 * `docker run --rm ... colcon build --symlink-install --packages-select <pkg>`
 * (debounced 3 s). Import/compile errors surface immediately instead of
 * after a ~40 s sim boot. Builds are serialized; no overlap.
 */
const DEBOUNCE_MS = 3000
const SRC_EXTS = new Set([
  ".py", ".cpp", ".hpp", ".c", ".h", ".cc", ".launch", ".launch.py",
  ".yaml", ".yml", ".xacro", ".xml", ".cmake", ".txt", ".msg", ".srv",
])

export const AutoBuild: Plugin = async ({ worktree, client, $ }) => {
  const wsRoot = process.env.JETHEXA_ROS2_WS ?? path.resolve(worktree, "2_ROS2_ws")
  const srcRoot = path.join(wsRoot, "src")

  let timer: ReturnType<typeof setTimeout> | undefined
  let building = false

  const log = (
    level: "info" | "warn" | "error",
    message: string,
    extra?: Record<string, unknown>,
  ) => client.app.log({ body: { service: "auto-build", level, message, extra } })

  function packageForFile(file: string): string | null {
    const rel = path.relative(srcRoot, file)
    if (rel.startsWith("..") || path.isAbsolute(rel)) return null
    const [pkg, ...rest] = rel.split(path.sep)
    if (!pkg || rest.length === 0) return null // must be pkg/<something>
    const ext = path.extname(file).toLowerCase()
    return SRC_EXTS.has(ext) ? pkg : null
  }

  async function build(pkg: string, file: string) {
    if (building) return
    building = true
    const start = Date.now()
    const script =
      `cd /ws && source /opt/ros/humble/setup.bash && ` +
      `colcon build --symlink-install --packages-select ${pkg}`
    log("info", `auto-build: ${pkg} (trigger: ${path.basename(file)})`)
    const out = await $`docker run --rm -v ${wsRoot}:/ws jethexa-ros2:humble bash -lc ${script}`
      .quiet()
      .nothrow()
    const text = out.stdout.toString() + out.stderr.toString()
    const ok = out.exitCode === 0
    const tail = text.split("\n").filter(Boolean).slice(-12).join("\n")
    if (ok) {
      log("info", `auto-build: ${pkg} OK (${((Date.now() - start) / 1000).toFixed(1)}s)`)
    } else {
      log("error", `auto-build: ${pkg} FAILED (rc=${out.exitCode})`, { tail })
    }
    building = false
  }

  return {
    event: async ({ event }) => {
      if (event.type !== "file.edited") return
      const file = event.properties.file
      const pkg = packageForFile(file)
      if (!pkg) return
      if (timer) clearTimeout(timer)
      timer = setTimeout(() => build(pkg, file), DEBOUNCE_MS)
    },
  }
}
