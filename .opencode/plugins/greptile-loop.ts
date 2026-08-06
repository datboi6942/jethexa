import { execFileSync } from "node:child_process"
import type { Plugin } from "@opencode-ai/plugin"

/**
 * greptile-loop: after `git push`, poll the GitHub API for Greptile review
 * verdicts on the open PR(s) and inject the findings into the session so the
 * agent can fix them without the user relaying comments.
 *
 * The project rule (CLAUDE.md) mandates Greptile review on every change; this
 * plugin closes the review loop in-session.
 *
 * Fires on the `command.executed` event (SDK 1.18.14), which reports the
 * shell command AFTER it has run — exactly what we want: only poll when the
 * push actually completed.
 */
interface PendingPush {
  startedAt: number
  cwd: string
}

const GREPTILE_BOT = "greptile-apps[bot]"
const POLL_ATTEMPTS = 8
const POLL_INTERVAL_MS = 30_000

export const GreptileLoop: Plugin = async ({ client, worktree }) => {
  const log = (level: "info" | "warn" | "error", message: string) =>
    client.app.log({ body: { service: "greptile-loop", level, message } })

  function git(args: string[], cwd: string): string {
    try {
      return execFileSync("git", args, { cwd, encoding: "utf8", stdio: ["ignore", "pipe", "pipe"] }).trim()
    } catch {
      return ""
    }
  }

  function isPushCommand(command: string, args: string): boolean {
    return command === "git" && /\bpush\b/.test(args)
  }

  function repoSlug(cwd: string): string {
    const origin = git(["config", "--get", "remote.origin.url"], cwd)
    const m = origin.match(/(?:github\.com[:\/])([\w.-]+)\/([\w.-]+?)(?:\.git)?$/)
    return m ? `${m[1]}/${m[2]}` : ""
  }

  function currentBranch(cwd: string): string {
    return git(["rev-parse", "--abbrev-ref", "HEAD"], cwd)
  }

  /** Greptile's most recent summary comment on the PR whose head matches the
   *  branch, or "" if none exists yet. Greptile posts its verdict as a PR
   *  issue comment (user greptile-apps[bot]) containing "Confidence Score",
   *  and the comment embeds the reviewed commit as ".../commit/<sha>". */
  function fetchGreptileSummary(slug: string, branch: string): { body: string; reviewedSha: string } {
    try {
      const number = execFileSync(
        "gh",
        ["api", `repos/${slug}/pulls`, "-f", `head=${branch}`, "--jq", ".[0].number // 0"],
        { encoding: "utf8" },
      ).trim()
      if (!number || number === "0") return { body: "", reviewedSha: "" }
      const out = execFileSync(
        "gh",
        [
          "api", `repos/${slug}/issues/${number}/comments`, "--paginate",
          "--jq",
          `[.[] | select(.user.login == "${GREPTILE_BOT}") | .body] | reverse | .[0] // ""`,
        ],
        { encoding: "utf8", maxBuffer: 64 * 1024 * 1024 },
      )
      const body = out.trim()
      // the newest Greptile comment may review an OLD push of this branch — only
      // trust a verdict whose reviewed commit matches our current HEAD
      const m = body.match(/commit\/([0-9a-f]{40})/)
      return { body, reviewedSha: m ? m[1] : "" }
    } catch {
      return { body: "", reviewedSha: "" }
    }
  }

  function summarize(body: string): string {
    if (!body || !body.includes("Confidence Score")) return "no final Greptile verdict yet"
    const lines = body.split("\n").slice(0, 120)
    const conf = lines.find((l) => l.includes("Confidence Score")) ?? ""
    return `${conf}\n${lines.filter((l) => !l.trim().startsWith("<")).join("\n")}`
  }

  async function checkPush(p: PendingPush, sessionID: string) {
    try {
      const slug = repoSlug(p.cwd)
      if (!slug) {
        log("warn", "no GitHub remote found; skipping Greptile poll")
        return
      }
      const branch = currentBranch(p.cwd)
      if (!branch) {
        log("warn", "no current branch; skipping Greptile poll")
        return
      }

      const headSha = git(["rev-parse", "HEAD"], p.cwd)
      let verdict = ""
      for (let i = 0; i < POLL_ATTEMPTS; i++) {
        await new Promise((r) => setTimeout(r, POLL_INTERVAL_MS))
        const { body, reviewedSha } = fetchGreptileSummary(slug, branch)
        // only accept a verdict that reviewed exactly our current HEAD — a
        // stale comment (e.g. from a previous push) must not end polling
        if (body.includes("Confidence Score") && reviewedSha && reviewedSha === headSha) {
          verdict = body
          break
        }
      }

      const msg =
        `Greptile review results for ${slug} branch '${branch}':\n` +
        summarize(verdict) +
        `\n\n(If the verdict is not final, ask Greptile to re-review from the PR and I'll pick it up.)`

      log("info", `Greptile verdict for '${branch}': ${verdict.includes("Confidence Score") ? "ready" : "not ready"}`)

      await client.session.prompt({
        path: { id: sessionID },
        body: {
          parts: [{ type: "text", text: msg }],
        },
      })
    } catch (err) {
      log("error", `greptile-loop check failed: ${err}`)
    }
  }

  return {
    event: async ({ event }) => {
      if (event.type !== "command.executed") return
      const { name, arguments: args, sessionID } = event.properties
      if (!isPushCommand(name, args)) return
      log("info", `git push completed (session ${sessionID}); polling Greptile`)
      await checkPush({ startedAt: Date.now(), cwd: worktree }, sessionID)
    },
  }
}
