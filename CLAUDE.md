# Folkrace

Rules and skills are shared with Gemini/Antigravity and live in `.agents/`. Edit them there, not in a Claude-specific copy.

## Rules

@.agents/rules/file_hygiene.md
@.agents/rules/formatting.md
@.agents/rules/hardware_and_domain.md
@.agents/rules/parameters_in_docs.md
@.agents/rules/pi_connectivity.md
@.agents/rules/testing.md
@.agents/rules/webots_background.md

## Claude-only rules

- **Git:** Commit straight to `main`. Create a branch only when the user asks for one. Commit and push only when asked.

## Skills

`.claude/skills` is a directory junction to `.agents/skills`, so they load as normal Claude skills. If the junction is missing (fresh clone), recreate it from the repo root:

```
mkdir .claude
cmd /c mklink /J .claude\skills .agents\skills
```
