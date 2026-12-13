# Folkrace

Rules and skills are shared with Gemini/Antigravity and live in `.agents/`. Edit them there, not in a Claude-specific copy.

## Rules

@.agents/rules/file_hygiene.md
@.agents/rules/formatting.md
@.agents/rules/parameters_in_docs.md
@.agents/rules/pi_connectivity.md
@.agents/rules/webots_background.md

## Skills

`.claude/skills` is a directory junction to `.agents/skills`, so they load as normal Claude skills. If the junction is missing (fresh clone), recreate it from the repo root:

```
mkdir .claude
cmd /c mklink /J .claude\skills .agents\skills
```
