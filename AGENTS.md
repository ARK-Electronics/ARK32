# AM32 (ARK) project rules

## Formatting

Always run `make format` from the repo root **before committing** any code changes (C/C++/headers and other clang-format-managed sources). Include format-only diffs in the commit or a follow-up `style:` commit on the same PR. `scripts/format.sh` requires clang-format **22.1.5** (CI pin); Ubuntu 18.x will fail the PR check. `make format` bootstraps that pin into `tools/clang-format-venv` if needed. Optional pre-push hook setup is documented in README.md; formatting never changes Git hook configuration.

## Skills

Repo skills live in `.agents/skills/<name>/SKILL.md`, and `.claude/skills/<name>` links to each for Claude Code; add the link with a new skill.

- `release-notes`: the format of an ARK32 release's notes and the checks before publishing them.
