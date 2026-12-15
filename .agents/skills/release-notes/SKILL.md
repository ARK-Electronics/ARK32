---
name: release-notes
description: Write or correct the notes of an ARK32 GitHub release, which are the release body. Use when cutting an ARK32 release, or when asked to write, review, regenerate or fix a release's notes.
---

# ARK32 release notes

The GitHub release body is the release notes; nothing else carries them. Write it before `gh release create`. The tag's CI run appends GitHub's generated "What's Changed" list, so set the body back to the notes afterwards (`gh release edit vX --notes-file notes.md`) and read it back. Never pass `--generate-notes`.

## Format

```markdown
### Changes

- [`d27bf49f`](https://github.com/ARK-Electronics/ARK32/commit/d27bf49f) ARK 12S CAN ESC: QGC's "Reset all to firmware defaults" restores the factory settings, where 32.3 left 2220 kV and servo endpoints of 1006/2006/1502 µs
- [`536fc54e`](https://github.com/ARK-Electronics/ARK32/commit/536fc54e) Version 32.4; nothing else changes for the ARK 4IN1

### Known limits

- The first start after boot reports a garbage rpm for one loop pass ([#148](https://github.com/ARK-Electronics/ARK32/pull/148))
```

- **Changes:** one bullet per change a user can notice. Start it with the short hash of the commit that made the change (not the merge commit), linked to its commit page. Name the product when the change is specific to one. Say what the unit does now, and what the previous release did when that is the point.
- A product with no change of its own gets one bullet saying so, on the version commit.
- **Known limits:** each known defect or gap in this release as one short line, linked to the PR or issue that tracks it. Drop a limit once its fix ships.
- **Updating:** add this section only when an update needs more than flashing the new firmware, for example a bootloader the app replaces or a setting to migrate. One bullet per case.
- Leave out an intro paragraph, the asset table, a version section, a testing section, "What's Changed" and "Full Changelog". GitHub lists the assets, and testing belongs in the PRs.
- One fact per bullet, plain words, no trailing period, no PR numbers in Changes bullets: the hash links to the change.

## Checks

- Check every bullet against the code between the previous tag and this one (`git log --first-parent vPREV..vNEW`, `git diff vPREV vNEW`), not against PR titles.
- Diff the factory defaults (`factory/*_eeprom_defaults.json`) and `schema/eeprom.json` defaults between the tags. A changed default gets a bullet with the old and new value.
- Open the published release and read it once as a user would: every link resolves, and nothing restates what the assets already show.
