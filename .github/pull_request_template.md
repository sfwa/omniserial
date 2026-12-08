## What and why

<!-- What does this change, why, and how did you check it? -->

## Changelog entry

<!--
One line for CHANGELOG.md, written for a user of the library, or "None" for a
change no user can see (tests, CI, internal refactoring). The maintainers
edit and place it.
-->

## Compatibility

<!--
Your best guess; the maintainers make the final classification
(RELEASING.md). Tick one.
-->

- [ ] No user-visible change
- [ ] Compatible fix or improvement (patch)
- [ ] Compatible addition or deprecation (minor)
- [ ] Needs downstream code, board configuration or HAL adaptation (major)

Can this change wire timings, protocol framing/checksums, detection thresholds,
or HAL register behaviour? If so, which protocols or STM32 families are
affected, by how much, and how was it checked?

<!-- "No", or the details. -->

## Checks

- [ ] Host tests pass (`make test`)
- [ ] All STM32 board builds pass (`make all-boards`)
- [ ] User-visible changes are documented (README, `docs/design.md` or header comments)
