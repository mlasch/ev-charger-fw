# Git workflow

- Check the current branch and working tree before editing. Preserve
  existing changes and local commits.
- Create a dedicated topic branch for new work. Continue on the existing
  topic branch for related work. Keep commits off `main`.
- Follow the [Zephyr upstream commit message guidelines](https://docs.zephyrproject.org/latest/contribute/guidelines.html#commit-message-guidelines).
  - Use an imperative subject under 72 characters with an area prefix,
    such as `lib: ac_charge: decode the pilot voltage`.
  - Leave a blank line, then explain what changed and why. Include
    relevant assumptions and verification. Wrap body text at 75 columns.
  - Use `git commit -s` for the `Signed-off-by` trailer with the configured
    Git identity. Check the final message before reporting completion.
