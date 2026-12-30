# Workflows

`actions.lock` records the commit of every action the workflows here use. After adding an action or changing a `uses:` line, update it and commit both files together, a job does not run an action the lockfile does not list:

```bash
gh extension install github/gh-actions-lock   # once
gh actions-lock
```
