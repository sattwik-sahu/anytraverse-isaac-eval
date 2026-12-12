# Send your results

Two kinds of output, handled differently:

| | Where | What to do |
|---|---|---|
| Run records | `data/runs/*.json`, `data/index.json` | **commit and push** (small text files) |
| Bags | `data/bags/<run>/` | **never commit**; hand them over (USB drive / shared folder) |
| Logs | `data/logs/<run>/` | keep; attach them if you report a problem |

## Push the records

```bash
git checkout -b runs/<your-name>
git add data/runs data/index.json
git commit -m "runs: <your-name> batch 1"
git push -u origin runs/<your-name>
```

No write access? Fork the repo on GitHub, push the branch to your fork, and open a pull request.

!!! danger "Bags don't go in git"
    `data/bags/` is gitignored. Don't force-add it: a single lap is gigabytes, and GitHub rejects it.

## Hand over the bags

```bash
du -sh data/bags/*        # what you have
```

Copy each `data/bags/<run>/` folder in full (`metadata.yaml` and the `.mcap` files). The folder name matches the
record in `data/runs/<run>.json`.
