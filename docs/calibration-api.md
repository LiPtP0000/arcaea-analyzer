# Local calibration API

The existing web review application remains available through the preserved deployment on port 8796. State is SQLite; backups must use SQLite's backup API while WAL is active.

The repository server retains `/api/v1/charts`, `/api/v1/analyses`, `/api/v1/summaries`, `/api/v1/models`, annotation/review endpoints and `/api/calibration` feedback/draft endpoints. Saved answers use revision and idempotency checks. Public task data omits private sampling, official-label and model-prediction evidence.

These review functions belong to the existing difficulty-formula workflow. The new `analyzer judgment`, `execution`, `demands` and `run` commands do not open this review database. They use a separate artifact index at `data/index.sqlite3`; corpus and execution inputs contain no human labels.

Reference display assets live in `data/reference/`; `/data/reference/feature-rankings.json` and `/data/reference/model-explanations/<id>.json` URLs map to that directory. Shared pipeline caches and SQLite files are not web assets. Source and private configuration paths are not served.
