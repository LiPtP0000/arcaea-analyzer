# P7B isolated experiments

All dependencies and frozen artifacts are read only. Run commands from repository root with `PYTHONDONTWRITEBYTECODE=1` and BLAS/OMP/MKL threads set to one. Do not run more than one stage concurrently. Each `engine.py run` fold is an independent Python subprocess, atomically checkpointed. Failed folds stop the stage without retries.

1. `python -B research/p7b-formula-tail/engine.py extract`
2. `python -B research/p7b-formula-tail/engine.py run`
3. `python -B research/p7b-formula-tail/report.py`
4. `python -B research/p7b-formula-tail/combine.py` (only after single-track admission)
5. `python -B research/p7b-formula-tail/audit.py`
6. `python -B research/p7b-formula-tail/report.py`
7. `python -B research/p7b-formula-tail/supplement.py`

`finish.py` resumes missing best-analytic objective folds, renders single-track admission, performs permitted combinations, audits all folds, and writes the final report plus supplement.

Use `setsid` for a dedicated process group and redirect logs into `runs/p7b-formula-tail/`. PID/PGID and command are recorded in `process.json`. Resource checks use the existing read-only P6 guard; check the WSL disk-budget script before launch. No hashing, production activation or old-cache writes. Before retry, inspect and clean up only the recorded process group. All results are exploratory fixed-development comparisons; confidence intervals do not adjust for model selection.
