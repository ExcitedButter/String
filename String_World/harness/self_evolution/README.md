# Solver self-evolution

The writer proposes a numerical update. The runner executes it in a fresh
trial directory. The judge recomputes metrics from the trace. Failed trials
stay visible and inform the next proposal.

To see one edit at a time, run from the repository root with Python 3.10+
and NumPy. Use an external directory for each experiment.

```sh
export SW_OUT="$HOME/string-runs"
bash String_World/harness.sh evolve-solver "$SW_OUT/strings" --film --step
cat "$SW_OUT/strings/NEXT.md"
bash String_World/harness.sh evolve-solver "$SW_OUT/strings" --resume
bash String_World/harness.sh evolve-solver "$SW_OUT/strings" --verify
```

Read `summary.json` and the scores in each round. Compare the endpoint drift, the
unstable time step and the final subdivided update. For the single-string
experiment, omit `--film` and use a new directory. Add `--require-control`
to require both pluck locations to meet the tolerance.

| What to inspect | Source |
| --- | --- |
| Trial loop, budget, acceptance and resume | [__init__.py](__init__.py) |
| Built-in A4 writer and external writer interface | [writer.py](writer.py) |
| A4 worker and independent judge | [trial.py](trial.py), [benchmark.py](benchmark.py) |
| Four-chain proposals, worker and judge | [film.py](film.py), [chains.py](chains.py) |
| Optional reports | [report.py](../../../Rendering/harness/self_evolution/report.py), [film_report.py](../../../Rendering/harness/self_evolution/film_report.py) |

The offline writer uses fixed numerical methods. To let a coding agent
generate new code, follow the [candidate and writer instructions](GUIDE.md#have-a-coding-agent-write-the-next-change).
Only run trusted code. Verification binds the original source paths, versions
and inputs. Keep the original checkout for strict verification of old trials.
