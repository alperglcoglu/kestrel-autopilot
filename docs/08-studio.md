# The studio: everything in the browser

```bash
uv run kestrel                 # opens http://127.0.0.1:8765/
uv run kestrel ui --port 9000 --no-browser
```

By step 6 the command line had six subcommands, 66 parameters and two ways to
change them (`--set` from the start, `--at T:` during the flight). That is a lot
to remember for what is mostly "change a number, fly, look". The studio puts all
of it on one page:

* **Scenario**: the scenarios with their description and length.
* **Ready-made experiments**: the experiments from the step write-ups (damping
  off in flight, payload drop, wrong FC mass, realistic sensors with and without
  an estimator, all estimators side by side, ...). One click fills in the form and runs.
* **Parameters**: every key from `kestrel list`, grouped like the code
  (rate, attitude, altitude, position, guidance, estimator, fc, vehicle, sensors),
  each with its default and a one-line explanation. Changed values turn orange
  and are counted per group; ↺ restores one, "Reset all" restores everything.
  The search box matches names and explanations ("gps", "mass", "kd").
  Keys marked *start only* (sensor model, seed, estimator) cannot change in flight.
* **Changes during the flight**: rows of time, parameter and value, the same as `--at`.
* **Run**, **Compare with the defaults**, **Compare all estimators**: the same
  jobs as `kestrel run`, `kestrel compare` and `kestrel estimators`. The metric
  tables, the plots and the 3D replay appear on the right, with the equivalent
  command line to copy.
* **Fly it live with these settings**: starts the real-time simulator
  ([05-live-mode.md](05-live-mode.md)) with the parameters from the form, in a new tab.

The form is kept in the browser (local storage), so a reload keeps your settings.
When you stop the server with Ctrl+C it prints the `--set` command for whatever
you tuned in live flight.

## How it is put together

```
kestrel/app.py      one local HTTP server (standard library only)
  GET  /                 studio page (tools/studio_template.html)
  GET  /api/state        scenarios, parameter schema (key, group, default, kind, help), presets
  POST /api/run          {kind, scenario, set: {key: value}, at: [{t, key, value}]}
                         -> {report (markdown), files: [{title, url, type}], command}
  GET  /files/run-N/...  plots, viewer and logs of the last 10 runs (out/studio/)
  GET  /live, /live/stream, POST /live/<command>   live flight, as before
kestrel/jobs.py     run / compare / estimators; the CLI calls the same functions
kestrel/tools/param_help.py   one line of help per parameter (a test checks none is missing)
```

The studio sends parameters as the same `key=value` text the CLI takes and the
server parses them with the same `apply_overrides` / `parse_change`, so a value
the studio accepts is exactly a value `--set` accepts, and errors come back with
the same message (the offending row is marked red). Jobs run one at a time.

The server binds to 127.0.0.1 only, refuses other `Host` headers (DNS rebinding)
and non-JSON POSTs (cross-site form posts), limits request bodies to 64 KB, and
serves files only from inside `out/studio/` with a png, html or json suffix.

## Checks

* `tests/test_studio.py`: every parameter has a help text and appears in the
  schema, each default parses back to itself, every preset is valid, a run
  returns a report and fetchable files, bad input gives a readable 400, and
  `/files/../` cannot leave the studio folder.
* Checked in a headless browser: editing, search, a run with an in-flight change,
  an invalid value, a preset, a reload, and "Fly it live" opening `/live` with
  the vehicle holding position.
