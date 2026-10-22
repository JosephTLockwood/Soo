# Soo QA / hardening report

Session of 2026-10-22. Baseline at the start: 469 Python + 99 front-end tests, all passing.
At the end: 545 Python + 102 front-end tests, all passing, plus `scripts/e2e_smoke.mjs`.
All regression tests for this pass are in `tests/test_qa_hardening.py` (one section per
finding) unless noted otherwise; `tests/krl_check.py` is a new independent KRL reader.

Timings below were taken while another heavy job was running on the same machine, so they are
upper bounds; compare before/after, not absolute values.

## What was tested

- **G-code**: odd number forms (`-0`, `.5`, `5.`, `+.5`, leading zeros, lower case), 400-digit
  numbers, exponent notation, unicode digits, NUL / control characters, BOM, LF / CRLF / CR,
  empty and comment-only files, 20k lines of random garbage, 300 random garbage files, 120
  random structurally valid programs (beads, G2/G3 arcs, dwells, comments, `%`, `N` words),
  100k-move programs, arcs that explode into many pieces.
- **KRL**: every example, split programs (3 module limits) and the random programs are read by
  `tests/krl_check.py`, a second implementation of the format: it follows the main module's
  part calls, applies the TRIGGER timing, and checks move for move that each LIN's pose,
  `$VEL.CP`, arc on/off and G-code line match the toolpath and plan, and that the trace matches.
  It also checks CRLF, names <= 24 characters, MOCK labels in every `.src` / `.dat`, HALT before
  the first motion, no `$OUT` / `$IN` / ArcTech / `$LOAD`, the arc off at every split and at the end.
- **Config**: every leaf value of `config/mock_cell.toml` set to 0, negative, 1e12, NaN, empty
  text, text, true, [], {}, [1,2,3] (about 2000 variants): either refused with a config error, or
  analysed with no INTERNAL error, strict JSON, and no absurd number in the KRL. Encodings (UTF-16,
  binary, BOM), CRLF configs, save onto a folder / bad path / NUL path, odd `settings.json`.
- **Performance**: examples and a 45-degree raster under 12 config variants (tiny / huge bead,
  orientation A/B/C, rotated and far tool frames, no / big collision margin); 100k moves through
  the API and the UI.
- **Robot check**: as-built results of the new bead grid compared with the pre-session code on 60
  random programs with the early stops off: identical. Crossing beads at one height: no false
  collision. FK/IK against KUKA's URDFs is already covered by `tests/test_robot_library.py`
  (43 models, 200+ poses each); not re-done.
- **Packs**: Windows device names, case-only duplicate names, deeply nested JSON, failed replace
  and remove (on top of the existing zip-slip / symlink / bomb / nesting / version tests).
- **Front end**: out-of-order responses (vitest); end-to-end smoke test against the real back end;
  100k-move program in the browser at 1280x800 (light theme).

## Found and fixed

| # | Finding | Fix | Tests |
|---|---|---|---|
| 1 | A 400-digit number parsed to `inf`: G/M words crashed the G-code stage (OverflowError); an `inf` coordinate made **every** API response a 500 until another file was loaded | Numbers must be < 1e9 (`LEX_NUMBER_RANGE`) | `test_huge_numbers_are_a_line_error_not_a_crash`, `test_inf_coordinate_no_longer_breaks_every_response` |
| 2 | `X1e3` was reported as an E (extruder) word | `LEX_EXPONENT` says it is exponent notation | `test_exponent_notation_says_so` |
| 3 | No cap on motions: arcs make up to 10k pieces each, so a modest file could build millions of moves (minutes, GBs) | At most 500,000 motions; reading (and lexing) stops at the line that crosses it (`GC_TOO_MANY_MOVES`) | `test_move_cap_*` |
| 4 | 50k out-of-volume moves gave 150k diagnostics (40 MB JSON) for the Problems panel | View lists 200 per code and stage plus a count (`DIAGNOSTICS_TRUNCATED`) | `test_repeated_diagnostics_are_capped_and_counted`, `test_garbage_file_is_bounded_and_fast` |
| 5 | **Freeze**: 45-degree raster with a rotated tool took 23-56 s per edit; with a 100 mm bead one unbudgeted travel-TCP query took 93 s | Bead grids built only when queried (normal programs never query: that was most of the as-built time), long beads split into cell-sized pieces, travel-TCP check in budgeted chunks, budget 20 s -> 10 s | `test_pathological_as_built_cases_stop_within_the_budget`, `test_split_bead_grid_finds_the_same_nearest_distances`, `test_normal_programs_build_no_bead_grid`, `test_budget_stop_is_an_error_naming_the_cause` |
| 6 | Latent: as-built messages indexed the travel-TCP grid with another grid's segment numbers | Each grid names its own beads | covered by the tests of 5 |
| 7 | Robot check sampled every 5 mm with no cap (wide `[limits]` + long moves = unbounded memory) | Over 2,000,000 samples is an error (`ROBOT_PATH_TOO_LONG`) | `test_overlong_path_is_a_robot_error_not_a_memory_blowup` |
| 8 | 100k-move analysis spent seconds rebuilding `Toolpath.moves` (85x) and weld length per KRL module (26x); every config edit re-lexed the file | Cached; the last toolpath is reused across edits that don't change it | `test_toolpath_cache_follows_markers_and_gcode_settings`, `test_100k_moves_analyse_in_seconds` |
| 9 | **Traceability**: saved configs and `_config_used.toml` were written with CRLF on Windows, so their sha256 did not match the KRL header / report | Configs read and written byte for byte (atomic write) | `test_saved_config_and_config_used_hash_match_the_header`, `test_crlf_config_keeps_its_bytes_and_hash` |
| 10 | **App would not start** if the remembered config was not UTF-8 | Falls back to the mock example with a `CFG_LAST_NOT_OPENED` warning | `test_app_starts_when_the_last_config_is_unreadable`, `test_odd_settings_values_do_not_stop_startup` |
| 11 | 500s: UTF-16 config, save onto a folder / unwritable / NUL path, non-object settings bodies; a BOM config was refused | 422 with a reason; BOM accepted | `test_non_utf8_config_is_a_clear_422`, `test_config_with_a_byte_order_mark_opens`, `test_saving_onto_a_folder_or_bad_path_is_a_422`, `test_malformed_settings_bodies_are_422` |
| 12 | Internal-failure view had no `robot` field and an empty production-blocker list | Complete view, NOT RUN checks | `test_internal_failure_view_is_complete` |
| 13 | Config accepted absurd values (frame A/B/C = 1e12 written verbatim into `$TOOL`/`$BASE`; robot a2 = 1e300 overflowed: INTERNAL) | Plausibility bounds: positions +-100 m, angles +-360 deg, home +-720 deg, robot dims +-20 m | `test_absurd_frames_angles_and_volumes_are_refused`, `test_huge_robot_dims_are_refused_not_an_overflow`, `test_config_fuzz_never_crashes_or_writes_absurd_krl` |
| 14 | Only 4 sections rejected unknown keys (`[weld] job = 3` silently did nothing) | All do | `test_unknown_keys_are_refused_in_every_section` |
| 15 | `note` / `verified_by` could be numbers or lists; `verified_on = "2026-01-02<newline>$OUT[9]=TRUE"` was accepted and truncated | Must be text / a date | `test_notes_and_signatures_must_be_text`, `test_free_text_cannot_create_krl_lines` (updated) |
| 16 | A torch capsule name that isn't text crashed `parse_config` | Config error | `test_torch_capsule_name_of_the_wrong_type_is_an_error_not_a_crash` |
| 17 | Speeds typed in the wrong unit went unnoticed | Warning above 3 m/s (`CFG_SPEED_HIGH`) | `test_speeds_in_the_wrong_unit_warn` |
| 18 | Pack id `nul` failed with PermissionError (500); `con`, `aux`, `com1`... made folders Explorer can hardly delete | Windows device names refused as ids and mesh names | `test_windows_device_names_are_refused_*` |
| 19 | `Mesh.glb` + `mesh.glb` in one pack: one file on NTFS, one mesh silently replaced the other | Names compared ignoring case | `test_mesh_names_differing_only_in_case_are_refused` |
| 20 | Replacing / removing a pack did rmtree first: a failure left half a pack | Rename-based swap, restored on failure | `test_failed_replace_keeps_the_old_pack`, `test_remove_is_all_or_nothing` |
| 21 | Front end applied whichever response arrived last; a late answer to an older request put the screen back to an earlier state | `requestSession()` drops responses older than the last applied | `frontend/src/store/app.test.ts` |

KRL semantics (`test_examples_krl_means_the_gcode`, `test_split_programs_keep_the_meaning`,
`test_random_programs_krl_means_the_gcode`, `test_random_garbage_lines_never_crash`) found no
KRL that differs from the program's meaning.

## What remains (ranked)

1. **UI overlap at 1280x800**: the program title block (right) covers the right end of the
   playback bar (the "L4 / 0 s" readout is hidden). Seen with a program loaded, light theme.
2. **UI pass not finished**: every screen in both themes at 1280x800 and 1920x1080, dialogs
   (verify, export, pickers, cell import), empty / loading / error states, keyboard focus and
   shortcuts, drag-and-drop. Only the smoke test's screens and one 100k screenshot were checked.
3. **Config edits on a 100k-move program take ~7 s** (plan + robot check + KRL + 48 MB JSON;
   measured on a loaded machine). The UI stays responsive and stale answers are dropped (21), but
   there is no "checking..." state per edit. Options: a lighter view for big programs (moves as
   typed arrays), or only re-running the stages an edit touches.
4. **Packaged exe not re-tested** this session (`scripts\build_app.ps1`, then
   `dist\Soo.exe --dev --port <p>` + the smoke test). CI builds and smoke-tests it on every push.
5. **Design questions (team)**:
   - The 500,000-motion cap, the 10 s as-built budget and the 3 m/s speed warning are software
     limits, not machine values. A program that hits the budget legitimately is blocked with
     `ROBOT_AS_BUILT_INCOMPLETE`; confirm that is the wanted trade-off.
   - The KRL header's source sha256 is of the text without a UTF-8 BOM, so for a G-code file
     saved with a BOM it differs from `Get-FileHash`. Hash the raw bytes instead?
   - `$VEL.CP` above the controller's `$VEL_MA.CP` is only warned about at 3 m/s; the real limit
     should come from the controller (KUKA check).
6. Deeply nested JSON request bodies to the API (not packs) still give a 500 from the JSON
   parser; local only and behind the token.

## KUKA / welding points for a non-expert to double-check

Nothing in this pass changed real-cell semantics: the `$FLANGE` convention, the work origin, the
CAD-nominal TCP, HOME and orientation are as before, and the reviewed golden KRL
(`tests/golden/A3D_SQUARE.src`) is unchanged. The new speed warning assumes `$VEL.CP` in m/s, as
`docs/ARCHITECTURE.md` already does; confirm the controller's maximum. The list in
`docs/ARCHITECTURE.md` ("Robot-specific points to double-check") still stands in full.

## How to re-run everything

```powershell
.venv\Scripts\python -m pytest -q -p no:cacheprovider            # 545 tests, ~1 min
.venv\Scripts\python -m pytest -q -p no:cacheprovider tests\test_qa_hardening.py
cd frontend; npm test; npm run build; cd ..                       # 102 tests
.venv\Scripts\python -m arc3d_krl.app --dev --port 8765           # then, in another shell:
node scripts\e2e_smoke.mjs --out e2e-out                         # SOO_URL for another port
```

The dev server shares `%APPDATA%\arc3d-krl\settings.json` with the app: after tests that open
other configs, reopen `config/mock_cell.toml`.
