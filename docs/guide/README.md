# TIAGo BCI Maze user guide

This guide is for the people who run robot sessions: the operator, the safety observer and whoever
looks after the participant. Commands are given in full so they can be copied as they are. For the
design behind them, see the reference documents listed in [docs/README.md](../README.md).

## Start here

- [Getting started](getting-started.md): how the system fits together, installing on the laptop and
  the lab machine, the four launchers, and a robot day at a glance.
- [Safety rules](../reference/hardware_session_checklist.md): roles, when to press the e-stop, room rules.
  Read this before anything moves.

## Your work

- [Running a robot session](robot-session.md): power-on, starting a session on START, the automatic
  check round, keyboard trials, between trials, shutting down.
- [EEG sessions](eeg-session.md): cap and signal check, the decoder, the 60 s imagery check, the
  fake-EEG link test, and live EEG trials.
- [Driving and map refresh](driving-and-maps.md): putting the robot on the X, and refreshing the map
  when furniture moved.

## Reference

- [Keys and menu answers](keys.md): every key in the operator terminal, keyboard driving, remap and
  the decoder menus.
- [Troubleshooting and questions](troubleshooting.md): what each message means and what to do.
- [Data and file locations](data-and-files.md): where logs, recordings, results and maps are kept,
  and what never goes to GitHub.
- [Glossary](glossary.md): terms used in this guide and in the test log.
- [Change history](../../CHANGELOG.md): what changed, by date.

## About this guide

Links between pages are relative, so they work on GitHub and in a local copy. When a procedure,
default or message changes, update the page here in the same session, add a dated entry to the
[test log](../protocols/phase_test_protocols.md), and add a line to the change history.
