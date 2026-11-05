# Documentation Reorganization Record (2026-10-15)

[Documentation Index](README.md)

## Content Changes

- Converted the root and control-package READMEs into field-operation entry points; added a unified index, operations manual, log troubleshooting guide, and onboard baseline.
- Consolidated LiteRadio 4 and automatic dual-controller selection into the controller documentation, retaining existing mappings, timeouts, maintenance, and test details.
- Retained batch UID verification, isolation, recovery, and audit information for motor tools; added field procedures, gaps in mechanical-zero evidence, completion criteria, and direct navigation.
- Corrected old Select exit behavior, default motion configuration, model hashes, ROS parameter defaults, and obsolete entry points. Historical acceptance text is retained with its applicable dates.
- The log manual covers startup/readiness/exit interpretation, CAN/motor diagnosis, mask semantics, low-battery versus input-timeout behavior, log export, and recovery conditions.

## Verification Basis and Scope

Based on actual files at Git `1884b1b` on board 138, installed service drop-ins, model hashes, and existing journal records. Cross-checked control source, launch files, setup-tool parameters, feedback diagnostics, exit-report fields, and existing CMake documentation installation rules.

Documentation delivery checks cover relative links and anchors, referenced script/configuration paths, command syntax, and documentation differences. Instructions were not validated by executing real-robot commands. No motors were started, zero positions or IDs changed, services restarted, configuration changed, or builds run; no Git commits or pushes were made.

The 2026-10-15 reorganization retained the then-untracked `releases/d2-motion-v1.0/`. This is historical: the directory is no longer in the working tree. Source documentation is available immediately; installed copies await the next regular build. Mechanical-zero diagrams and training-provenance evidence for the current active model still require input from hardware/model maintainers and have not been invented.
