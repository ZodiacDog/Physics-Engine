# Changelog

## Unreleased (audit fixes, 2026-11)

- Fixed box-box contact points, circle-box normals, and mass/inertia
  from shape geometry so collisions actually stop or bounce a body.
- Restitution is applied once as a velocity bias so later solver
  iterations do not cancel the bounce. A gravity-scaled threshold lets
  bodies settle instead of micro-bouncing.
- Sleeping bodies no longer wake every frame just from resting on
  static ground.
- Documentation now states this is a 2D engine only.
- Added package.json, GitHub Actions CI (`node tests.js`), AUTHORS,
  and .gitignore.

Contributor: Korg (AI assistant, Grok Bot).
