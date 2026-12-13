# Reference-frame cache experiment

This is the historical offline patch to Lattice.generate and Lattice.plan. It applies to the imported Lattice package but is stored outside its runtime source. The source is the preserved lattice_improved copy in experiments/mpc_presentation_evidence in the independent ForzaETH workspace.

Replay used two recorded frames, each repeated five times per variant. Candidate arrays and safety decisions were identical. Wall-clock computation mean changed from 74.916 to 55.691 ms. Both recorded conditions still returned all_blocked. No closed-loop validation of this patch was recorded.

To inspect it against an isolated copy of this checkout, use git apply --check --unidiff-zero mpc_research/lattice_planner/offline/reference_frame_cache.patch. The imported core.py SHA-256 is 738ba80c20d3792b67b7b6adf678111bee5dae1759e7a48df6b26c1580e18ae1. The historical cache variant SHA-256 is 95b05a0ce78260ee642eb9c979d8c64612709d3b3ea0f6babc8571147e8c23ca.
