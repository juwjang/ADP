# Measured research snapshots

The original experiment root is `/home/user/forza_controller_project/experiments`. The workspace's upstream Git HEAD was `bfba899165e4de371ac4014cad52add06f27559d`. That commit identifies the base stack. The applied working-tree experiments are identified by their archived SHA-256 manifests.

| Configuration | Run path under the experiment root | Exact result |
|---|---|---|
| N2 matrix | `mpc_speed_recovery/runs/validation_N2_s6102_20261210_180746` | Berlin, 0 obstacles, 10 clean laps, 16.266 s best, 16.585 s mean |
| L300S110 | `mpc_fastlap/runs/validate_L300S110_s6102_20261210_223025` | Berlin, 0 obstacles, 10 clean laps, 13.592 s best, 0 hits |
| L300S115 | `mpc_fastlap/runs/validate_L300S115_s6102_20261210_222351` | Berlin, 0 obstacles, 12.820 s best, 2 valid laps before collision |
| L300S110 holdout | `mpc_fastlap/runs/holdout_L300S110_s9329_20261210_223350` | Berlin, 0 obstacles, 2 valid laps before collision |

The two Fastlap runs use controller SHA-256 `51ada8009b7bbdef56227ad2ff327e2c6c5dffcee30ff5391f6e026858b64d00`, respectively YAML SHA-256 `d0f4355502319677e70cbf05642c15a2109bbafa7d7ecaeb7968e7ea43b3b433` and `825cf904f0e3d4c68b51de78fd2d5da2aa799a9b4914289e457abf2b58f860eb`. See each run's `source_sha256.json` and native scorer JSON. Numeric values refer to valid completed laps and the original run outcomes.

Byte-for-byte scorer copies for the two historical Fastlap runs are in [evidence](evidence/). The Berlin attempt with three obstacles and seed 8109 yielded two valid laps (75.989 s best) with Lattice, no hits, and a time-limit stop. The paired existing Planner had zero valid laps and a wall hit. The MPC stayed fixed in the pair. Other seeds included zero-lap failures for both planners. See final_B_o3_s8109_20261209_234758 and final_C_o3_s8109_20261209_234432 in experiments/mpc_presentation_evidence/runs.

The [offline Lattice cache](../lattice_planner/offline/) preserves an implementation investigated against identical recorded inputs. The cache did not clear all_blocked and was kept out of the driving package.
