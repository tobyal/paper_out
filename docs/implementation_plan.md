# Implementation and acceptance

The complete adopted specification is Codex_CppFlow_Master_Prompt.md.

0. Freeze upstream commits and isolated environments, reproduce tests and three representative official tasks, test installed Isaac Sim.
1. Verify original assets and parse RAPID independently; validate 162 regular windows and 5796 nominal samples against the source.
2. Audit exact IRB4400/L10-253 model, rail, TCP/WObj and CAD. Keep unverified parameters null; share a single validated model across libraries.
3. Run fixed-original-axis numerical IK only when model and calibration permit independent TCP validation.
4. Integrate official JRL/IKFlow and train resumable flow models from model FK, with collision filtering and held-out evaluation.
5. Adapt official flow/DP/LM; independently validate limits, TCP, physical joint increments and enabled collision constraints.
6. Build auditable geometry and execute Isaac Sim asset/FK/collision/dense replay tests.
7. Run same-constraint comparisons and ablations, preserve failures and coverage, aggregate real results.

Local sources: E:/codex_projects/paper_out/industrial_cppflow. Linux execution: /mnt/sda/ubuntu/lkx/papers/paper_out/industrial_cppflow. Inspect/prepare phases also run locally. Raw root is passed as a CLI argument; original inputs are never edited. Commands and actual outcomes are logged under results and PROGRESS.md.
