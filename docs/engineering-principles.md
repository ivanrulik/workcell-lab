# Engineering Principles

These guidelines keep Workcell Lab useful as a learning project and easy to change.

1. **Start with the task.** Describe what the robot should do and how we will know it worked before adding features.
2. **Make small, complete changes.** Choose the next useful step, build it, and get feedback from a working result.
3. **Keep the code clear.** Prefer simple names and straightforward structure. Explain choices that might surprise a future reader.
4. **Verify what matters.** Test behavior in proportion to its risk. Say exactly what ran and what remains unverified.
5. **Be honest about simulation.** A simulated grasp or motion is evidence about the model, not proof that physical hardware will work.
6. **Record important decisions.** Capture the reason, tradeoffs, and sources in `docs/decisions/`; connect each commit or PR to its decisions in `docs/changes/`.
7. **Own the outcome.** Fix problems found during the work, share useful discoveries, and leave a clear next step.

Before calling a milestone done, check that it produces a useful result, is understandable to someone learning Intrinsic Core, and has evidence supporting its claims.
