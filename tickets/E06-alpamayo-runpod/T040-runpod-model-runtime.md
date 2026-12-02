# T040 — Prepare a reproducible Alpamayo runtime on Runpod

**Type:** Task
**Epic:** E06
**Status:** todo
**Depends on:** T039

## Goal
Define and implement the later startup workflow that loads Alpamayo once and executes a reproducible smoke inference.

## Specification
- Pin the model revision, model code, Python environment and CUDA/PyTorch stack compatible with the chosen model.
- Reuse the user's existing Runpod environment and persistent volume where possible. Read credentials from the runtime secret mechanism.
- Separate model acquisition, input downloads, startup, warm-up and inference. Log GPU type, memory use, precision and model settings.
- Startup checks validate dataset/model access and one eligible snapshot before the full batch.
- Save environment and model provenance with checksums or immutable image identifiers.
- Provide restart instructions and a smoke invocation that uses the T039 manifest.

## Acceptance criteria
- [ ] A later worker can recreate the runtime from recorded environment inputs.
- [ ] The model loads once for a batch and a smoke trajectory passes the output contract.
- [ ] Logs contain phase timings and useful failure reasons.
- [ ] Secrets and large downloaded assets stay outside Git.

## Outcome
Pending implementation and evidence.
