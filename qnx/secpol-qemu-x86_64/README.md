# The security policy recorded for mjrt on QNX 8.0 (QEMU x86_64)

Evidence, not a ready-made policy: a recorded policy lists every service of the image it was
recorded on, so record your own for your image ([`docs/SECURITY.md`](../../docs/SECURITY.md)).
These files are kept so reviewers can read exactly what the mjrt results were measured under.

| File | What it is |
|---|---|
| [`policy.txt`](policy.txt) | The policy enforced in the tests: `/dev/secpolgenerate/policy` from the first recording, plus the one rule from the second (marked at the end) and the one mount point from the third (`/dev/mujoco/playground`, in `allow_attach mjrt_t`) |
| [`policy-update.txt`](policy-update.txt) | `/dev/secpolgenerate/policy` from the second recording, made on an image that already carried the first policy, so it holds only what was missing: `signal:15` for `user_root_t`, used when mjrt is stopped |
| [`policy-update-playground.txt`](policy-update-playground.txt) | The same from the third recording (December 12), after the Playground was added: only `allow_attach mjrt_t { /dev/mujoco/playground }`. `ctl_lua` needed no new rule |
| [`review.txt`](review.txt) | `scripts/secpol-review.py policy.txt`: all checks pass |

How they were made, on December 10, 2026, with QNX SDP 8.0.0 (`com.qnx.qnx800` 8.0.0.00141):

1. `mkqnximage --type=qemu --arch=x86_64 --cpu=4 --ram=2G --data-size=512 --secpol=open --run`
2. `scripts/deploy-qemu.sh --secpol`, then `scripts/demo.sh --learn` (everything but Escape)
3. `/dev/secpolgenerate/policy` fetched and reviewed
4. A rebuilt recording image, the same demo, and a redeploy, so that stopping mjrt was recorded
   too; its additions appended to the policy and reviewed again
5. `mkqnximage … --secpol=secure --policy=policy.txt --run`, `scripts/deploy-qemu.sh --secpol`,
   `scripts/demo.sh` with Escape, then a stop and a redeploy
6. On December 12, for the Playground: steps 2 to 5 again on an image carrying this policy, with
   `scripts/demo.sh` now also uploading good and broken Lua, swapping models and rejecting a
   broken one; the third recording's addition merged into the existing `allow_attach` rule

Results: [`docs/TEST_RESULTS.md`](../../docs/TEST_RESULTS.md#5-on-qnx-80), section 5.4.

What to read in `policy.txt`:

- `ctl_t` (the controllers while they start): `channel_connect:mjrt_t`, `settypeid:ctl_t__run`,
  and `mem_lock`. No rule mentions the filesystem driver, `devb_t`: it serves every type on a
  public channel (`public_channel` in its own rules), which is why the policy cannot keep a
  controller from reading world-readable files.
- `ctl_t__run` (the controllers after the lockdown): no rules at all. That includes `ctl_lua`,
  which still rereads the Playground's `controller.lua`: a world-readable file, so the same
  public filesystem channel serves it.
- `mjrt_t`: its three `/dev/mujoco` mount points, `signal:9` for the watchdog, `mem_lock`.
- `mjweb_t`: the network stack (`io_sock_t`) and mjrt, nothing else.
