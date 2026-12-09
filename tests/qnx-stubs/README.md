# Stand-in QNX declarations (compile checks only)

These headers declare the few QNX 8.0 APIs mjrt uses (message passing, resource manager,
`secpol`, `slog2`, tracelogger, system page), written from the QNX documentation so that
[`tests/compile_check.sh`](../compile_check.sh) can compile mjrt, the controllers and mjweb with
GCC on Linux, in CI, without the QNX SDP. Constants have placeholder values and nothing here is
ever linked or run.

The real build uses the headers and libraries of QNX SDP 8.0 (`scripts/build-all.sh`).
