# Contributing to altiguard

Thank you for your interest in contributing to `altiguard`.

## Guidelines

1. Keep the core library strictly **C99 compliant** with zero dynamic memory allocation (`malloc`/`free`).
2. Ensure all code compiles cleanly with `-Wall -Wextra -Werror`.
3. Add or update unit tests in `tests/test_altiguard.c` for any behavior change.
4. Run `make test` locally before opening a Pull Request.
