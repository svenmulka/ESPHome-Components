# C/C++ Coding Guidelines

- Use Allman brace style.
- Use four spaces for indentation, never tabs.
- Write source code comments in English.
- Prefer strongly typed enums over preprocessor macros.
- Place constants on the left-hand side of comparisons.
- Align related declarations, assignments and comparisons.
- Place binary operators at the beginning of continuation lines.
- Preserve structured comment blocks and section separators.
- Preserve the existing formatting of unrelated source code.
- Do not introduce unrelated formatting changes.


## Source Code Formatting

- Follow the existing coding style when writing or modifying code.
- The `.clang-format` file defines the preferred C/C++ formatting style.
- Run automated code formatting only when explicitly requested.
- Never reformat entire files or directories as a side effect
  of functional changes.
- Preserve the formatting of unchanged source code.
- Keep formatting-only changes separate from functional changes.

